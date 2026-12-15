/*
 * dev-can-mcp251xfd: QNX 8 CAN driver for a Microchip MCP2517FD/MCP2518FD
 * on io-spi, as on the IcePilot Raspberry Pi 4 HAT (SPI6 CE1, 40 MHz
 * oscillator, INT on GPIO24 through rpi_gpio).
 *
 * It serves /dev/can<unit>/rx0 and /dev/can<unit>/tx0 with the raw-frame
 * devctl() commands of <sys/can_dcmd.h> (CAN_DEVCTL_TX_FRAME_RAW,
 * CAN_DEVCTL_RX_FRAME_RAW_BLOCK / _NOBLOCK, ...), the interface of the
 * QNX dev-can-* drivers in raw-frame mode, so canctl and their clients
 * work with it. Both paths accept every command.
 *
 * Classic CAN 2.0 (the chip's "normal CAN 2.0" mode), 8-byte payloads.
 * Message IDs follow the QNX convention: a standard 11-bit ID is in bits
 * 28:18 of CAN_MSG.mid, an extended 29-bit ID in bits 28:0 with
 * ext.is_extended_mid set.
 */

#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <hw/io-spi.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/can_dcmd.h>
#include <sys/dispatch.h>
#include <sys/iofunc.h>
#include <sys/iomgr.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include "mcp251xfd.h"

/* ------------------------------------------------------------------ */
/* options */

static struct {
    const char *spi_path;
    uint32_t spi_hz;
    uint32_t osc_hz;
    uint32_t bitrate;
    int int_gpio;               /* -1: poll only */
    int unit;
    bool loopback;              /* internal loopback self-test mode */
    bool foreground;
    int verbose;
    unsigned rxq, txq;          /* software queue lengths */
} opt = {
    .spi_path = "/dev/io-spi/spi6/can",
    .spi_hz = 7812500,          /* the BCM2711 divider 64, as the FPGA on CE0 */
    .osc_hz = 40000000,
    .bitrate = 1000000,
    .int_gpio = 24,
    .unit = 1,
    .rxq = 256,
    .txq = 64,
};

/* the chip's FIFOs: FIFO1 transmits, FIFO2 receives */
#define TX_FIFO         1
#define RX_FIFO         2
#define TX_FIFO_DEPTH   16
#define RX_FIFO_DEPTH   32
#define OBJ_SIZE        16      /* 8-byte header + 8-byte payload, no timestamp */

/* worker pulse codes */
#define PULSE_GPIO      (_PULSE_CODE_MINAVAIL + 0)
#define PULSE_TX        (_PULSE_CODE_MINAVAIL + 1)
#define PULSE_TIMING    (_PULSE_CODE_MINAVAIL + 2)
#define PULSE_QUIT      (_PULSE_CODE_MINAVAIL + 3)

#define WORKER_PRIORITY 21
#define POLL_NS         (10 * 1000 * 1000)

static void logf_(int level, const char *fmt, ...)
{
    if (level > opt.verbose) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}
#define LOG(...)    logf_(0, __VA_ARGS__)
#define DBG(...)    logf_(1, __VA_ARGS__)

/* ------------------------------------------------------------------ */
/* SPI and chip access (worker thread only, after start-up) */

static int spi_fd = -1;
static uint8_t xbuf[4 + 2 + 64];

static int spi_xchng(uint8_t *buf, unsigned len)
{
    spi_xchng_t hdr = { .nbytes = len };
    iov_t siov[2], riov[2];
    SETIOV(&siov[0], &hdr, sizeof(hdr));
    SETIOV(&siov[1], buf, len);
    SETIOV(&riov[0], &hdr, sizeof(hdr));
    SETIOV(&riov[1], buf, len);
    return devctlv(spi_fd, DCMD_SPI_DATA_XCHNG, 2, 2, siov, riov, NULL);
}

static int mcp_read(uint16_t addr, void *data, unsigned len)
{
    xbuf[0] = (MCP_INSTR_READ << 4) | ((addr >> 8) & 0xF);
    xbuf[1] = addr & 0xFF;
    memset(xbuf + 2, 0, len);
    const int r = spi_xchng(xbuf, 2 + len);
    if (r == EOK) {
        memcpy(data, xbuf + 2, len);
    }
    return r;
}

static int mcp_write(uint16_t addr, const void *data, unsigned len)
{
    xbuf[0] = (MCP_INSTR_WRITE << 4) | ((addr >> 8) & 0xF);
    xbuf[1] = addr & 0xFF;
    memcpy(xbuf + 2, data, len);
    return spi_xchng(xbuf, 2 + len);
}

static uint32_t le32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static int mcp_read32(uint16_t addr, uint32_t *v)
{
    uint8_t b[4];
    const int r = mcp_read(addr, b, 4);
    if (r == EOK) {
        *v = le32(b);
    }
    return r;
}

static int mcp_write32(uint16_t addr, uint32_t v)
{
    uint8_t b[4];
    put_le32(b, v);
    return mcp_write(addr, b, 4);
}

static int mcp_reset(void)
{
    xbuf[0] = MCP_INSTR_RESET << 4;
    xbuf[1] = 0;
    return spi_xchng(xbuf, 2);
}

static uint32_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000);
}

/* ------------------------------------------------------------------ */
/* shared state: queues, blocked readers, statistics */

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

typedef struct {
    CAN_MSG *msgs;
    unsigned size, head, count;
} ring_t;

static ring_t rxring, txring;

static bool ring_push(ring_t *r, const CAN_MSG *m)
{
    if (r->count == r->size) {
        return false;
    }
    r->msgs[(r->head + r->count) % r->size] = *m;
    r->count++;
    return true;
}

static bool ring_pop(ring_t *r, CAN_MSG *m)
{
    if (r->count == 0) {
        return false;
    }
    *m = r->msgs[r->head];
    r->head = (r->head + 1) % r->size;
    r->count--;
    return true;
}

/* readers blocked in RX_FRAME_RAW_BLOCK / READ_CANMSG_EXT */
#define MAX_WAITERS 32
static struct waiter {
    rcvid_t rcvid;
    bool used;
} waiters[MAX_WAITERS];
static unsigned waiter_seq[MAX_WAITERS], next_seq;

static CAN_DEVCTL_STATS stats;
static uint32_t last_trec, last_bdiag1, last_int;

/* current bit timing, in register field values (tq - 1) */
static struct {
    uint32_t brp, tseg1, tseg2, sjw;
} timing;
static uint32_t pending_timing_osc;
static CAN_DEVCTL_TIMING pending_timing;

static int worker_coid = -1;    /* connection to the worker's channel */

static void kick_worker(int code)
{
    if (worker_coid >= 0) {
        MsgSendPulse(worker_coid, WORKER_PRIORITY, code, 0);
    }
}

/* reply to a blocked reader with one message */
static int reply_msg(rcvid_t rcvid, const CAN_MSG *m)
{
    struct _io_devctl_reply o;
    memset(&o, 0, sizeof(o));
    o.nbytes = sizeof(*m);
    iov_t iov[2];
    SETIOV(&iov[0], &o, sizeof(o));
    SETIOV(&iov[1], (CAN_MSG *)m, sizeof(*m));
    return MsgReplyv(rcvid, EOK, iov, 2);
}

/* a received frame: to the longest-waiting reader, else to the queue */
static void deliver(const CAN_MSG *m)
{
    pthread_mutex_lock(&lock);
again:;
    int best = -1;
    for (int i = 0; i < MAX_WAITERS; i++) {
        if (waiters[i].used && (best < 0 || (int)(waiter_seq[i] - waiter_seq[best]) < 0)) {
            best = i;
        }
    }
    if (best >= 0) {
        const rcvid_t rcvid = waiters[best].rcvid;
        waiters[best].used = false;
        pthread_mutex_unlock(&lock);
        if (reply_msg(rcvid, m) != -1) {
            return;
        }
        /* the reader is gone: the next one, or the queue */
        pthread_mutex_lock(&lock);
        goto again;
    }
    if (!ring_push(&rxring, m)) {
        /* drop the oldest frame, keep the newest */
        CAN_MSG old;
        ring_pop(&rxring, &old);
        ring_push(&rxring, m);
        stats.sw_receive_q_full++;
    }
    pthread_mutex_unlock(&lock);
}

/* ------------------------------------------------------------------ */
/* chip set-up */

static int compute_timing(uint32_t osc, uint32_t bitrate)
{
    /* the smallest prescaler (finest time quantum) giving an exact bit
       time of 8 to 385 tq, sample point near 80 % */
    for (uint32_t brp = 1; brp <= 256; brp++) {
        if (osc % (brp * bitrate) != 0) {
            continue;
        }
        const uint32_t ntq = osc / (brp * bitrate);
        if (ntq < 8 || ntq > 385) {
            continue;
        }
        uint32_t tseg2 = (ntq + 2) / 5;
        if (tseg2 < 1) tseg2 = 1;
        if (tseg2 > 128) tseg2 = 128;
        const uint32_t tseg1 = ntq - 1 - tseg2;
        if (tseg1 < 2 || tseg1 > 256) {
            continue;
        }
        timing.brp = brp - 1;
        timing.tseg1 = tseg1 - 1;
        timing.tseg2 = tseg2 - 1;
        timing.sjw = tseg2 - 1;
        return 0;
    }
    return -1;
}

static uint32_t nbtcfg(void)
{
    return (timing.brp << 24) | (timing.tseg1 << 16) | (timing.tseg2 << 8) | timing.sjw;
}

static uint32_t bitrate_now(void)
{
    const uint32_t ntq = 1 + (timing.tseg1 + 1) + (timing.tseg2 + 1);
    return opt.osc_hz / ((timing.brp + 1) * ntq);
}

static int request_mode(uint32_t mode)
{
    uint32_t con;
    if (mcp_read32(MCP_C1CON, &con) != EOK) {
        return -1;
    }
    con = (con & ~MCP_C1CON_REQOP_MASK) | (mode << MCP_C1CON_REQOP_SHIFT);
    if (mcp_write32(MCP_C1CON, con) != EOK) {
        return -1;
    }
    for (int i = 0; i < 200; i++) {
        if (mcp_read32(MCP_C1CON, &con) != EOK) {
            return -1;
        }
        if (((con & MCP_C1CON_OPMOD_MASK) >> MCP_C1CON_OPMOD_SHIFT) == mode) {
            return 0;
        }
        usleep(1000);
    }
    LOG("mcp251xfd: mode %u not reached (C1CON 0x%08x)", mode, con);
    return -1;
}

static uint32_t run_mode(void)
{
    return opt.loopback ? MCP_MODE_INT_LOOPBACK : MCP_MODE_NORMAL_CAN20;
}

static int chip_init(void)
{
    spi_cfg_t cfg = {
        .mode = SPI_MODE_CPOL_0 | SPI_MODE_CPHA_0 | SPI_MODE_BODER_MSB | SPI_MODE_WORD_WIDTH_8,
        .clock_rate = opt.spi_hz,
    };
    int r = devctl(spi_fd, DCMD_SPI_SET_CONFIG, &cfg, sizeof(cfg), NULL);
    if (r != EOK) {
        LOG("mcp251xfd: SPI config: %s", strerror(r));
        return -1;
    }

    if (mcp_reset() != EOK) {
        LOG("mcp251xfd: SPI transfer failed");
        return -1;
    }
    usleep(3000);

    uint32_t con = 0, osc = 0, devid = 0;
    for (int i = 0; i < 50; i++) {
        mcp_read32(MCP_OSC, &osc);
        if (osc & MCP_OSC_OSCRDY) {
            break;
        }
        usleep(1000);
    }
    mcp_read32(MCP_C1CON, &con);
    mcp_read32(MCP_DEVID, &devid);
    if (con != MCP_C1CON_RESET) {
        LOG("mcp251xfd: no chip on %s (C1CON 0x%08x after reset, expected 0x%08x)",
            opt.spi_path, con, MCP_C1CON_RESET);
        return -1;
    }
    if (!(osc & MCP_OSC_OSCRDY)) {
        LOG("mcp251xfd: oscillator not ready (OSC 0x%08x)", osc);
        return -1;
    }
    LOG("mcp251xfd: %s on %s, OSC 0x%08x", devid ? "MCP2518FD" : "MCP2517FD", opt.spi_path, osc);

    /* no TX queue and no TX event FIFO: their RAM goes to FIFO1/FIFO2 */
    con &= ~(MCP_C1CON_TXQEN | MCP_C1CON_STEF);
    if (mcp_write32(MCP_C1CON, con) != EOK) {
        return -1;
    }
    if (mcp_write32(MCP_C1NBTCFG, nbtcfg()) != EOK) {
        return -1;
    }

    /* FIFO1: transmit, unlimited retransmissions */
    mcp_write32(MCP_C1FIFOCON(TX_FIFO),
                MCP_FIFOCON_PLSIZE_8 | MCP_FIFOCON_FSIZE(TX_FIFO_DEPTH) |
                MCP_FIFOCON_TXAT(3) | MCP_FIFOCON_TXEN);
    /* FIFO2: receive, interrupt while not empty and on overflow */
    mcp_write32(MCP_C1FIFOCON(RX_FIFO),
                MCP_FIFOCON_PLSIZE_8 | MCP_FIFOCON_FSIZE(RX_FIFO_DEPTH) |
                MCP_FIFOCON_RXOVIE | MCP_FIFOCON_TFNRFNIE);

    /* filter 0: every frame, standard or extended, to FIFO2 */
    const uint8_t off = 0;
    mcp_write(MCP_C1FLTCON(0), &off, 1);
    mcp_write32(MCP_C1FLTOBJ(0), 0);
    mcp_write32(MCP_C1MASK(0), 0);
    const uint8_t flt0 = 0x80 | RX_FIFO;
    mcp_write(MCP_C1FLTCON(0), &flt0, 1);

    /* INT pin: receive, overflow and bus errors */
    mcp_write32(MCP_C1INT, MCP_INT_IE(MCP_INT_RXIF | MCP_INT_RXOVIF | MCP_INT_CERRIF));

    if (request_mode(run_mode()) != 0) {
        return -1;
    }
    LOG("mcp251xfd: %s, %u bit/s (BRP %u, TSEG1 %u, TSEG2 %u, SJW %u tq), /dev/can%d",
        opt.loopback ? "internal loopback (self test)" : "CAN 2.0", bitrate_now(),
        timing.brp + 1, timing.tseg1 + 1, timing.tseg2 + 1, timing.sjw + 1, opt.unit);
    return 0;
}

static void apply_timing(void)
{
    pthread_mutex_lock(&lock);
    const CAN_DEVCTL_TIMING t = pending_timing;
    const uint32_t osc = pending_timing_osc;
    pthread_mutex_unlock(&lock);

    if (osc != 0) {
        opt.osc_hz = osc;
    }
    timing.brp = t.bit_rate_prescaler - 1;
    timing.tseg1 = t.time_segment_1 - 1;
    timing.tseg2 = t.time_segment_2 - 1;
    timing.sjw = t.sync_jump_width - 1;
    if (request_mode(MCP_MODE_CONFIG) == 0) {
        mcp_write32(MCP_C1NBTCFG, nbtcfg());
        request_mode(run_mode());
    }
    LOG("mcp251xfd: bit timing set: %u bit/s", bitrate_now());
}

/* ------------------------------------------------------------------ */
/* frame transfer (worker thread) */

static void obj_to_msg(const uint8_t *obj, CAN_MSG *m)
{
    const uint32_t r0 = le32(obj), r1 = le32(obj + 4);
    memset(m, 0, sizeof(*m));
    const uint32_t sid = r0 & MCP_OBJ_SID_MASK;
    const uint32_t eid = (r0 >> MCP_OBJ_EID_SHIFT) & MCP_OBJ_EID_MASK;
    if (r1 & MCP_OBJ_IDE) {
        m->mid = (sid << 18) | eid;
        m->ext.is_extended_mid = 1;
    } else {
        m->mid = sid << 18;
    }
    m->ext.is_remote_frame = (r1 & MCP_OBJ_RTR) ? 1 : 0;
    uint32_t dlc = r1 & MCP_OBJ_DLC_MASK;
    if (dlc > 8) {
        dlc = 8;
    }
    m->len = dlc;
    memcpy(m->dat, obj + 8, dlc);
    m->ext.timestamp = now_us();
}

static void msg_to_obj(const CAN_MSG *m, uint8_t *obj, uint32_t seq)
{
    uint32_t t0, t1 = m->len & MCP_OBJ_DLC_MASK;
    if (m->ext.is_extended_mid) {
        const uint32_t id = m->mid & 0x1FFFFFFF;
        t0 = ((id >> 18) & MCP_OBJ_SID_MASK) | ((id & MCP_OBJ_EID_MASK) << MCP_OBJ_EID_SHIFT);
        t1 |= MCP_OBJ_IDE;
    } else {
        t0 = (m->mid >> 18) & MCP_OBJ_SID_MASK;
    }
    if (m->ext.is_remote_frame) {
        t1 |= MCP_OBJ_RTR;
    }
    t1 |= seq << MCP_OBJ_SEQ_SHIFT;
    put_le32(obj, t0);
    put_le32(obj + 4, t1);
    memset(obj + 8, 0, 8);
    memcpy(obj + 8, m->dat, m->len);
}

static void set_uinc(int fifo, bool txreq)
{
    /* byte 1 of C1FIFOCONm holds UINC (bit 8) and TXREQ (bit 9) */
    const uint8_t b = (MCP_FIFOCON_UINC >> 8) | (txreq ? (MCP_FIFOCON_TXREQ >> 8) : 0);
    mcp_write(MCP_C1FIFOCON(fifo) + 1, &b, 1);
}

static bool spi_failed;

/* returns the number of frames read */
static int service_rx(void)
{
    int n;
    for (n = 0; n < RX_FIFO_DEPTH; n++) {
        uint8_t sta_ua[8];
        if (mcp_read(MCP_C1FIFOSTA(RX_FIFO), sta_ua, 8) != EOK) {
            spi_failed = true;
            return n;
        }
        const uint32_t sta = le32(sta_ua), ua = le32(sta_ua + 4);
        if (sta & MCP_FIFOSTA_RXOVIF) {
            stats.hw_receive_overflows++;
            const uint8_t clr = sta & ~MCP_FIFOSTA_RXOVIF;
            mcp_write(MCP_C1FIFOSTA(RX_FIFO), &clr, 1);
        }
        if (!(sta & MCP_FIFOSTA_TFNRFNIF)) {
            return n;
        }
        uint8_t obj[OBJ_SIZE];
        if (mcp_read(MCP_RAM_START + (ua & 0xFFF), obj, OBJ_SIZE) != EOK) {
            spi_failed = true;
            return n;
        }
        set_uinc(RX_FIFO, false);
        CAN_MSG m;
        obj_to_msg(obj, &m);
        stats.received_frames++;
        stats.rx_interrupts++;
        deliver(&m);
    }
    return n;
}

static uint32_t tx_seq;

/*
  Writes at most max frames, so that the receive FIFO is read in between:
  while clients keep the queue fed, an unbounded loop here would let the
  receive FIFO overflow.  Returns the number of frames written.
 */
static int service_tx(int max)
{
    int n;
    for (n = 0; n < max; n++) {
        pthread_mutex_lock(&lock);
        const bool have = txring.count > 0;
        pthread_mutex_unlock(&lock);
        if (!have) {
            return n;
        }
        uint8_t sta_ua[8];
        if (mcp_read(MCP_C1FIFOSTA(TX_FIFO), sta_ua, 8) != EOK) {
            spi_failed = true;
            return n;
        }
        const uint32_t sta = le32(sta_ua), ua = le32(sta_ua + 4);
        if (!(sta & MCP_FIFOSTA_TFNRFNIF)) {
            return n;     /* chip FIFO full: the 10 ms poll comes back */
        }
        CAN_MSG m;
        pthread_mutex_lock(&lock);
        const bool got = ring_pop(&txring, &m);
        pthread_mutex_unlock(&lock);
        if (!got) {
            return n;
        }
        uint8_t obj[OBJ_SIZE];
        msg_to_obj(&m, obj, tx_seq++ & 0x7F);
        if (mcp_write(MCP_RAM_START + (ua & 0xFFF), obj, OBJ_SIZE) != EOK) {
            spi_failed = true;
            return n;
        }
        set_uinc(TX_FIFO, true);
        stats.transmitted_frames++;
        stats.tx_interrupts++;
    }
    return n;
}

static void service_errors(void)
{
    uint32_t intf = 0, trec = 0, bdiag1 = 0;
    if (mcp_read32(MCP_C1INT, &intf) != EOK) {
        spi_failed = true;
        return;
    }
    last_int = intf;
    if (intf & (MCP_INT_CERRIF | MCP_INT_RXOVIF | MCP_INT_SERRIF)) {
        mcp_read32(MCP_C1TREC, &trec);
        mcp_read32(MCP_C1BDIAG1, &bdiag1);
        pthread_mutex_lock(&lock);
        if ((trec & MCP_TREC_TXBO) && !(last_trec & MCP_TREC_TXBO)) {
            stats.bus_off_state_count++;
        }
        if ((trec & (MCP_TREC_TXBP | MCP_TREC_RXBP)) && !(last_trec & (MCP_TREC_TXBP | MCP_TREC_RXBP))) {
            stats.error_passive_state_count++;
        }
        if ((trec & MCP_TREC_EWARN) && !(last_trec & MCP_TREC_EWARN)) {
            stats.error_warning_state_count++;
        }
        stats.total_frame_errors++;
        last_trec = trec;
        last_bdiag1 = bdiag1;
        pthread_mutex_unlock(&lock);
        /* clear the error flags (write 0), keep the enables */
        const uint16_t clr = (uint16_t)(intf & ~(MCP_INT_CERRIF | MCP_INT_SERRIF | MCP_INT_RXOVIF | MCP_INT_IVMIF));
        uint8_t b[2] = { clr & 0xFF, clr >> 8 };
        mcp_write(MCP_C1INT, b, 2);
    }
}

/* ------------------------------------------------------------------ */
/* worker thread: waits for INT, a transmit, or the poll timer */

#define RPI_GPIO_PATH   "/dev/gpio/msg"
#define RPI_GPIO_IOMGR  (_IOMGR_PRIVATE_BASE + 35)
enum { RPI_GPIO_SET_SELECT, RPI_GPIO_GET_SELECT, RPI_GPIO_WRITE, RPI_GPIO_READ, RPI_GPIO_ADD_EVENT };
#define RPI_EVENT_EDGE_FALLING 0x2

struct rpi_gpio_msg {
    struct _io_msg hdr;
    unsigned gpio;
    unsigned value;
};
struct rpi_gpio_event {
    struct _io_msg hdr;
    unsigned gpio;
    unsigned detect;
    struct sigevent event;
    unsigned match;
    unsigned reserved;
};

static int worker_chid = -1;
static int gpio_fd = -1;

static int gpio_attach(int self_coid)
{
    if (opt.int_gpio < 0) {
        return 0;
    }
    gpio_fd = open(RPI_GPIO_PATH, O_RDWR | O_CLOEXEC);
    if (gpio_fd < 0) {
        LOG("mcp251xfd: %s: %s; polling every 10 ms", RPI_GPIO_PATH, strerror(errno));
        return -1;
    }
    struct rpi_gpio_msg sel;
    memset(&sel, 0, sizeof(sel));
    sel.hdr.type = _IO_MSG;
    sel.hdr.subtype = RPI_GPIO_SET_SELECT;
    sel.hdr.mgrid = RPI_GPIO_IOMGR;
    sel.gpio = opt.int_gpio;
    sel.value = 0;      /* input */
    MsgSend(gpio_fd, &sel, sizeof(sel), NULL, 0);

    struct rpi_gpio_event ev;
    memset(&ev, 0, sizeof(ev));
    ev.hdr.type = _IO_MSG;
    ev.hdr.subtype = RPI_GPIO_ADD_EVENT;
    ev.hdr.mgrid = RPI_GPIO_IOMGR;
    ev.gpio = opt.int_gpio;
    ev.detect = RPI_EVENT_EDGE_FALLING;
    SIGEV_PULSE_INIT(&ev.event, self_coid, WORKER_PRIORITY, PULSE_GPIO, 0);
    /* QNX 8 delivers only events registered with the server */
    if (MsgRegisterEvent(&ev.event, gpio_fd) == -1 ||
        MsgSend(gpio_fd, &ev, sizeof(ev), NULL, 0) == -1) {
        LOG("mcp251xfd: GPIO%d event: %s; polling every 10 ms", opt.int_gpio, strerror(errno));
        close(gpio_fd);
        gpio_fd = -1;
        return -1;
    }
    return 0;
}

static void *worker(void *arg)
{
    (void)arg;
    const int self_coid = ConnectAttach(0, 0, worker_chid, _NTO_SIDE_CHANNEL, 0);
    gpio_attach(self_coid);

    bool was_failing = false;
    while (true) {
        struct _pulse p;
        const uint64_t timeout = POLL_NS;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &timeout, NULL);
        const int r = MsgReceivePulse(worker_chid, &p, sizeof(p), NULL);
        if (r == 0) {
            if (p.code == PULSE_QUIT) {
                break;
            }
            if (p.code == PULSE_TIMING) {
                apply_timing();
            }
            if (p.code == PULSE_GPIO) {
                stats.total_interrupts++;
            }
        }
        spi_failed = false;
        /* a few frames out, then whatever came in, until both are idle */
        int work;
        do {
            work = service_rx();
            work += service_tx(4);
        } while (work > 0 && !spi_failed);
        service_errors();
        if (spi_failed && !was_failing) {
            LOG("mcp251xfd: SPI transfers failing");
        }
        was_failing = spi_failed;
    }
    return NULL;
}

/* ------------------------------------------------------------------ */
/* resource manager */

static resmgr_connect_funcs_t connect_funcs;
static resmgr_io_funcs_t io_funcs;
static iofunc_attr_t attr_rx, attr_tx;

static int park_reader(resmgr_context_t *ctp)
{
    for (int i = 0; i < MAX_WAITERS; i++) {
        if (!waiters[i].used) {
            waiters[i].used = true;
            waiters[i].rcvid = ctp->rcvid;
            waiter_seq[i] = next_seq++;
            return _RESMGR_NOREPLY;
        }
    }
    return EAGAIN;
}

static int io_unblock(resmgr_context_t *ctp, io_pulse_t *msg, void *ocb)
{
    pthread_mutex_lock(&lock);
    for (int i = 0; i < MAX_WAITERS; i++) {
        if (waiters[i].used && waiters[i].rcvid == ctp->rcvid) {
            waiters[i].used = false;
            pthread_mutex_unlock(&lock);
            MsgError(ctp->rcvid, EINTR);
            return _RESMGR_NOREPLY;
        }
    }
    pthread_mutex_unlock(&lock);
    return iofunc_unblock_default(ctp, msg, ocb);
}

static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, void *vocb)
{
    iofunc_ocb_t *ocb = vocb;
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) {
        return status;
    }
    void *data = _DEVCTL_DATA(msg->i);
    const size_t in_bytes = msg->i.nbytes;
    int nbytes = 0;
    int ret = EOK;

    switch (msg->i.dcmd) {
    case CAN_DEVCTL_TX_FRAME_RAW:
    case CAN_DEVCTL_WRITE_CANMSG_EXT: {
        if (in_bytes < sizeof(CAN_MSG)) {
            return EINVAL;
        }
        CAN_MSG m;
        memcpy(&m, data, sizeof(m));
        if (m.len > CAN_MSG_DATA_MAX_CAN) {
            return EINVAL;
        }
        pthread_mutex_lock(&lock);
        const bool ok = ring_push(&txring, &m);
        pthread_mutex_unlock(&lock);
        if (!ok) {
            return EAGAIN;
        }
        kick_worker(PULSE_TX);
        break;
    }

    case CAN_DEVCTL_RX_FRAME_RAW_NOBLOCK:
    case CAN_DEVCTL_RX_FRAME_RAW_BLOCK:
    case CAN_DEVCTL_READ_CANMSG_EXT: {
        CAN_MSG m;
        pthread_mutex_lock(&lock);
        const bool got = ring_pop(&rxring, &m);
        if (!got) {
            int r = EAGAIN;
            if (msg->i.dcmd != CAN_DEVCTL_RX_FRAME_RAW_NOBLOCK && !(ocb->ioflag & O_NONBLOCK)) {
                r = park_reader(ctp);
            }
            pthread_mutex_unlock(&lock);
            return r;
        }
        pthread_mutex_unlock(&lock);
        memcpy(data, &m, sizeof(m));
        nbytes = sizeof(m);
        break;
    }

    case CAN_DEVCTL_GET_INFO: {
        CAN_DEVCTL_INFO info;
        memset(&info, 0, sizeof(info));
        snprintf(info.description, sizeof(info.description), "MCP251xFD on %s", opt.spi_path);
        info.msgq_size = opt.rxq;
        info.waitq_size = MAX_WAITERS;
        info.mode = CANDEV_MODE_RAW_FRAME;
        info.bit_rate = bitrate_now();
        info.num_tx_mboxes = 1;
        info.num_rx_mboxes = 1;
        info.loopback_internal = opt.loopback;
        info.autobus_on = 1;
        info.bit_rate_prescaler = timing.brp + 1;
        info.sync_jump_width = timing.sjw + 1;
        info.time_segment_1 = timing.tseg1 + 1;
        info.time_segment_2 = timing.tseg2 + 1;
        memcpy(data, &info, sizeof(info));
        nbytes = sizeof(info);
        break;
    }

    case CAN_DEVCTL_GET_STATS:
        pthread_mutex_lock(&lock);
        memcpy(data, &stats, sizeof(stats));
        pthread_mutex_unlock(&lock);
        nbytes = sizeof(stats);
        break;

    case CAN_DEVCTL_ERROR: {
        struct can_devctl_error e;
        pthread_mutex_lock(&lock);
        e.drvr1 = last_trec;        /* C1TREC: TEC, REC, error state */
        e.drvr2 = last_bdiag1;      /* C1BDIAG1: error flags */
        e.drvr3 = last_int;         /* C1INT */
        e.drvr4 = rxring.count;
        pthread_mutex_unlock(&lock);
        memcpy(data, &e, sizeof(e));
        nbytes = sizeof(e);
        break;
    }

    case CAN_DEVCTL_SET_TIMING: {
        if (in_bytes < sizeof(CAN_DEVCTL_TIMING)) {
            return EINVAL;
        }
        CAN_DEVCTL_TIMING t;
        memcpy(&t, data, sizeof(t));
        if (t.bit_rate_prescaler < 1 || t.bit_rate_prescaler > 256 ||
            t.time_segment_1 < 2 || t.time_segment_2 < 1 || t.time_segment_2 > 128 ||
            t.sync_jump_width < 1 || t.sync_jump_width > 128) {
            return EINVAL;
        }
        pthread_mutex_lock(&lock);
        pending_timing = t;
        pending_timing_osc = t.ref_clock_freq;
        pthread_mutex_unlock(&lock);
        kick_worker(PULSE_TIMING);
        break;
    }

    case CAN_DEVCTL_GET_TIMESTAMP: {
        const uint32_t ts = now_us();
        memcpy(data, &ts, sizeof(ts));
        nbytes = sizeof(ts);
        break;
    }

    case CAN_DEVCTL_DEBUG_INFO:
    case CAN_DEVCTL_DEBUG_INFO2:
        LOG("mcp251xfd: rx queue %u/%u, tx queue %u/%u, C1INT 0x%08x, C1TREC 0x%08x, C1BDIAG1 0x%08x",
            rxring.count, rxring.size, txring.count, txring.size, last_int, last_trec, last_bdiag1);
        break;

    default:
        return ENOTTY;
    }

    memset(&msg->o, 0, sizeof(msg->o));
    msg->o.ret_val = ret;
    msg->o.nbytes = nbytes;
    return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + nbytes);
}

/* ------------------------------------------------------------------ */

static void usage(const char *p)
{
    fprintf(stderr,
            "usage: %s [-d spi_dev] [-s spi_hz] [-o osc_hz] [-b bitrate] [-g int_gpio|-1]\n"
            "          [-u unit] [-q rx_queue] [-t] [-f] [-v]\n"
            "  -d  io-spi device of the chip (%s)\n"
            "  -s  SPI clock (%u Hz)\n"
            "  -o  chip oscillator (%u Hz)\n"
            "  -b  CAN bit rate (%u bit/s)\n"
            "  -g  GPIO of the INT pin, through rpi_gpio, -1 to poll only (%d)\n"
            "  -u  unit: /dev/can<unit>/rx0 and tx0 (%d)\n"
            "  -t  self test: the chip's internal loopback, no bus needed\n"
            "  -f  stay in the foreground\n"
            "  -v  more messages\n",
            p, opt.spi_path, opt.spi_hz, opt.osc_hz, opt.bitrate, opt.int_gpio, opt.unit);
    exit(2);
}

int main(int argc, char **argv)
{
    int c;
    while ((c = getopt(argc, argv, "d:s:o:b:g:u:q:tfvh")) != -1) {
        switch (c) {
        case 'd': opt.spi_path = optarg; break;
        case 's': opt.spi_hz = strtoul(optarg, NULL, 0); break;
        case 'o': opt.osc_hz = strtoul(optarg, NULL, 0); break;
        case 'b': opt.bitrate = strtoul(optarg, NULL, 0); break;
        case 'g': opt.int_gpio = atoi(optarg); break;
        case 'u': opt.unit = atoi(optarg); break;
        case 'q': opt.rxq = strtoul(optarg, NULL, 0); break;
        case 't': opt.loopback = true; break;
        case 'f': opt.foreground = true; break;
        case 'v': opt.verbose++; break;
        default: usage(argv[0]);
        }
    }
    if (compute_timing(opt.osc_hz, opt.bitrate) != 0) {
        LOG("mcp251xfd: no bit timing for %u bit/s from %u Hz", opt.bitrate, opt.osc_hz);
        return 1;
    }
    rxring.size = opt.rxq;
    rxring.msgs = calloc(opt.rxq, sizeof(CAN_MSG));
    txring.size = opt.txq;
    txring.msgs = calloc(opt.txq, sizeof(CAN_MSG));
    if (!rxring.msgs || !txring.msgs) {
        return 1;
    }

    spi_fd = open(opt.spi_path, O_RDWR | O_CLOEXEC);
    if (spi_fd < 0) {
        LOG("mcp251xfd: %s: %s", opt.spi_path, strerror(errno));
        return 1;
    }
    if (chip_init() != 0) {
        return 1;
    }

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) {
        LOG("mcp251xfd: dispatch_create: %s", strerror(errno));
        return 1;
    }
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.devctl = io_devctl;
    io_funcs.unblock = io_unblock;

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 2;
    rattr.msg_max_size = 2048;

    char path[64];
    iofunc_attr_init(&attr_rx, S_IFCHR | 0666, NULL, NULL);
    snprintf(path, sizeof(path), "/dev/can%d/rx0", opt.unit);
    if (resmgr_attach(dpp, &rattr, path, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr_rx) == -1) {
        LOG("mcp251xfd: %s: %s", path, strerror(errno));
        return 1;
    }
    iofunc_attr_init(&attr_tx, S_IFCHR | 0666, NULL, NULL);
    snprintf(path, sizeof(path), "/dev/can%d/tx0", opt.unit);
    if (resmgr_attach(dpp, &rattr, path, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &attr_tx) == -1) {
        LOG("mcp251xfd: %s: %s", path, strerror(errno));
        return 1;
    }

    worker_chid = ChannelCreate(_NTO_CHF_PRIVATE);
    worker_coid = ConnectAttach(0, 0, worker_chid, _NTO_SIDE_CHANNEL, 0);
    if (worker_chid == -1 || worker_coid == -1) {
        LOG("mcp251xfd: channel: %s", strerror(errno));
        return 1;
    }

    if (!opt.foreground) {
        procmgr_daemon(EXIT_SUCCESS, PROCMGR_DAEMON_NOCLOSE | PROCMGR_DAEMON_NODEVNULL);
    }

    pthread_attr_t ta;
    pthread_attr_init(&ta);
    struct sched_param sp = { .sched_priority = WORKER_PRIORITY };
    pthread_attr_setinheritsched(&ta, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&ta, SCHED_FIFO);
    pthread_attr_setschedparam(&ta, &sp);
    pthread_t tid;
    if (pthread_create(&tid, &ta, worker, NULL) != 0) {
        /* without the right to raise the priority: inherit it */
        if (pthread_create(&tid, NULL, worker, NULL) != 0) {
            LOG("mcp251xfd: worker thread failed");
            return 1;
        }
    }
    pthread_setname_np(tid, "mcp251xfd");

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    while (true) {
        dispatch_context_t *n = dispatch_block(ctp);
        if (n == NULL) {
            continue;
        }
        ctp = n;
        dispatch_handler(ctp);
    }
    return 0;
}
