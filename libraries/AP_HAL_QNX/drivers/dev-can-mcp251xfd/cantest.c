/*
 * cantest: self test of a QNX CAN driver in raw-frame mode (dev-can-mcp251xfd
 * started with -t, the chip's internal loopback): every frame sent must come
 * back unchanged.
 *
 *   cantest [unit] [count]
 *   cantest unit stats      only print the driver's counters
 */
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/can_dcmd.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void make_frame(unsigned i, CAN_MSG *m)
{
    memset(m, 0, sizeof(*m));
    m->ext.is_extended_mid = (i % 3) != 0;
    if (m->ext.is_extended_mid) {
        m->mid = (0x1ABC000u + i * 7919u) & 0x1FFFFFFF;
    } else {
        m->mid = ((0x100u + i) & 0x7FF) << 18;
    }
    m->ext.is_remote_frame = (i % 17) == 16;
    m->len = i % 9;
    if (!m->ext.is_remote_frame) {
        for (unsigned k = 0; k < m->len; k++) {
            m->dat[k] = (uint8_t)(i * 31 + k);
        }
    }
}

/* blocking receive with a timeout, which also checks the driver's unblock */
static int rx_block(int fd, CAN_MSG *m, unsigned timeout_ms)
{
    const uint64_t ns = (uint64_t)timeout_ms * 1000000ULL;
    TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &ns, NULL);
    return devctl(fd, CAN_DEVCTL_RX_FRAME_RAW_BLOCK, m, sizeof(*m), NULL);
}

static int same(const CAN_MSG *a, const CAN_MSG *b)
{
    if (a->mid != b->mid || a->ext.is_extended_mid != b->ext.is_extended_mid ||
        a->ext.is_remote_frame != b->ext.is_remote_frame || a->len != b->len) {
        return 0;
    }
    return a->ext.is_remote_frame || memcmp(a->dat, b->dat, a->len) == 0;
}

int main(int argc, char **argv)
{
    const int unit = argc > 1 ? atoi(argv[1]) : 1;
    const unsigned count = argc > 2 ? strtoul(argv[2], NULL, 0) : 1000;
    char path[64];
    snprintf(path, sizeof(path), "/dev/can%d/tx0", unit);
    const int tx = open(path, O_RDWR);
    if (tx < 0) { perror(path); return 1; }
    snprintf(path, sizeof(path), "/dev/can%d/rx0", unit);
    const int rx = open(path, O_RDWR);
    if (rx < 0) { perror(path); return 1; }

    if (argc > 2 && strcmp(argv[2], "stats") == 0) {
        /* only the driver's counters, for watching another client */
        CAN_DEVCTL_STATS st;
        struct can_devctl_error e;
        if (devctl(tx, CAN_DEVCTL_GET_STATS, &st, sizeof(st), NULL) != EOK ||
            devctl(tx, CAN_DEVCTL_ERROR, &e, sizeof(e), NULL) != EOK) {
            return 1;
        }
        printf("tx %u rx %u, errors %u, hw rx overflows %u, sw rx queue full %u, INT events %u, "
               "TEC %u REC %u%s\n",
               st.transmitted_frames, st.received_frames, st.total_frame_errors,
               st.hw_receive_overflows, st.sw_receive_q_full, st.total_interrupts,
               (e.drvr1 >> 8) & 0xFF, e.drvr1 & 0xFF, (e.drvr1 & (1u << 21)) ? " BUS OFF" : "");
        return 0;
    }

    CAN_DEVCTL_INFO info;
    if (devctl(tx, CAN_DEVCTL_GET_INFO, &info, sizeof(info), NULL) == EOK) {
        printf("%s: %u bit/s, BRP %u TSEG1 %u TSEG2 %u SJW %u, internal loopback %u\n",
               info.description, info.bit_rate, info.bit_rate_prescaler, info.time_segment_1,
               info.time_segment_2, info.sync_jump_width, info.loopback_internal);
    }

    /* drop anything queued */
    CAN_MSG m;
    while (devctl(rx, CAN_DEVCTL_RX_FRAME_RAW_NOBLOCK, &m, sizeof(m), NULL) == EOK) {
    }

    /* 1: timeout path: nothing sent, a blocking read must come back with an error */
    double t0 = now_s();
    int r = rx_block(rx, &m, 50);
    printf("blocking read with nothing sent: %s after %.0f ms (%s)\n",
           r == ETIMEDOUT || r == EINTR ? "unblocked" : "UNEXPECTED", (now_s() - t0) * 1e3, strerror(r));
    int fails = !(r == ETIMEDOUT || r == EINTR);

    /* 2: one at a time: every kind of frame comes back unchanged */
    unsigned ok = 0;
    for (unsigned i = 0; i < 64; i++) {
        CAN_MSG s, g;
        make_frame(i, &s);
        r = devctl(tx, CAN_DEVCTL_TX_FRAME_RAW, &s, sizeof(s), NULL);
        if (r != EOK) { printf("tx %u: %s\n", i, strerror(r)); fails++; continue; }
        r = rx_block(rx, &g, 200);
        if (r != EOK) { printf("rx %u: %s\n", i, strerror(r)); fails++; continue; }
        if (!same(&s, &g)) {
            printf("frame %u differs: sent mid 0x%08x ext %u rtr %u len %u, got mid 0x%08x ext %u rtr %u len %u\n",
                   i, s.mid, s.ext.is_extended_mid, s.ext.is_remote_frame, s.len,
                   g.mid, g.ext.is_extended_mid, g.ext.is_remote_frame, g.len);
            fails++;
            continue;
        }
        ok++;
    }
    printf("one by one: %u/64 frames back unchanged (standard and extended IDs, 0-8 bytes, remote frames)\n", ok);

    /* 3: burst: count frames as fast as the queue takes them, all must come back in order */
    unsigned sent = 0, got = 0, bad = 0, again = 0;
    t0 = now_s();
    while (got < count && now_s() - t0 < 10) {
        if (sent < count) {
            CAN_MSG s;
            make_frame(1000 + sent, &s);
            r = devctl(tx, CAN_DEVCTL_TX_FRAME_RAW, &s, sizeof(s), NULL);
            if (r == EOK) {
                sent++;
            } else if (r == EAGAIN) {
                again++;
            } else {
                printf("tx: %s\n", strerror(r));
                break;
            }
        }
        CAN_MSG g;
        while (devctl(rx, CAN_DEVCTL_RX_FRAME_RAW_NOBLOCK, &g, sizeof(g), NULL) == EOK) {
            CAN_MSG e;
            make_frame(1000 + got, &e);
            if (!same(&e, &g)) {
                bad++;
            }
            got++;
        }
        if (r == EAGAIN) {
            usleep(500);
        }
    }
    const double dt = now_s() - t0;
    printf("burst: sent %u, received %u, %u out of order or changed, in %.2f s (%.0f frames/s), tx queue full %u times\n",
           sent, got, bad, dt, got / dt, again);
    fails += (got != count) + (bad != 0);

    CAN_DEVCTL_STATS st;
    if (devctl(tx, CAN_DEVCTL_GET_STATS, &st, sizeof(st), NULL) == EOK) {
        printf("driver stats: tx %u rx %u, errors %u, hw rx overflows %u, sw rx queue full %u, INT events %u\n",
               st.transmitted_frames, st.received_frames, st.total_frame_errors,
               st.hw_receive_overflows, st.sw_receive_q_full, st.total_interrupts);
    }
    printf("%s\n", fails ? "SELF TEST FAILED" : "SELF TEST PASSED");
    return fails ? 1 : 0;
}
