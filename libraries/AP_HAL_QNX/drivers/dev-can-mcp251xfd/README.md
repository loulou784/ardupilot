# dev-can-mcp251xfd: QNX 8 CAN driver for the IcePilot HAT's MCP2517FD

The IcePilot rev A HAT carries a Microchip MCP2517FD CAN FD controller:

- SPI6 CE1 (`/dev/io-spi/spi6/can`, mode 0)
- 40 MHz oscillator
- INT on GPIO24

QNX's `dev-can-*` drivers all drive memory-mapped controllers, so none of them fits a chip on SPI. This driver connects through io-spi. It serves the same client interface as those drivers in raw-frame mode:

- `/dev/can<unit>/rx0` and `/dev/can<unit>/tx0`
- the `<sys/can_dcmd.h>` devctls:
  - `CAN_DEVCTL_TX_FRAME_RAW`, `CAN_DEVCTL_RX_FRAME_RAW_BLOCK` / `_NOBLOCK`
  - `READ_CANMSG_EXT` / `WRITE_CANMSG_EXT`
  - `GET_INFO`, `GET_STATS`, `ERROR`, `SET_TIMING`, `GET_TIMESTAMP`, `DEBUG_INFO`

Because the interface is the same, `canctl` and existing clients work with it unchanged.

## Build and run

```bash
source ~/qnx800/qnxsdp-env.sh
make -C <ardupilot>/libraries/AP_HAL_QNX/drivers/dev-can-mcp251xfd
scp <ardupilot>/libraries/AP_HAL_QNX/drivers/dev-can-mcp251xfd/{dev-can-mcp251xfd,cantest} qnxuser@<pi>:/tmp/
```

Before the driver starts on the Pi, these must be running:

- `spi-bcm2711` with the fixes and `spi-icepilot.conf`, which provides
  `spi6/can`. Both are in [../../bsp/rpi4](../../bsp/rpi4/README.md).
- `rpi_gpio`, for the INT pin.

SPI6 also needs GPIO18-21 and 27 set to their SPI function. On the stock QNX
image, `icepilot-setup.sh` in [../../bsp/rpi4](../../bsp/rpi4/README.md)
does this and starts everything above, this driver included.

Start it as root:

```bash
dev-can-mcp251xfd            # CAN 2.0 at 1 Mbit/s on the bus, /dev/can1
dev-can-mcp251xfd -t -f      # self test: the chip's internal loopback, no bus needed
cantest 1 20000              # check against a driver started with -t
canctl -u1,tx0 -y0x123,0,hello ; canctl -u1,rx0 -r
```

Options:

| Option | Meaning | Default |
|---|---|---|
| `-d` | io-spi device | `/dev/io-spi/spi6/can` |
| `-s` | SPI clock | 7812500 |
| `-o` | oscillator frequency | 40000000 |
| `-b` | bit rate | 1000000 |
| `-g` | INT GPIO; `-1` polls only | 24 |
| `-u` | unit | 1 |
| `-q` | software RX queue length | 256 |
| `-f` | stay in the foreground | |
| `-v` | more messages | |

The driver works out the bit timing from the oscillator frequency and the bit rate, aiming for a sample point near 80 %. For 1 Mbit/s from 40 MHz that gives:

- BRP 1
- 40 tq
- TSEG1 31, TSEG2 8, SJW 8

`CAN_DEVCTL_SET_TIMING` changes the timing at run time.

### Message IDs

Message IDs follow the QNX convention:

- **Standard 11-bit ID:** bits 28:18 of `CAN_MSG.mid`.
- **Extended 29-bit ID:** bits 28:0, with `ext.is_extended_mid` set.

## How it works

The driver has two threads:

- **Resource-manager thread:** answers clients.
- **Worker thread** (SCHED_FIFO priority 21): the only thread that touches SPI.

The worker wakes on three things:

1. A falling edge on INT, delivered by an `rpi_gpio` pulse.
2. A pulse from the resource manager when a frame is queued for transmission.
3. A 10 ms poll timer. This catches what an edge could miss (INT stays low while the RX FIFO is not empty), and it also covers boards without INT.

On each wake-up, the worker alternates between:

- **Receive:** drain the RX FIFO.
- **Transmit:** write up to 4 queued frames.

It keeps alternating until both sides are idle. If transmit wrote frames without a limit while clients kept the queue full, the 32-deep RX FIFO would overflow; the first version did exactly that.

**Chip set-up:**

- reset, then check that `C1CON` holds its reset value and that `OSC.OSCRDY` is set;
- TXQ and TEF disabled, so their RAM goes to the FIFOs;
- FIFO1 transmits: 16 × 8-byte objects, unlimited retransmissions;
- FIFO2 receives: 32 × 8 bytes;
- filter 0 accepts everything into FIFO2;
- interrupts on RX, RX overflow and bus errors.

Received frames go to the reader that has waited longest. If no reader is waiting, they go into the software queue; when the queue is full the oldest frame is dropped. Readers that time out or get a signal are unblocked properly, through `io_unblock`.

### Why not libcan

The SDP's `libcan` (`can_resmgr_*`) is not used. Its only wake-up path is `can_resmgr_attach_intr()`, which calls `InterruptAttachEvent()` on a hardware IRQ. The MCP2517FD's INT is a GPIO behind `rpi_gpio`, and every frame needs SPI transfers from a thread anyway. A small resource manager of its own that speaks the same devctls was simpler than driving libcan's private queues from outside.

## Tested on the HAT (QNX 8, Raspberry Pi 4), 2026-12-09

The chip was in internal loopback (`-t`):

- The chip probes as an MCP2517FD; OSC reads 0x460 (OSCRDY).
- A blocking read with nothing sent unblocks cleanly when the client's timeout fires.
- 64 frames sent one at a time all come back unchanged. They cover standard and extended IDs, every length from 0 to 8 bytes, and remote frames.
- In bursts of 33, 2,000 and 20,000 frames, every frame comes back in order and unchanged. The rate is about 4,000 frames/s in each direction, limited by the SPI round-trips. There were no hardware RX overflows and the software queue never filled.
- `canctl -i`, `-y` (send) and `-r` (receive) work against it.

Not tested: a real bus. That needs a second CAN node and a terminated bus on the HAT's CAN connector, for example a DroneCAN GPS or a USB-CAN adapter.

## ArduPilot

The QNX HAL binds to the driver with `QNX::CANIface`, in
`libraries/AP_HAL_QNX/CANIface.cpp`. The `qnx-icepilot` board turns it on,
so CAN1 is `/dev/can1` and DroneCAN runs on it by default.

How it uses the driver:

- **Send:** `CAN_DEVCTL_TX_FRAME_RAW`. `EAGAIN` means the queue is full, and ArduPilot tries again later.
- **Receive:** a thread at the CAN priority blocks in `CAN_DEVCTL_RX_FRAME_RAW_BLOCK` and signals DroneCAN's event semaphore for each frame.
- **Bit rate:** `CAN_P1_BITRATE` goes through `CAN_DEVCTL_SET_TIMING`.
- **Bus-off and error counts:** from `CAN_DEVCTL_ERROR`.
- **Counters:** in `@SYS/can0_stats.txt`, with the driver's own counters next to ArduPilot's.

Tested on the HAT on 2026-12-09, with the driver in internal loopback (`-t`) and Copter running DroneCAN. In 78 s, 3,581 frames went out and all 3,581 came back, about 46 frames/s. There were no rejections, overflows or errors, and Copter's load stayed at 2.7 %. `cantest 1 stats` prints the driver's counters while another client is running.

Still not supported: CAN FD, which needs 64-byte objects, `C1DBTCFG` data-phase timing and the `CANFD_FRAME_RAW` devctls.
