#!/bin/sh
# icepilot-setup.sh: bring up the IcePilot HAT on the stock QNX 8.0
# Raspberry Pi 4 image, after it has booted. Run it as root from the folder
# that holds the HAT files:
#
#   spi-bcm2711, i2c-bcm2711   the fixed BSP drivers (see README.md)
#   spi-icepilot.conf          the HAT's SPI devices
#   icepilot-fpga-boot         reloads the FPGA, then gives SPI6 back
#   dev-can-mcp251xfd          the CAN driver
#   devc-serpl011              the PL011 UART driver, from the QNX SDP
#                              (the stock image does not include it)
#
#   cd /data/icepilot && sudo sh icepilot-setup.sh
#
# It replaces the stock SPI driver and the stock I2C1 driver with the fixed
# ones, sets the HAT's pins with the stock gpio-bcm2711 tool, reloads the
# FPGA, then starts SPI0+SPI6, I2C1, I2C6, UART2/3/5 and CAN. Nothing on the
# card is changed: run it again after every boot. ArduPilot is started
# after it, by hand.

D=$(cd "$(dirname "$0")" && pwd)

fail() { echo "icepilot-setup: $*" >&2; exit 1; }
step() { echo "---> $*"; }

[ "$(id -u)" = 0 ] || fail "run as root (sudo sh $0)"
for f in spi-bcm2711 i2c-bcm2711 spi-icepilot.conf icepilot-fpga-boot dev-can-mcp251xfd devc-serpl011; do
    [ -f "$D/$f" ] || fail "$D/$f is missing"
done
[ -e /dev/i2c6 ] && fail "already set up (/dev/i2c6 exists); reboot to run it again"

# stop_driver <program> [<argument>]: stop the stock instance of a driver, and
# only the one with that argument when one is given (pidin arg: pid, program,
# args). Not named stop: ksh has a built-in alias of that name
stop_driver() {
    pidin arg | while read pid prog args; do
        case "$prog" in
        *"/$1"|"$1")
            case " $args " in
            *" ${2:-$args} "*) echo "     stopping $prog $args (pid $pid)"; kill "$pid" ;;
            esac ;;
        esac
    done
}
gone() {
    n=0
    while [ -e "$1" ] && [ $n -lt 10 ]; do sleep 1; n=$((n + 1)); done
    [ -e "$1" ] && fail "$1 did not go away"
}

# io-snd drives GPIO18-21 as PCM audio, which the HAT uses for SPI6
step "Stopping the stock SPI, I2C1 and audio drivers"
stop_driver spi-bcm2711
stop_driver i2c-bcm2711 -p0xfe804000
stop_driver io-snd
gone /dev/io-spi
gone /dev/i2c1

# Pins, as the IcePilot boot image's startup pin table sets them
step "Setting the HAT pins"
pin() { gpio-bcm2711 set "$@" > /dev/null || fail "gpio-bcm2711 set $*"; }
pin 0 a4 pn;  pin 1 a4 pu         # UART2 TX/RX: GPS1
pin 4 a4 pn;  pin 5 a4 pu         # UART3 TX/RX: TELEM1
pin 12 a4 pn; pin 13 a4 pu        # UART5 TX/RX: on-board CAM-M8Q
pin 2 a0 pu;  pin 3 a0 pu         # I2C1: BMP581
pin 22 a5 pu; pin 23 a5 pu        # I2C6: compass, ADS1115, external I2C
pin 7 a0 pu;  pin 8 a0 pu         # SPI0 CE1/CE0: IMU2, IMU1
pin 9-11 a0 pn                    # SPI0 MISO/MOSI/SCLK
pin 27 a5 pu                      # SPI6 CE1: CAN controller
pin 6 ip pu                       # FPGA CRESET_B
pin 16 ip pu                      # flash CS: must be high when the FPGA leaves
                                  # reset, or it waits as an SPI slave
pin 17 ip pn                      # FPGA CDONE (pull-up on the board)
pin 18 ip pu; pin 19-21 ip pn     # SPI6: inputs while the FPGA loads
pin 24 ip pu                      # CAN INT, active low
pin 25 ip pd                      # FPGA IRQ
pin 26 ip pd                      # CAM-M8Q PPS

step "Loading the FPGA"
"$D/icepilot-fpga-boot" || echo "     FPGA did not configure: held in reset, SPI6 still serves CAN"

step "Starting SPI0 + SPI6"
on -u 0:524 "$D/spi-bcm2711" -c "$D/spi-icepilot.conf"
waitfor /dev/io-spi/spi6/can 5 || fail "/dev/io-spi/spi6/can did not appear"

step "Starting I2C1 and I2C6"
on -u 0:525 "$D/i2c-bcm2711" -p0xfe804000 --b400000 --u1
waitfor /dev/i2c1 5 || fail "/dev/i2c1 did not appear"
on -u 0:525 "$D/i2c-bcm2711" -p0xfe205c00 --b400000 --u6
waitfor /dev/i2c6 5 || fail "/dev/i2c6 did not appear"

# The Pi 4 UART clock is 48 MHz; -F: RTS/CTS are not wired
step "Starting UART2/3/5"
"$D/devc-serpl011" -F -c48000000 -b115200 -u2 0xfe201400,153 &   # /dev/ser2: GPS1
"$D/devc-serpl011" -F -c48000000 -b57600  -u3 0xfe201600,153 &   # /dev/ser3: TELEM1
"$D/devc-serpl011" -F -c48000000 -b9600   -u5 0xfe201a00,153 &   # /dev/ser5: CAM-M8Q
for s in 2 3 5; do waitfor /dev/ser$s 5 || fail "/dev/ser$s did not appear"; done

if [ ! -e /dev/gpio ]; then
    step "Starting rpi_gpio"
    rpi_gpio -u 522:522 &
    waitfor /dev/gpio 5 || fail "/dev/gpio did not appear"
fi

step "Starting CAN"
"$D/dev-can-mcp251xfd"
waitfor /dev/can1 5 || fail "/dev/can1 did not appear"

step "IcePilot HAT ready. Start ArduPilot as root, for example:"
echo "     sudo ./ardurover --serial0 tcp:0.0.0.0:5760 --serial1 /dev/ser3 --serial3 /dev/ser5 --serial4 /dev/ser2"
