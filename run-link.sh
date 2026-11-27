#!/bin/sh
# The Waveshare UGV Rover's two computers, both emulated and wired together as on the robot:
# the Jetson Orin Nano 4GB in sbc-emu, its 40-pin header UART (/dev/ttyTHS1), to the ESP32 General
# Driver in esp32sim running Waveshare's unmodified ugv_base_ros firmware, its UART0. The Orin sends
# JSON drive commands; the ESP32 drives the modelled motors and answers with its base feedback
# (wheel speeds and odometry from the encoders, battery voltage from the INA219, the IMU).
#
#   sh run-link.sh [ORIN_SCRIPT]       (default: scripts/link-check.txt, a drive-and-feedback check)
#
# SBC_EMU: an sbc-emu checkout (built: target/release/sbc-emu, with cache/jetson-r3644/Image and
#          cache/jetson-orin-nano/initramfs.cpio.gz from its Orin fixtures)
# ESP32SIM: an esp32sim checkout with the waveshare-general-driver board (built: target/release/esp32sim)
# ESP32_ROM: esp32_rev300_rom.elf from Espressif's esp-rom-elfs
# PORT: the TCP port the ESP32's UART0 listens on (default 5500)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
SBC_EMU=${SBC_EMU:-$here/../sbc-emu-orin-cuda}
ESP32SIM=${ESP32SIM:-$here/../esp32sim-rover}
ESP32_ROM=${ESP32_ROM:-$HOME/.espressif/tools/esp-rom-elfs/20241011/esp32_rev300_rom.elf}
PORT=${PORT:-5500}
script=${1:-$here/scripts/link-check.txt}
fw=$here/firmware/build-src/.pio/build/general_driver
out=${OUT:-$here/out}
mkdir -p "$out"

test -s "$fw/firmware.bin" || { echo "build the firmware first: sh firmware/fetch.sh && (cd firmware/build-src && pio run)"; exit 1; }

# The ESP32 first: its UART0 listens, the Orin connects.
"$ESP32SIM/target/release/esp32sim" --chip esp32 --board waveshare-general-driver --boot rom \
    --rom "$ESP32_ROM" --bootloader "$fw/bootloader.bin" --ptable "$fw/partitions.bin" --app "$fw/firmware.bin" \
    --uart-tcp "127.0.0.1:$PORT" --no-dump > "$out/esp32.log" 2>&1 &
esp=$!
trap 'kill $esp 2>/dev/null || true' EXIT INT TERM
for _ in $(seq 1 50); do nc -z 127.0.0.1 "$PORT" 2>/dev/null && break; sleep 0.1; done

"$SBC_EMU/target/release/sbc-emu" run --board jetson-orin-nano-4gb \
    --bpmp on --uart-driver tegra --rover-uart "127.0.0.1:$PORT" \
    --kernel "$SBC_EMU/cache/jetson-r3644/Image" \
    --initrd "$SBC_EMU/cache/jetson-orin-nano/initramfs.cpio.gz" \
    --script "$script" --timeout "${TIMEOUT:-300}" 2>&1 | tee "$out/orin.log"
