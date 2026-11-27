#!/bin/sh
# The rover in a simulated world: the ESP32 (esp32sim, Waveshare's firmware) with its motors,
# IMU and battery linked to the physics in viewer/sim.py, which also sits on the UART wire and
# serves the 3D page.
#
#   sh run-viewer.sh            ESP32 + bridge; drive from the page (WASD)
#   ORIN=1 sh run-viewer.sh     ... and the emulated Orin connects and runs scripts/orin-drive.txt
#
# Inputs as run-link.sh (SBC_EMU, ESP32SIM, ESP32_ROM); HTTP (default 127.0.0.1:8000).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
SBC_EMU=${SBC_EMU:-$here/../sbc-emu-orin-cuda}
ESP32SIM=${ESP32SIM:-$here/../esp32sim-rover}
ESP32_ROM=${ESP32_ROM:-$HOME/.espressif/tools/esp-rom-elfs/20241011/esp32_rev300_rom.elf}
HTTP=${HTTP:-127.0.0.1:8000}
fw=$here/firmware/build-src/.pio/build/general_driver
out=${OUT:-$here/out}
mkdir -p "$out"
test -s "$fw/firmware.bin" || { echo "build the firmware first: sh firmware/fetch.sh && (cd firmware/build-src && pio run)"; exit 1; }
test -s "$here/viewer/model/ugv_rover.urdf" || sh "$here/viewer/fetch-model.sh"

"$ESP32SIM/target/release/esp32sim" --chip esp32 --board waveshare-general-driver,sim=127.0.0.1:5600 --boot rom \
    --rom "$ESP32_ROM" --bootloader "$fw/bootloader.bin" --ptable "$fw/partitions.bin" --app "$fw/firmware.bin" \
    --uart-tcp 127.0.0.1:5501 --no-dump > "$out/esp32.log" 2>&1 &
esp=$!
python3 "$here/viewer/sim.py" --esp 127.0.0.1:5501 --orin 127.0.0.1:5500 --board 127.0.0.1:5600 --http "$HTTP" > "$out/sim.log" 2>&1 &
sim=$!
trap 'kill $esp $sim 2>/dev/null || true' EXIT INT TERM
sleep 1
echo "open http://$HTTP/  (logs in $out/)"
[ "${NO_OPEN:-0}" = 1 ] || { command -v open >/dev/null && open "http://$HTTP/"; } || true

if [ "${ORIN:-0}" = 1 ]; then
    "$SBC_EMU/target/release/sbc-emu" run --board jetson-orin-nano-4gb \
        --bpmp on --uart-driver tegra --rover-uart 127.0.0.1:5500 \
        --kernel "$SBC_EMU/cache/jetson-r3644/Image" \
        --initrd "$SBC_EMU/cache/jetson-orin-nano/initramfs.cpio.gz" \
        --script "${ORIN_SCRIPT:-$here/scripts/orin-drive.txt}" --timeout "${TIMEOUT:-600}" 2>&1 | tee "$out/orin.log"
    echo "the Orin's script is done; the page still drives the ESP32 (Ctrl-C to stop)"
fi
wait $esp
