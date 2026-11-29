#!/bin/sh
# The rover in a simulated world: the ESP32 (esp32sim, Waveshare's firmware) with its motors,
# IMU and battery linked to the physics in viewer/sim.py, which also sits on the UART wire and
# serves the 3D page.
#
#   sh run-viewer.sh            ESP32 + bridge; drive from the page (WASD)
#   ORIN=1 sh run-viewer.sh     ... and the emulated Orin connects and runs scripts/orin-drive.txt
#   WAVESHARE_IMAGE=~/Downloads/UGV_Rover_jetson_ros2.img sh run-viewer.sh
#                               ... the Orin boots Waveshare's own image instead (login jetson/jetson);
#                               its control page (app.py, port 5000) opens at http://127.0.0.1:5050/
#   GPU=1 ...                   ... with the GA10B GPU model: NVIDIA's nvmap/nvgpu load, and the
#                               ROS 2 container (NVIDIA container runtime) starts
#   the USB-C device port has a PC plugged in, as on a desk: the board's ssh (192.168.55.1:22)
#                               at 127.0.0.1:2222, its gadget serial console at 127.0.0.1:5800
#   WIFI=SSID:PASS ...          the emulated access point the Orin's Wi-Fi can join (default
#                               rover-lab:rover-lab-pass); the image knows none, so it starts
#                               its own AccessPopup hotspot, as a robot from the box does
#   ROS=1 ...                   ... (implies GPU=1) Waveshare's ROS 2 stack instead of their app:
#                               scripts/waveshare-ros.txt; their ROS web UI opens at http://127.0.0.1:5100/
#
# Inputs as run-link.sh (SBC_EMU, ESP32SIM, ESP32_ROM); HTTP (default 127.0.0.1:8000).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
SBC_EMU=${SBC_EMU:-$here/../sbc-emu-orin-all}
ESP32SIM=${ESP32SIM:-$here/../esp32sim-gimbal}
ESP32_ROM=${ESP32_ROM:-$HOME/.espressif/tools/esp-rom-elfs/20241011/esp32_rev300_rom.elf}
HTTP=${HTTP:-127.0.0.1:8000}
fw=$here/firmware/build-src/.pio/build/general_driver
out=${OUT:-$here/out}
mkdir -p "$out"
# The ESP32's firmware: Waveshare's factory build (their UGV_RoverFACTORY-*.zip, merged into one
# flash image by scripts/factory-flash.py) when present, as on a robot from the box; ESP32_FW=source
# uses ugv_base_ros built here from source.
factory=$here/cache/factory-fw/flash.bin
if [ "${ESP32_FW:-factory}" = factory ] && [ -s "$factory" ]; then
    esp_image="--flash-image $factory"
else
    test -s "$fw/firmware.bin" || { echo "build the firmware first: sh firmware/fetch.sh && (cd firmware/build-src && pio run), or see README (factory firmware)"; exit 1; }
    esp_image="--bootloader $fw/bootloader.bin --ptable $fw/partitions.bin --app $fw/firmware.bin"
fi
test -s "$here/viewer/model/ugv_rover.urdf" || sh "$here/viewer/fetch-model.sh"

"$ESP32SIM/target/release/esp32sim" --chip esp32 --board waveshare-ros-driver,sim=127.0.0.1:5600 --boot rom \
    --rom "$ESP32_ROM" $esp_image \
    --uart-tcp 127.0.0.1:5501 --no-dump > "$out/esp32.log" 2>&1 &
esp=$!
python3 "$here/viewer/sim.py" --esp 127.0.0.1:5501 --orin 127.0.0.1:5500 --board 127.0.0.1:5600 --lidar 127.0.0.1:5700 --http "$HTTP" > "$out/sim.log" 2>&1 &
sim=$!
# The camera picture: the 3D page's camera mode renders the scene the page shows from the pan-tilt camera
# and sends it to sim.py, in a headless Chrome with its own profile (CAMERA_RENDER=0: the raycaster instead).
cam=""
chrome="${CHROME:-/Applications/Google Chrome.app/Contents/MacOS/Google Chrome}"
if [ "${CAMERA_RENDER:-1}" = 1 ] && [ -x "$chrome" ]; then
    "$chrome" --headless=new --user-data-dir="$out/camera-chrome" --no-first-run --mute-audio \
        --disable-background-timer-throttling --disable-renderer-backgrounding --disable-backgrounding-occluded-windows \
        --window-size=640,480 "http://$HTTP/?camera=1" > "$out/camera.log" 2>&1 &
    cam=$!
fi
trap 'kill $esp $sim $cam 2>/dev/null || true' EXIT INT TERM
sleep 1
echo "open http://$HTTP/  (logs in $out/)"
[ "${NO_OPEN:-0}" = 1 ] || { command -v open >/dev/null && open "http://$HTTP/"; } || true

if [ -n "${WAVESHARE_IMAGE:-}" ]; then
    # Waveshare's own Jetson Orin image (UGV_Rover_jetson_ros2.img, from their UGV Rover Jetson
    # Orin ROS2 wiki), unmodified: its kernel (extracted by scripts/waveshare-kernel.sh), its disk as a
    # copy-on-write USB drive. Their app (ugv_jetson/app.py) starts from cron and opens /dev/ttyTHS1.
    # PT=1 (default): the rover has the pan-tilt module (config.yaml module_type 2); PT=0: without
    if [ "${ROS:-0}" = 1 ]; then
        GPU=1
        if [ -z "${ORIN_SCRIPT:-}" ]; then
            ORIN_SCRIPT=$out/waveshare-ros.txt
            # with the pan-tilt: tell the ESP32 the module, as their app would, once ROS has the port
            sed "s|F 1;  # PT|F 1; $([ "${PT:-1}" = 1 ] && echo "printf '{\"T\":900,\"main\":2,\"module\":2}' > /dev/ttyTHS1; echo > /dev/ttyTHS1;")|" "$here/scripts/waveshare-ros.txt" > "$ORIN_SCRIPT"
        fi
    elif [ "${PT:-1}" = 1 ]; then
        ORIN_SCRIPT=${ORIN_SCRIPT:-$here/scripts/waveshare-pt.txt}
    fi
    k=$here/cache/waveshare-orin
    # their bootloader's choice (extlinux.conf): kernel, initrd and command line, unchanged (the
    # console is the Tegra combined UART, ttyTCU0, as on the robot). The USB
    # sound card is ALSA card 3 on the robot (after the Orin's HDA and APE cards and the webcam's mic,
    # which are not modelled), so snd_usb_audio.index=3 puts it there
    test -s "$k/append" || sh "$here/scripts/waveshare-kernel.sh" "$WAVESHARE_IMAGE" "$k"
    "$SBC_EMU/target/release/sbc-emu" run --board jetson-orin-nano-4gb \
        --bpmp on $([ "${GPU:-0}" = 1 ] && echo --gpu on) --threads "${THREADS:-multi}" --uart-driver tegra --rover-uart 127.0.0.1:5500 \
        --usb-drive "$WAVESHARE_IMAGE" --kernel "$k/Image" \
        --net nat --hostfwd "tcp:127.0.0.1:${APP_PORT:-5050}-:5000" \
        $([ "${ROS:-0}" = 1 ] && echo --hostfwd tcp:127.0.0.1:5100-:5100 --hostfwd tcp:127.0.0.1:5001-:5001) \
        --usb-serial 127.0.0.1:5700 --camera-source "http://$HTTP/camera.ppm" \
        --usb-audio --audio-out "$out/rover-audio.wav" --wifi "${WIFI:-rover-lab:rover-lab-pass}" \
        --usb-device-fwd tcp:127.0.0.1:2222-:22 --usb-device-serial 127.0.0.1:5800 \
        --initrd "$k/initrd" --append "$(cat "$k/append") snd_usb_audio.index=3" \
        ${ORIN_SCRIPT:+--script "$ORIN_SCRIPT"} --timeout "${TIMEOUT:-604800}" 2>&1 | tee "$out/orin.log"
elif [ "${ORIN:-0}" = 1 ]; then
    "$SBC_EMU/target/release/sbc-emu" run --board jetson-orin-nano-4gb \
        --bpmp on --uart-driver tegra --rover-uart 127.0.0.1:5500 \
        --kernel "$SBC_EMU/cache/jetson-r3644/Image" \
        --initrd "$SBC_EMU/cache/jetson-orin-nano/initramfs.cpio.gz" \
        --script "${ORIN_SCRIPT:-$here/scripts/orin-drive.txt}" --timeout "${TIMEOUT:-600}" 2>&1 | tee "$out/orin.log"
    echo "the Orin's script is done; the page still drives the ESP32 (Ctrl-C to stop)"
fi
wait $esp
