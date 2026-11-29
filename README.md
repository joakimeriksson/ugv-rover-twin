# roversim: the Waveshare UGV Rover, emulated

The rover has two computers. This repository ties emulators of both together:

| On the robot | Emulated by | Software |
|---|---|---|
| Jetson Orin Nano 4GB (vision, planning) | [sbc-emu](https://github.com/joakimeriksson/sbc-emu) `--board jetson-orin-nano-4gb` | Linux, CUDA, TensorRT (JetPack 6) |
| ESP32 on Waveshare's ROS Driver for Robots (motors, encoders, IMU, battery, OLED) | [esp32sim](https://github.com/mikroverk/esp32sim) `--board waveshare-ros-driver` | Waveshare's [ugv_base_ros](https://github.com/waveshareteam/ugv_base_ros), unmodified |

As on the robot, the Orin's 40-pin header UART (`/dev/ttyTHS1`) is wired to the ESP32's UART0, and the Orin
drives the base with Waveshare's JSON commands (`{"T":1,"L":0.3,"R":0.3}`). The ESP32 answers with
its base feedback (`{"T":1001,...}`: wheel speeds and odometry from the encoders, IMU, battery).
Here the wire is a TCP socket: esp32sim's `--uart-tcp` listens, sbc-emu's `--rover-uart` connects.

Step 2 puts both in a physics simulation: esp32sim's `--board waveshare-ros-driver,sim=HOST:PORT`
(`esp32/src/board/rover_sim.rs`) sends the H-bridge duty and encoder readings out and takes the
wheel speeds, the IMU's pose and rates and the battery's voltage and current in. `viewer/sim.py`
is that simulation.

## Hardware sources

- Pins, I2C addresses, wheel size and encoder counts: the firmware's `ugv_config.h` (UGV Rover, mainType 2).
- Waveshare's schematic (`ROS_Driver_for_Robots.pdf`, linked from the UGV Rover wiki) agrees with them:
  - The INA219 sits at 0x42 across a 0.01 Ω shunt.
  - The encoders are on IO34/35 and IO27/16.
  - A second TB6612FNG shares the six control lines and drives the rear motors, which have no encoders.
- Top speed: the product page's 1.3 m/s.
- Waveshare publishes no motor data: no gear ratio, no-load rpm or current. The motor response is therefore a model:
  - the motor stalls below the firmware's minimum PWM;
  - it reaches full speed with a 50 ms time constant.
  - With the simulation linked, `viewer/sim.py`'s skid-steer physics replaces this model.

## Run

### The ESP32 firmware

By default the emulated ESP32 runs Waveshare's factory firmware, the same file a UGV Rover is
flashed with. Get `UGV_RoverFACTORY-260706.zip` from the UGV Rover wiki ("ESP32 download tool"),
then:

```sh
mkdir -p cache/factory-fw/unpacked && unzip -j -o UGV_RoverFACTORY-260706.zip '*/bin/*' -d cache/factory-fw/unpacked
python3 scripts/factory-flash.py cache/factory-fw/unpacked cache/factory-fw/flash.bin
```

`factory-flash.py` places the four parts at the offsets their flash tool uses (bootloader 0x1000,
partitions 0x8000, OTA data 0xe000, app 0x10000). That build (Arduino-ESP32 3.0.7, ESP-IDF 5.1.4,
version string 0.96) boots on the emulated board, starts the IMU's DMP and drives. `ESP32_FW=source`
runs ugv_base_ros built from source instead (below).

```sh
sh firmware/fetch.sh && (cd firmware/build-src && pio run)   # the ESP32 firmware (PlatformIO)
sh run-link.sh                                                 # both emulators; the Orin drives and reads back
```

### See it in 3D

```sh
sh run-viewer.sh            # the ESP32 + the simulation; opens http://127.0.0.1:8000/ (drive with WASD)
ORIN=1 sh run-viewer.sh     # ... and the emulated Orin boots Linux and drives a square over /dev/ttyTHS1
WAVESHARE_IMAGE=~/Downloads/UGV_Rover_jetson_ros2.img sh run-viewer.sh
                            # ... the Orin boots Waveshare's own image instead (login jetson/jetson)
```

`viewer/sim.py` is the world: skid-steer physics (motor forces, the body's mass, and the sideways
tyre scrub a turn must overcome, 0.25 N·m: the firmware's wheel PIDs see each speed as 0 or
0.38 m/s, one encoder pulse per ~1 ms loop, and thrash; with too little scrub that thrashing steered
the rover off a straight line) with wheel slip and collisions against the room and boxes, the IMU's pose and rates and the battery fed back to the firmware, and a 360° lidar
raycast. It also sits on the UART wire between the Orin and the ESP32, passing the bytes through
and letting the page drive as a second host. The page draws Waveshare's rover model (URDF and STL
meshes from [ugv_ws](https://github.com/waveshareteam/ugv_ws), Apache-2.0, fetched by
`viewer/fetch-model.sh`), the true path (orange) against the firmware's odometry (blue), the lidar
scan and the two camera views.

### Waveshare's Jetson image

Waveshare's ready-made Orin image (`UGV_Rover_jetson_ros2.img`, L4T R36.3, Ubuntu 22.04) boots
unmodified from an emulated USB drive (copy-on-write: the image file is never written).
`scripts/waveshare-kernel.sh` extracts its kernel and the root partition's PARTUUID into
`cache/waveshare-orin/` (needs `brew install e2fsprogs`). Their app (`~/ugv_jetson/app.py`, started
from the `jetson` user's crontab) opens `/dev/ttyTHS1` and talks to the emulated ESP32.
`ORIN_SCRIPT=scripts/waveshare-login.txt` logs in and shows the app's log.

The emulated Orin has a USB Ethernet adapter (sbc-emu's `--net nat`), and the app's port 5000 is
forwarded to the host's 5050 (`APP_PORT`). macOS's AirPlay Receiver holds port 5000. Once the
image has booted (about a minute), Waveshare's control page opens at http://127.0.0.1:5050/ and
drives the simulated rover.

The page's video is the simulated pan-tilt camera, a picture of the very scene the 3D page shows:
`run-viewer.sh` opens the page headless in Chrome in camera mode (`/?camera=1`: the same three.js
scene, drawn from the pan-tilt camera, 640×480, 120° wide, without the page's helpers), which sends
each frame to `sim.py` (`/camera_frame`, raw RGB, about 15 a second). Another renderer (Godot, say)
can feed the same endpoint. Without one (`CAMERA_RENDER=0`, or no Chrome) `sim.py`'s own column
raycaster over the same room stands in. `sim.py` serves the picture at `/camera.ppm`. sbc-emu's
`--camera-source` feeds that to the emulated USB webcam. The image's `uvcvideo` driver makes it
`/dev/video0`, and Waveshare's app reads it with OpenCV and streams it as MJPEG. Keep one
view of their page open: every viewer's stream reads the one `cv2.VideoCapture` without a lock, so
with two the reads fail, the app reopens the camera, and both get a frame every few seconds (as it
would on the robot). Its battery readout shows 100 times the
voltage: Waveshare's ROS firmware reports centivolts (`ugv_advance.h`: `loadVoltage_V * 100`) and
their Jetson app shows the number as volts. Both are unmodified, so a real rover with this
firmware and app would show the same.

The lidar is there too. `sim.py --lidar` serves the simulated scan as the D500's own byte stream
(LD19 protocol: 47-byte packets, 12 points each, CRC-8). The Orin's `--usb-serial` turns it into a
USB serial port, `/dev/ttyACM0` at 230400 baud, which Waveshare's `ld19.launch.py` opens.
Angles follow the URDF's lidar mount (turned +90°) and the driver's `laser_scan_dir: True`.

Waveshare's ROS 2 workspace (`~/ugv_ws`) runs in their Docker container `ugv_jetson_ros_humble`
(an `nvidia/cuda:11.8` Ubuntu 22.04 image with ROS 2 Humble), which starts at boot. It uses
NVIDIA's container runtime, which needs the GPU stack: with `GPU=1` the Orin gets sbc-emu's GA10B
model, the image's own `nvmap` and `nvgpu` modules load, and the container comes up.

```sh
ROS=1 WAVESHARE_IMAGE=~/Downloads/UGV_Rover_jetson_ros2.img sh run-viewer.sh
```

`scripts/waveshare-ros.txt` does what their README says. It stops their app (it holds
`/dev/ttyTHS1`), then starts these in the container:
- `ugv_bringup bringup_lidar.launch.py`: chassis driver, LD19 lidar, rf2o laser odometry and
  odometry;
- gmapping SLAM: the parts of `ugv_slam gmapping.launch.py` that bringup does not already start;
- vizanti, their ROS web UI, with a layout that shows the map and the scan. It opens at
  http://127.0.0.1:5100/ (rosbridge on 5001).

Drive the rover from the 3D page (W/A/S/D) and the map builds up in vizanti: gmapping maps the
simulated room's walls and boxes from the emulated lidar.

Vizanti keeps its layout in the browser per site. A browser that opened it before keeps its old
layout until its site data for it is cleared, or open it as http://localhost:5100/ instead.

Checked with ROS's own tools in the container:
- `/scan` carries the simulated lidar at 10.00 Hz, with no lidar timeouts.
- `/odom` follows the ESP32's wheel odometry.
- `/cmd_vel` drives the simulated rover.

After a 0.2 m/s run, `/odom` read (1.585, 0.414), yaw 0.40, where the simulation's truth was
(1.587, 0.418), heading 0.39. After a turn at 0.5 rad/s it read (1.619, 0.376), yaw 2.00, against
the truth's (1.619, 0.380), heading 1.95. rf2o's laser odometry agrees, and vizanti on
http://127.0.0.1:5100/ shows the rover's TF.

Three details of Waveshare's software show up here as they would on the robot:
- The firmware's `T:13` (ROS velocity) does not reset its 3 s heartbeat, so the last `/cmd_vel` holds
  until the next one: publish a zero twist to stop.
- `ugv_bringup` opens `/dev/ttyTHS1` mid-line and, on the first parse error, flushes the port but
  keeps half a line. The spliced line can parse with keys missing, and the node dies
  (`KeyError: 'gx'`). `scripts/waveshare-ros.txt` pauses the ESP32's feedback (`{"T":131,"cmd":0}`)
  until the nodes have the port open.
- The lidar needs range noise (sim.py adds 10 mm): rf2o weights beams by `1/sqrt(...)` of range
  differences, and exactly equal neighbouring ranges make that infinite.

Speed: the launcher runs the Orin with `--threads multi` (a host thread per core). On one thread
the ROS stack fell behind real time: the lidar node reported timeouts, and `/scan` came at ~4 Hz.

The pan-tilt: esp32sim models the gimbal's two ST3215 bus servos on the ESP32's UART1. Waveshare's
firmware drives them and reads them back, and T:1001 reports `pan`/`tilt`. The board passes the
angles to sim.py (`"pt"`), which points the rendered camera and turns the model on the 3D page.
Waveshare's image is set up without the pan-tilt module (`config.yaml` `module_type: 0`, sent to
the ESP32 as `{"T":900,"main":2,"module":0}` at boot). Set `module_type: 2` there, as on a pan-tilt
rover, or send `{"T":900,"main":2,"module":2}`, and the gimbal commands (`T:133`/`T:134`, their
page's pan-tilt controls, ROS's joint states via ugv_driver) move it.

The twin runs until stopped (`TIMEOUT`, seconds, default a week). `run-link.sh` names its inputs at the top (the sbc-emu and esp32sim checkouts, the ESP32 ROM).
Logs go to `out/`.

## Layout

- `firmware/`: fetches Waveshare's firmware at a pinned commit (GPL-3.0; not copied here) and builds it
  with PlatformIO (`platformio.ini`: Arduino-ESP32 3.x and the library versions).
- `run-link.sh`, `run-viewer.sh`, `scripts/`: start the emulators and the Orin-side scripts.
- `viewer/`: the simulation (`sim.py`) and the 3D page.

## Same software as the robot: where it stands

Unmodified on both computers: Waveshare's factory ESP32 firmware, and their Jetson image (kernel,
initrd and command line as their extlinux.conf gives them, app, ROS 2 container).

| Hardware the software uses | Emulated | Difference from the robot |
|---|---|---|
| ESP32 motors, encoders, IMU (DMP), battery, OLED | yes | motor/vehicle physics are assumptions |
| Pan-tilt (two ST3215 bus servos; `PT=1`: module enabled as an owner configures it) | yes | load, stall and protections not modelled |
| LED lights (IO4, IO5) | yes | the beam's spread and fall-off are assumed |
| Jetson ↔ ESP32 UART (`/dev/ttyTHS1`) | yes | |
| Lidar (LD19 protocol on `/dev/ttyACM0`) | yes | the pan-tilt mast behind it is a 5 cm post (its sector, device angles 245–295°, falls inside the 225–315° Waveshare's driver masks); range noise is assumed |
| USB webcam (`/dev/video0`, YUYV + MJPEG, 3 sizes) | yes | a rendered world (the 3D page's scene) |
| USB sound card (ALSA card 3) | yes | `snd_usb_audio.index=3` stands in for the Orin's HDA/APE cards and the webcam's mic |
| Wi-Fi `wlan0` (AccessPopup hotspot, joining) | yes | a Broadcom BCM4350 (brcmfmac) in place of the RTL8822CE |
| Onboard Ethernet (RTL8111 on PCIe C8, `r8168`) | yes | MAC is locally administered; link always 1 Gbps |
| Thermal zones, cpufreq, INA3221, fan (nvfancontrol, nvpower, nvpmodel) | yes | simple thermal/power model |
| GPU on nvgpu's silicon path (ACR, PMU, devfreq; CUDA; the ROS container's NVIDIA runtime) | yes | firmware protocols modelled, NVIDIA's firmware not run; no real power gating. jtop runs, so Waveshare's app shows CPU/RAM/temperature |
| USB-C device mode (`l4tbr0` 192.168.55.1, gadget) | yes | an emulated PC on the cable: the board's ssh at 127.0.0.1:2222, serial console at 127.0.0.1:5800; dnsmasq still fails on the image's own config (port 53 held by systemd-resolved), as it would on the robot with that config |
| Boot chain (`nvbootctrl`) | partly | nv-l4t-bootloader-config passes (PMC scratch registers); slot queries need UEFI runtime services, which direct boot lacks |
| OAK-D depth camera | no | needs Intel's Myriad X and its XLink protocol |
| Console ttyTCU0 (their extlinux line, unchanged) | yes | it shares one host console with the SBSA UART |
| Speed | multi-threaded | slower than a real Orin under heavy load |
