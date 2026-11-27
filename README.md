# roversim: the Waveshare UGV Rover, emulated

The rover has two computers. This repository ties emulators of both together:

| On the robot | Emulated by | Software |
|---|---|---|
| Jetson Orin Nano 4GB (vision, planning) | [sbc-emu](https://github.com/joakimeriksson/sbc-emu) `--board jetson-orin-nano-4gb` | Linux, CUDA, TensorRT (JetPack 6) |
| ESP32 on Waveshare's General Driver for Robots (motors, encoders, IMU, battery, OLED) | [esp32sim](https://github.com/mikroverk/esp32sim) `--board waveshare-general-driver` | Waveshare's [ugv_base_ros](https://github.com/waveshareteam/ugv_base_ros), unmodified |

As on the robot, the Orin's 40-pin header UART (`/dev/ttyTHS1`) is wired to the ESP32's UART0, and the Orin
drives the base with Waveshare's JSON commands (`{"T":1,"L":0.3,"R":0.3}`). The ESP32 answers with
its base feedback (`{"T":1001,...}`: wheel speeds and odometry from the encoders, IMU, battery).
Here the wire is a TCP socket: esp32sim's `--uart-tcp` listens, sbc-emu's `--rover-uart` connects.

Step 2 puts both in a physics simulation: the board's `Drive` (esp32sim,
`esp32/src/board/general_driver.rs`) carries the motor drive out and the wheel speeds in, and the
IMU model takes a pose.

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
  - Step 2 replaces this with physics.

## Run

```sh
sh firmware/fetch.sh && (cd firmware/build-src && pio run)   # the ESP32 firmware (PlatformIO)
sh run-link.sh                                                 # both emulators; the Orin drives and reads back
```

### See it in 3D

```sh
sh run-viewer.sh            # the ESP32 + a bridge on its UART wire; opens http://127.0.0.1:8000/ (drive with WASD)
ORIN=1 sh run-viewer.sh     # ... and the emulated Orin boots Linux and drives a square over /dev/ttyTHS1
```

`viewer/bridge.py` passes the UART bytes through and turns the firmware's own odometry
(`odl`/`odr`) into a pose. The page draws Waveshare's rover model (URDF and STL meshes
from [ugv_ws](https://github.com/waveshareteam/ugv_ws), Apache-2.0, fetched by
`viewer/fetch-model.sh`) and the firmware's live feedback. The page can drive the rover too, as a
second host would. The pose comes from odometry, not physics: wheel slip and the IMU's heading are step 2.

`run-link.sh` names its inputs at the top (the sbc-emu and esp32sim checkouts, the ESP32 ROM).
Logs go to `out/`.

## Layout

- `firmware/`: fetches Waveshare's firmware at a pinned commit (GPL-3.0; not copied here) and builds it
  with PlatformIO (`platformio.ini`: Arduino-ESP32 3.x and the library versions).
- `run-link.sh`, `scripts/`: start both emulators and the Orin-side scripts.
