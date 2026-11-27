#!/bin/sh
# Waveshare's rover ESP32 firmware (GPL-3.0), unmodified, at a pinned commit: not copied into this repo.
set -eu
cd "$(dirname "$0")"
REV=2e7df97c331ff63e1481afb34feec52014a3632a
if [ ! -d src-ugv_base_ros/.git ]; then git clone -q https://github.com/waveshareteam/ugv_base_ros src-ugv_base_ros; fi
git -C src-ugv_base_ros -c advice.detachedHead=false checkout -q $REV
# PlatformIO compiles src/*: the sketch (converted as Arduino does) next to its headers; SCServo as a local library
rm -rf build-src && mkdir -p build-src/src build-src/lib
cp src-ugv_base_ros/ROS_Driver/*.h build-src/src/
cp src-ugv_base_ros/ROS_Driver/ROS_Driver.ino build-src/src/ROS_Driver.ino
cp -r src-ugv_base_ros/SCServo build-src/lib/SCServo
cp -r src-ugv_base_ros/ROS_Driver/data build-src/data
cp platformio.ini build-src/
