#!/bin/sh
# Waveshare's UGV Rover URDF and STL meshes (waveshareteam/ugv_ws, Apache-2.0), pinned, into model/.
set -eu
REV=${REV:-ros2-humble-develop}
base=https://raw.githubusercontent.com/waveshareteam/ugv_ws/$REV/src/ugv_main/ugv_description
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$here/model/meshes/ugv_rover"
curl -fsSL "$base/urdf/ugv_rover.urdf" -o "$here/model/ugv_rover.urdf"
for m in base_link left_up_wheel_link left_down_wheel_link right_up_wheel_link right_down_wheel_link \
         3d_camera_link base_lidar_link pt_base_link pt_link1 pt_link2 pt_camera_link; do
    curl -fsSL "$base/meshes/ugv_rover/$m.stl" -o "$here/model/meshes/ugv_rover/$m.stl"
done
echo "model/: $(ls "$here/model/meshes/ugv_rover" | wc -l | tr -d ' ') meshes and ugv_rover.urdf"
