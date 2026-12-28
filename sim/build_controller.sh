#!/usr/bin/env bash
set -euo pipefail
output="${1:?Specify an output library path}"
cd "$(dirname "${BASH_SOURCE[0]}")/.."

echo "Building simulator controller from src/wall_follow.cpp"
"${CXX:-c++}" -std=c++17 -O2 -shared -fPIC -DLIDAR_NO_UART \
    -Iinclude -Ilib/LiDAR src/wall_follow.cpp lib/LiDAR/lidar.cpp \
    lib/LiDAR/crc_check.cpp sim/wall_follow_controller.cpp -o "$output"
