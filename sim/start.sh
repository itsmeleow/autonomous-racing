#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/foxy/setup.bash
source /sim_ws/install/local_setup.bash

mkdir -p /tmp/hallway
cd /project
python3 sim/hallway_map.py "$SIM_TRACK"
bash sim/build_controller.sh /tmp/hallway/controller.so
export DISPLAY=:99
processes=()
trap 'kill "${processes[@]}" 2>/dev/null || true' EXIT
trap 'exit 0' INT TERM
Xvfb "$DISPLAY" -screen 0 1280x800x24 & processes+=("$!")
for attempt in {1..50}; do
    [[ -S /tmp/.X11-unix/X99 ]] && break
    sleep 0.1
done
x11vnc -display "$DISPLAY" -localhost -forever -shared -nopw -rfbport 5900 & processes+=("$!")
websockify --web /usr/share/novnc 8080 localhost:5900 & processes+=("$!")
ros2 launch f1tenth_gym_ros gym_bridge_launch.py & processes+=("$!")
python3 /project/sim/ros_controller.py & processes+=("$!")
wait -n
