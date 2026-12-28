# Gym ROS simulator

See the [project README](../README.md) for build and launch commands. The
container compiles the current `src/wall_follow.cpp` and LD19 decoder at each
startup. Use RViz's **2D Pose Estimate** tool to reposition or reset the car.

`SIM_TRACK` accepts `straight`, `l`, `square`, or a `.track` file path
relative to the project root. The first data line gives the start x, y, and
heading in radians. Each following line gives the two endpoints of a wall as
`x1 y1 x2 y2` in metres.

Gym ranges become 47-byte LD19 packets with millimetre distances, clockwise
angles, and CRC8. After decoding, the simulator computes sector minima and
passes them to `WallFollower::update` with the elapsed scan time in seconds.
Steering is normalized from -1 (right) to +1 (left). Throttle zero holds
neutral, and positive throttle scales speed up to `SIM_SPEED` (1 m/s by default)
when approaching walls or corners.

To replay a raw LD19 byte capture under the project root:

```sh
SIM_LIDAR_REPLAY=captures/hallway.bin docker compose -f sim/compose.yaml up -d
```

Raw replay batches bytes at the nominal 230400-baud line rate. Recorded
distances are independent of simulated vehicle motion. Delivery ending
triggers scan loss, and resetting the pose rewinds the capture. The host
run covers decoding and control logic. The Nano bench tests cover scheduling,
UART buffering, and PWM output.
