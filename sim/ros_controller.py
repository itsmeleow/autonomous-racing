"""Connect ROS LaserScan and Ackermann commands to the firmware controller."""
import ctypes as C
import math
import os
import time

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Controller(Node):
    def __init__(self):
        super().__init__("hallway_controller")
        self.speed = float(os.environ["SIM_SPEED"])
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError("SIM_SPEED must be positive and finite")
        self.library = C.CDLL("/tmp/hallway/controller.so")
        self.library.actuator_period_ms.restype = C.c_uint
        self.library.reset_controller.restype = None
        self.library.submit_scan.argtypes = [C.POINTER(C.c_float), C.c_uint32, C.c_uint32]
        self.library.submit_scan.restype = None
        self.library.actuate.argtypes = [C.c_uint32, C.c_bool, C.POINTER(C.c_double),
                                        C.POINTER(C.c_bool), C.POINTER(C.c_int)]
        self.library.actuate.restype = C.c_char_p
        self.library.speed_scale.argtypes = []
        self.library.speed_scale.restype = C.c_double
        self.recording = None
        replay_path = os.environ.get("SIM_LIDAR_REPLAY")
        if replay_path:
            self.library.submit_lidar_bytes.argtypes = [
                C.POINTER(C.c_uint8), C.c_size_t, C.c_uint32
            ]
            self.library.submit_lidar_bytes.restype = None
            self.recording = open(replay_path, "rb")
        self.start = time.monotonic()
        self.last_scan = 0
        self.status = None
        self.publisher = self.create_publisher(AckermannDriveStamped, "/drive", 10)
        if self.recording is None:
            self.create_subscription(LaserScan, "/scan", self.scan, qos_profile_sensor_data)
        else:
            self.create_timer(0.1, self.replay_bytes)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.reset, 10)
        self.create_timer(self.library.actuator_period_ms() / 1000, self.tick)

    def now(self):
        return int((time.monotonic() - self.start) * 1000)

    def reset(self, _message):
        self.library.reset_controller()
        if self.recording is not None:
            self.recording.seek(0)
        self.last_scan = self.now()
        self.tick()

    def replay_bytes(self):
        # 230400 baud, 8N1: ten wire bits per byte, delivered in 100 ms batches.
        data = self.recording.read(2304)
        if data:
            buffer = (C.c_uint8 * len(data)).from_buffer_copy(data)
            self.library.submit_lidar_bytes(buffer, len(data), self.now())

    def scan(self, message):
        now = self.now()
        if now - self.last_scan < 100:
            return
        self.last_scan = now
        bins = (C.c_float * 360)()
        # LaserScan angles increase counterclockwise, while firmware bins increase clockwise.
        increment = message.angle_increment
        if not math.isfinite(increment) or increment <= 0 or not math.isfinite(message.angle_min):
            return
        # The upstream bridge reports FOV / count. Gym includes both endpoints.
        if len(message.ranges) > 1:
            increment = (message.angle_max - message.angle_min) / (len(message.ranges) - 1)
        for index, distance in enumerate(message.ranges):
            if not message.range_min <= distance <= message.range_max or not 0 < distance <= 12:
                continue
            bin_index = round(-math.degrees(message.angle_min + index * increment)) % 360
            if not bins[bin_index] or distance < bins[bin_index]:
                bins[bin_index] = distance
        self.library.submit_scan(bins, now, 100)

    def tick(self):
        steer, drive, throttle = C.c_double(), C.c_bool(), C.c_int()
        status = self.library.actuate(self.now(), False, C.byref(steer),
                                      C.byref(drive), C.byref(throttle)).decode()
        command = AckermannDriveStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.drive.steering_angle = 0.45 * steer.value
        scale = self.library.speed_scale() if drive.value else 0.0
        command.drive.speed = self.speed * scale
        self.publisher.publish(command)
        if status != self.status:
            self.get_logger().info(f"{status} | {throttle.value} µs")
            self.status = status


if __name__ == "__main__":
    rclpy.init()
    controller = Controller()
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        if controller.recording is not None:
            controller.recording.close()
        controller.destroy_node()
        rclpy.shutdown()
