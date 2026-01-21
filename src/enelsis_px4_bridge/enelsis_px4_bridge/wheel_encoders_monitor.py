#!/usr/bin/env python3
"""
Wheel Encoders Monitor Node

Subscribes to /fmu/out/wheel_encoders from PX4 via DDS bridge and:
1. Monitors encoder data (front steering angle, rear speed/distance)
2. Publishes diagnostic info
3. Can be extended to publish nav_msgs/Odometry for EKF fusion

Usage:
    ros2 run enelsis_px4_bridge wheel_encoders_monitor

Author: Generated for Ackermann Autonomous System
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import math

try:
    from px4_msgs.msg import WheelEncoders
except ImportError:
    print("ERROR: px4_msgs not found! Build px4_msgs package first:")
    print("  cd ~/px4_lidar_slam_ws")
    print("  colcon build --packages-select px4_msgs")
    exit(1)


class WheelEncodersMonitor(Node):
    """
    Monitor wheel encoder data from PX4

    WheelEncoders message structure (from PX4):
        uint64 timestamp           # microseconds
        float32[2] wheel_angle     # radians [rear=0, front=1]
        float32[2] wheel_speed_m_s # m/s [rear=0, front=1]
        float32[2] distance_m      # meters [rear=0, front=1]
    """

    def __init__(self):
        super().__init__('wheel_encoders_monitor')

        # Parameters
        self.declare_parameter('debug', True)
        self.declare_parameter('print_rate_hz', 2.0)

        self.debug = self.get_parameter('debug').value
        self.print_rate = self.get_parameter('print_rate_hz').value

        # QoS profile for PX4 topics (best effort, like sensors)
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriber
        self.sub = self.create_subscription(
            WheelEncoders,
            '/fmu/out/wheel_encoders',
            self.wheel_encoders_callback,
            qos_profile
        )

        # Stats
        self.msg_count = 0
        self.last_print_time = self.get_clock().now()

        self.get_logger().info('Wheel Encoders Monitor started')
        self.get_logger().info('Waiting for /fmu/out/wheel_encoders...')

    def wheel_encoders_callback(self, msg: WheelEncoders):
        """Process wheel encoder data from PX4"""
        self.msg_count += 1

        # Extract data
        # Index 0 = rear wheel (drive), Index 1 = front wheel (steering)
        front_angle_rad = msg.wheel_angle[1]
        front_angle_deg = math.degrees(front_angle_rad)

        rear_speed_m_s = msg.wheel_speed_m_s[0]
        rear_distance_m = msg.distance_m[0]

        # Print at specified rate
        now = self.get_clock().now()
        dt = (now - self.last_print_time).nanoseconds / 1e9

        if dt >= (1.0 / self.print_rate):
            self.last_print_time = now

            if self.debug:
                self.get_logger().info(
                    f'Encoders #{self.msg_count}: '
                    f'Front={front_angle_deg:+6.2f}° | '
                    f'Rear: {rear_speed_m_s:+6.3f} m/s, {rear_distance_m:+8.3f} m'
                )


def main(args=None):
    rclpy.init(args=args)
    node = WheelEncodersMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


