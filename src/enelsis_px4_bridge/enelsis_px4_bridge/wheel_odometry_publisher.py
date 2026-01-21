#!/usr/bin/env python3
"""
Wheel Odometry Publisher with Ackermann Kinematics

Subscribes to /fmu/out/wheel_encoders from PX4 and publishes nav_msgs/Odometry
using proper Ackermann steering kinematics for accurate position estimation.

Ackermann Kinematics:
    - Front steering angle (δ) from encoder
    - Rear wheel linear velocity (v) from encoder
    - Instantaneous turning radius: R = L / tan(δ)
    - Angular velocity: ω = v * tan(δ) / L
    - Linear velocity components: vx = v * cos(θ), vy = 0 (nonholonomic)

Odometry Integration:
    x(t+dt) = x(t) + v * cos(θ) * dt
    y(t+dt) = y(t) + v * sin(θ) * dt
    θ(t+dt) = θ(t) + ω * dt

Frame Conventions:
    - base_link: Robot center
    - odom: Odometry frame (integrated position)
    - REP-103: x=forward, y=left, z=up (ROS standard)

Author: Generated for Autonomous Ackermann Rover
Date: 2026-01-21
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import math
import numpy as np
from geometry_msgs.msg import TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

try:
    from px4_msgs.msg import WheelEncoders
except ImportError:
    print("ERROR: px4_msgs not found! Build px4_msgs package first:")
    print("  cd ~/px4_lidar_slam_ws")
    print("  colcon build --packages-select px4_msgs")
    exit(1)


class WheelOdometryPublisher(Node):
    """
    Converts wheel encoder data to odometry using Ackermann kinematics

    Subscribed Topics:
        /fmu/out/wheel_encoders (px4_msgs/WheelEncoders) - Encoder data from PX4

    Published Topics:
        /wheel_odom (nav_msgs/Odometry) - Wheel odometry for EKF fusion
        /tf (tf2_msgs/TFMessage) - odom→base_link transform
    """

    def __init__(self):
        super().__init__('wheel_odometry_publisher')

        # Declare parameters
        self.declare_parameter('wheelbase', 0.9)           # meters (90cm measured)
        self.declare_parameter('track_width', 0.5)         # meters (50cm measured)
        self.declare_parameter('publish_tf', True)         # Publish odom→base_link TF
        self.declare_parameter('odom_frame', 'odom')       # Odometry frame
        self.declare_parameter('base_frame', 'base_link')  # Robot base frame
        self.declare_parameter('debug', False)             # Debug output

        # Get parameters
        self.wheelbase = self.get_parameter('wheelbase').value
        self.track_width = self.get_parameter('track_width').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.debug = self.get_parameter('debug').value

        # Odometry state
        self.x = 0.0          # Position x (m)
        self.y = 0.0          # Position y (m)
        self.theta = 0.0      # Heading (rad)
        self.vx = 0.0         # Linear velocity x (m/s)
        self.vy = 0.0         # Linear velocity y (m/s) - always 0 for Ackermann
        self.omega = 0.0      # Angular velocity (rad/s)

        # Timestamp tracking
        self.last_time = None

        # QoS profile for PX4 topics (best effort)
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

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)

        # TF broadcaster
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)

        # Statistics
        self.msg_count = 0

        self.get_logger().info('Wheel Odometry Publisher started')
        self.get_logger().info(f'Wheelbase: {self.wheelbase:.3f} m')
        self.get_logger().info(f'Track width: {self.track_width:.3f} m')
        self.get_logger().info(f'Publishing odometry to: {self.odom_frame} → {self.base_frame}')

    def quaternion_from_euler(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion (ZYX convention)"""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = Quaternion()
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q

    def wheel_encoders_callback(self, msg: WheelEncoders):
        """Process wheel encoder data and compute odometry"""
        self.msg_count += 1

        # Extract data
        # Index 0 = rear wheel (drive), Index 1 = front wheel (steering)
        steering_angle_rad = msg.wheel_angle[1]   # Front steering angle (rad)
        rear_speed_m_s = msg.wheel_speed_m_s[0]   # Rear wheel linear speed (m/s)

        # Get current time
        current_time = self.get_clock().now()

        # Initialize timestamp on first message
        if self.last_time is None:
            self.last_time = current_time
            self.get_logger().info('Odometry initialized')
            return

        # Calculate time delta
        dt = (current_time - self.last_time).nanoseconds / 1e9  # Convert to seconds
        self.last_time = current_time

        # Validate dt (skip if too large or zero)
        if dt <= 0 or dt > 1.0:
            self.get_logger().warn(f'Invalid dt: {dt:.3f}s, skipping update')
            return

        # ===== ACKERMANN KINEMATICS =====

        # Check for straight driving (small steering angle)
        ANGLE_THRESHOLD = 0.01  # rad (~0.57°)

        if abs(steering_angle_rad) < ANGLE_THRESHOLD:
            # Straight line motion
            self.vx = rear_speed_m_s
            self.vy = 0.0
            self.omega = 0.0

            # Update position (simple integration)
            self.x += self.vx * math.cos(self.theta) * dt
            self.y += self.vx * math.sin(self.theta) * dt
            # theta unchanged

        else:
            # Curved motion (Ackermann steering)
            # Instantaneous turning radius: R = L / tan(δ)
            tan_delta = math.tan(steering_angle_rad)
            turning_radius = self.wheelbase / tan_delta

            # Angular velocity: ω = v * tan(δ) / L
            self.omega = rear_speed_m_s * tan_delta / self.wheelbase

            # Linear velocities in robot frame
            self.vx = rear_speed_m_s
            self.vy = 0.0  # Nonholonomic constraint (no lateral slip)

            # Update heading
            self.theta += self.omega * dt

            # Normalize theta to [-π, π]
            self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

            # Update position (arc motion)
            # For small dt, can use simple integration
            # More accurate: use arc length and center of rotation
            if abs(self.omega) > 1e-6:
                # Arc length
                arc_length = rear_speed_m_s * dt
                # Average heading during dt
                theta_avg = self.theta - self.omega * dt * 0.5
                # Position update
                self.x += arc_length * math.cos(theta_avg)
                self.y += arc_length * math.sin(theta_avg)
            else:
                # Fallback to straight line
                self.x += self.vx * math.cos(self.theta) * dt
                self.y += self.vx * math.sin(self.theta) * dt

        # ===== PUBLISH ODOMETRY =====

        # Create odometry message
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        # Position
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        # Orientation (quaternion from yaw)
        odom.pose.pose.orientation = self.quaternion_from_euler(0.0, 0.0, self.theta)

        # Velocity (in robot frame)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.omega

        # Covariance matrices (placeholder - tune based on sensor accuracy)
        # Pose covariance (x, y, z, roll, pitch, yaw)
        odom.pose.covariance = [
            0.001, 0.0,   0.0, 0.0, 0.0, 0.0,  # x
            0.0,   0.001, 0.0, 0.0, 0.0, 0.0,  # y
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,  # z (unused)
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,  # roll (unused)
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,  # pitch (unused)
            0.0,   0.0,   0.0, 0.0, 0.0, 0.01  # yaw
        ]

        # Twist covariance (vx, vy, vz, wx, wy, wz)
        odom.twist.covariance = [
            0.002, 0.0,   0.0, 0.0, 0.0, 0.0,  # vx
            0.0,   0.002, 0.0, 0.0, 0.0, 0.0,  # vy
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,  # vz (unused)
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,  # wx (unused)
            0.0,   0.0,   0.0, 0.0, 0.0, 0.0,  # wy (unused)
            0.0,   0.0,   0.0, 0.0, 0.0, 0.02  # wz
        ]

        # Publish odometry
        self.odom_pub.publish(odom)

        # ===== PUBLISH TF =====

        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame

            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation = self.quaternion_from_euler(0.0, 0.0, self.theta)

            self.tf_broadcaster.sendTransform(t)

        # Debug output
        if self.debug and self.msg_count % 50 == 0:
            self.get_logger().info(
                f'Odom #{self.msg_count}: '
                f'Pos=({self.x:.2f}, {self.y:.2f})m, '
                f'θ={math.degrees(self.theta):.1f}°, '
                f'v={self.vx:.2f}m/s, ω={math.degrees(self.omega):.1f}°/s'
            )


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


