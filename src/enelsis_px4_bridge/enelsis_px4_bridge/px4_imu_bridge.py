#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from px4_msgs.msg import SensorCombined
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

class PX4ImuBridge(Node):
    def __init__(self):
        super().__init__('px4_imu_bridge')
        
        # BEST_EFFORT QoS profile (PX4 /fmu/out publisher'ları BEST_EFFORT kullanır)
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10
        )
        
        # PX4 SensorCombined subscriber
        self.subscription = self.create_subscription(
            SensorCombined,
            '/fmu/out/sensor_combined',
            self.sensor_combined_callback,
            qos_profile
        )
        
        # ROS2 standard Imu publisher
        self.publisher = self.create_publisher(
            Imu,
            '/imu/data',
            qos_profile
        )
        
        self.get_logger().info('PX4 IMU Bridge started. Subscribing to /fmu/out/sensor_combined, publishing to /imu/data')

    def sensor_combined_callback(self, msg):
        imu_msg = Imu()
        
        # Header
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'
        
        # Linear acceleration (m/s^2)
        imu_msg.linear_acceleration.x = float(msg.accelerometer_m_s2[0])
        imu_msg.linear_acceleration.y = float(msg.accelerometer_m_s2[1])
        imu_msg.linear_acceleration.z = float(msg.accelerometer_m_s2[2])
        
        # Angular velocity (rad/s)
        imu_msg.angular_velocity.x = float(msg.gyro_rad[0])
        imu_msg.angular_velocity.y = float(msg.gyro_rad[1])
        imu_msg.angular_velocity.z = float(msg.gyro_rad[2])
        
        # Orientation covariance (unknown)
        imu_msg.orientation_covariance[0] = -1.0
        
        # Angular velocity covariance (unknown)
        imu_msg.angular_velocity_covariance[0] = -1.0
        
        # Linear acceleration covariance (unknown)
        imu_msg.linear_acceleration_covariance[0] = -1.0
        
        self.publisher.publish(imu_msg)

def main(args=None):
    rclpy.init(args=args)
    px4_imu_bridge = PX4ImuBridge()
    
    try:
        rclpy.spin(px4_imu_bridge)
    except KeyboardInterrupt:
        pass
    finally:
        px4_imu_bridge.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

