#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from sensor_msgs.msg import Imu
from px4_msgs.msg import VehicleAttitude, SensorCombined

class Px4ToImuBridge(Node):
    def __init__(self):
        super().__init__('px4_to_imu_bridge')

        # PX4 uXRCE-DDS topics are commonly BEST_EFFORT; match it explicitly.
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.declare_parameter('att_topic', '/fmu/out/vehicle_attitude')
        self.declare_parameter('sc_topic',  '/fmu/out/sensor_combined')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('imu_topic', '/imu/data')

        self.att_topic = self.get_parameter('att_topic').get_parameter_value().string_value
        self.sc_topic  = self.get_parameter('sc_topic').get_parameter_value().string_value
        self.imu_frame = self.get_parameter('imu_frame').get_parameter_value().string_value
        self.imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value

        self.last_q = None  # (w,x,y,z)
        self.last_gyro = None  # (x,y,z) rad/s
        self.last_accel = None # (x,y,z) m/s^2 approx

        self.sub_att = self.create_subscription(VehicleAttitude, self.att_topic, self.cb_att, qos)
        self.sub_sc  = self.create_subscription(SensorCombined, self.sc_topic, self.cb_sc, qos)

        self.pub_imu = self.create_publisher(Imu, self.imu_topic, 10)

        self.timer = self.create_timer(0.01, self.publish_imu)  # 100 Hz

        self.get_logger().info(f"Subscribed: {self.att_topic}, {self.sc_topic}")
        self.get_logger().info(f"Publishing: {self.imu_topic} frame_id={self.imu_frame}")
        self.get_logger().info("FRD→FLU dönüşümü aktif: y=-y, z=-z")

    def cb_att(self, msg: VehicleAttitude):
        # PX4 VehicleAttitude.q is [w, x, y, z]
        self.last_q = (float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3]))

    def cb_sc(self, msg: SensorCombined):
        # gyro_rad is [x,y,z] rad/s
        self.last_gyro = (float(msg.gyro_rad[0]), float(msg.gyro_rad[1]), float(msg.gyro_rad[2]))
        # accel is [x,y,z] m/s^2
        self.last_accel = (float(msg.accelerometer_m_s2[0]), float(msg.accelerometer_m_s2[1]), float(msg.accelerometer_m_s2[2]))

    def publish_imu(self):
        if self.last_q is None and self.last_gyro is None and self.last_accel is None:
            return

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self.imu_frame

        if self.last_q is not None:
            w,x,y,z = self.last_q
            # sensor_msgs/Imu quaternion is x,y,z,w
            imu.orientation.x = x
            imu.orientation.y = y
            imu.orientation.z = z
            imu.orientation.w = w
        else:
            imu.orientation_covariance[0] = -1.0

        if self.last_gyro is not None:
            gx,gy,gz = self.last_gyro
            # KRİTİK: PX4 FRD (Forward-Right-Down) → ROS FLU (Forward-Left-Up) dönüşümü
            # FRD: x=forward, y=right, z=down
            # FLU: x=forward, y=left, z=up
            # Dönüşüm: y = -y, z = -z
            imu.angular_velocity.x = gx   # x aynı kalır (forward)
            imu.angular_velocity.y = -gy  # y ters çevrilir (right → left)
            imu.angular_velocity.z = -gz  # z ters çevrilir (down → up)
        else:
            imu.angular_velocity_covariance[0] = -1.0

        if self.last_accel is not None:
            ax,ay,az = self.last_accel
            # KRİTİK: PX4 FRD → ROS FLU dönüşümü (gyro ile aynı)
            imu.linear_acceleration.x = ax    # x aynı kalır (forward)
            imu.linear_acceleration.y = -ay   # y ters çevrilir (right → left)
            imu.linear_acceleration.z = -az    # z ters çevrilir (down → up)
        else:
            imu.linear_acceleration_covariance[0] = -1.0

        self.pub_imu.publish(imu)

def main():
    rclpy.init()
    node = Px4ToImuBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
