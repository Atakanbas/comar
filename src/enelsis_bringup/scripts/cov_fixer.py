#!/usr/bin/env python3
"""
Covariance Fixer Node
RF2O ve IMU covariance'larını düzeltir (0 olanları makul değerlerle doldurur)
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

class CovFixer(Node):
    def __init__(self):
        super().__init__('cov_fixer')

        # RF2O odometry subscriber ve publisher
        self.sub_odom = self.create_subscription(
            Odometry, 
            '/rf2o/odom', 
            self.cb_odom, 
            50
        )
        self.pub_odom = self.create_publisher(
            Odometry, 
            '/rf2o/odom_cov', 
            50
        )

        # IMU subscriber ve publisher
        self.sub_imu = self.create_subscription(
            Imu, 
            '/imu/data', 
            self.cb_imu, 
            200
        )
        self.pub_imu = self.create_publisher(
            Imu, 
            '/imu/data_cov', 
            200
        )

        # RF2O odom için makul (başlangıç) kovaryanslar
        self.odom_pose_cov = [0.0] * 36
        self.odom_twist_cov = [0.0] * 36

        # x, y (m^2) - index 0 ve 7 - RF2O translation GÜÇLÜ ama abartısız (production kalitesi)
        # Production kalitesi: Aşırı düşük covariance gürültüyü "gerçek hareket" sanır
        self.odom_pose_cov[0] = 0.02**2  # x position variance (realistic: 0.015^2'den 0.02^2'ye - abartısız)
        self.odom_pose_cov[7] = 0.02**2  # y position variance (realistic: 0.015^2'den 0.02^2'ye - abartısız)
        # yaw (rad^2) - index 35 (Rz) - RF2O yaw KAPALI (yüksek covariance, kullanılmayacak)
        self.odom_pose_cov[35] = 999.0  # yaw orientation variance (çok yüksek, RF2O yaw KAPALI, IMU kullanılacak)

        # vx, vy (m/s)^2 - index 0 ve 7 - RF2O linear velocity GÜÇLÜ ama abartısız (production kalitesi)
        self.odom_twist_cov[0] = 0.04**2  # vx velocity variance (realistic: 0.03^2'den 0.04^2'ye - abartısız)
        self.odom_twist_cov[7] = 0.04**2  # vy velocity variance (realistic: 0.03^2'den 0.04^2'ye - abartısız)
        # vyaw (rad/s)^2 - index 35 - RF2O vyaw KAPALI (yüksek covariance, kullanılmayacak)
        self.odom_twist_cov[35] = 999.0  # vyaw angular velocity variance (çok yüksek, RF2O vyaw KAPALI, IMU kullanılacak)

        # IMU gyro covariance (rad/s)^2 - 3x3 matris (row-major, 9 eleman)
        # KRİTİK: -1 olmamalı, EKF -1 görürse IMU'yu yok sayar
        # OPTİMİZE: Sadece vyaw (gyro z) kullanılıyor, diğerleri yüksek tutuluyor
        # Diagonal: [xx, xy, xz, yx, yy, yz, zx, zy, zz]
        # Index:    [0,  1,  2,  3,  4,  5,  6,  7,  8]
        self.gyro_cov = [0.0] * 9
        self.gyro_cov[0] = 0.5**2   # gyro x variance (yüksek, kullanılmıyor)
        self.gyro_cov[4] = 0.5**2   # gyro y variance (yüksek, kullanılmıyor)
        self.gyro_cov[8] = 0.01**2  # gyro z variance (vyaw) - OPTİMİZE: 0.03^2→0.01^2 (IMU gyro çok güvenilir, daha stabil)

        # Orientation covariance (rad^2) - 3x3 matris (row-major, 9 eleman)
        # KRİTİK: Orientation KAPALI (drift önleme), ama -1 olmamalı
        # OPTİMİZE: Orientation kullanılmıyor, yüksek tutuyoruz
        # Diagonal: [xx, xy, xz, yx, yy, yz, zx, zy, zz]
        # Index:    [0,  1,  2,  3,  4,  5,  6,  7,  8]
        self.ori_cov = [0.0] * 9
        self.ori_cov[0] = 99999.0  # roll variance (2D'de kullanılmaz, yüksek)
        self.ori_cov[4] = 99999.0  # pitch variance (2D'de kullanılmaz, yüksek)
        self.ori_cov[8] = 99999.0  # yaw variance - OPTİMİZE: 0.05^2→99999 (orientation KAPALI, drift önleme)

        # Linear accel covariance (kullanmıyoruz ama doldur)
        self.acc_cov = [0.0] * 9
        self.acc_cov[0] = self.acc_cov[4] = self.acc_cov[8] = 0.5**2

        self.get_logger().info('Covariance Fixer başlatıldı')
        self.get_logger().info('  RF2O: /rf2o/odom -> /rf2o/odom_cov')
        self.get_logger().info('  IMU: /imu/data -> /imu/data_cov')

    def cb_odom(self, msg: Odometry):
        """RF2O odometry covariance düzelt"""
        # Frame ID'leri tutarlı yap
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        
        # Covariance'ları doldur
        msg.pose.covariance = self.odom_pose_cov
        msg.twist.covariance = self.odom_twist_cov
        
        self.pub_odom.publish(msg)

    def cb_imu(self, msg: Imu):
        """IMU covariance düzelt"""
        # Frame ID tutarlı yap
        msg.header.frame_id = 'imu_link'
        
        # KRİTİK: Covariance'ları MUTLAKA doldur (-1 olmamalı)
        # Eğer orijinal mesajda -1 varsa, override et
        # EKF -1 görürse IMU'yu yok sayar → robot dönmez
        
        # Orientation covariance: Eğer -1 ise "orientation yok" demektir
        # Ama biz orientation kullanıyoruz (yaw için), o yüzden doldur
        # ROS2'de covariance array'leri tuple olabilir, list'e çevir
        for i in range(9):
            msg.orientation_covariance[i] = float(self.ori_cov[i])
        
        # Angular velocity covariance: Eğer -1 ise "gyro yok" demektir
        # Ama biz gyro kullanıyoruz (vyaw için), o yüzden doldur
        for i in range(9):
            msg.angular_velocity_covariance[i] = float(self.gyro_cov[i])
        
        # Linear acceleration covariance (kullanmıyoruz ama doldur)
        for i in range(9):
            msg.linear_acceleration_covariance[i] = float(self.acc_cov[i])
        
        self.pub_imu.publish(msg)

def main():
    rclpy.init()
    node = CovFixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

