#!/usr/bin/env python3
"""
Simple Obstacle Stop Behavior
Düz bir doğrultuda en düşük hızda gider, engel görünce durur
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math

class SimpleObstacleStop(Node):
    def __init__(self):
        super().__init__('simple_obstacle_stop')
        
        # Parameters
        self.declare_parameter('forward_speed', 0.1)  # İleri hız (m/s) - EN DÜŞÜK
        self.declare_parameter('obstacle_distance', 0.5)  # Engel mesafesi (m) - bu mesafede dur
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('forward_angle_range', 30.0)  # İleri açı aralığı (derece) - önüne bak
        
        self.forward_speed = self.get_parameter('forward_speed').get_parameter_value().double_value
        self.obstacle_distance = self.get_parameter('obstacle_distance').get_parameter_value().double_value
        scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        forward_angle_range = self.get_parameter('forward_angle_range').get_parameter_value().double_value
        
        # Forward angle range (radyan)
        self.forward_angle_min = -math.radians(forward_angle_range / 2.0)
        self.forward_angle_max = math.radians(forward_angle_range / 2.0)
        
        # Subscribers
        self.sub_scan = self.create_subscription(
            LaserScan,
            scan_topic,
            self.cb_scan,
            10
        )
        
        # Publishers
        self.pub_cmd_vel = self.create_publisher(
            Twist,
            cmd_vel_topic,
            10
        )
        
        # State
        self.obstacle_detected = False
        self.last_scan_time = None
        
        # Timer for safety (eğer scan gelmezse dur)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        
        self.get_logger().info('Simple Obstacle Stop başlatıldı')
        self.get_logger().info(f'  Forward speed: {self.forward_speed} m/s')
        self.get_logger().info(f'  Obstacle distance: {self.obstacle_distance} m')
        self.get_logger().info(f'  Forward angle range: ±{forward_angle_range/2.0}°')
    
    def cb_scan(self, msg: LaserScan):
        """LaserScan callback - engel tespiti"""
        self.last_scan_time = self.get_clock().now()
        
        # İleri yöndeki noktaları kontrol et
        obstacle_in_front = False
        min_distance = float('inf')
        
        for i, range_val in enumerate(msg.ranges):
            # Geçerli range kontrolü
            if range_val < msg.range_min or range_val > msg.range_max:
                continue
            if math.isnan(range_val) or math.isinf(range_val):
                continue
            
            # Açıyı hesapla
            angle = msg.angle_min + i * msg.angle_increment
            
            # İleri yön aralığında mı?
            if self.forward_angle_min <= angle <= self.forward_angle_max:
                # Engel mesafesinden yakın mı?
                if range_val < self.obstacle_distance:
                    obstacle_in_front = True
                    if range_val < min_distance:
                        min_distance = range_val
        
        self.obstacle_detected = obstacle_in_front
        
        if obstacle_in_front:
            self.get_logger().info(f'⚠️  ENGEL TESPİT EDİLDİ! Mesafe: {min_distance:.2f} m - DURUYOR')
        else:
            self.get_logger().debug(f'Engel yok, ileri gidiyor...')
    
    def timer_callback(self):
        """Timer callback - CMD_VEL yayınla"""
        # Scan timeout kontrolü (1 saniye)
        if self.last_scan_time is None:
            # Henüz scan gelmedi
            self.publish_stop()
            return
        
        elapsed = (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9
        if elapsed > 1.0:
            # Scan timeout - dur
            self.get_logger().warn('Scan timeout - duruyor')
            self.publish_stop()
            return
        
        # Engel tespiti
        if self.obstacle_detected:
            # Engel var - dur
            self.publish_stop()
        else:
            # Engel yok - ileri git
            self.publish_forward()
    
    def publish_forward(self):
        """İleri git komutu yayınla"""
        msg = Twist()
        msg.linear.x = self.forward_speed  # İleri (ENU frame)
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        self.pub_cmd_vel.publish(msg)
    
    def publish_stop(self):
        """Dur komutu yayınla"""
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = 0.0
        self.pub_cmd_vel.publish(msg)

def main():
    rclpy.init()
    node = SimpleObstacleStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Durdur
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()




