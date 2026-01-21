#!/usr/bin/env python3
"""
Scan Preprocessor Node
LiDAR scan verilerini temizler: range clipping, outlier filtering
Production kalitesi için kritik: motion distortion ve gürültüyü azaltır
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import numpy as np

class ScanPreprocessor(Node):
    def __init__(self):
        super().__init__('scan_preprocessor')
        
        # Parameters
        self.declare_parameter('min_range', 0.15)  # Minimum range (m) - çok yakın gürültüyü kırp
        self.declare_parameter('max_range', 12.0)  # Maximum range (m) - YDLIDAR G2 için
        self.declare_parameter('range_filter_enabled', True)
        self.declare_parameter('outlier_filter_enabled', True)
        self.declare_parameter('outlier_threshold', 0.3)  # Outlier threshold (m) - komşu noktalardan çok farklı olanları kırp
        
        self.min_range = self.get_parameter('min_range').get_parameter_value().double_value
        self.max_range = self.get_parameter('max_range').get_parameter_value().double_value
        self.range_filter_enabled = self.get_parameter('range_filter_enabled').get_parameter_value().bool_value
        self.outlier_filter_enabled = self.get_parameter('outlier_filter_enabled').get_parameter_value().bool_value
        self.outlier_threshold = self.get_parameter('outlier_threshold').get_parameter_value().double_value
        
        # Subscriber ve Publisher
        self.sub_scan = self.create_subscription(
            LaserScan,
            '/scan_raw',  # Input: ham scan (YDLIDAR'dan gelen)
            self.cb_scan,
            50
        )
        self.pub_scan = self.create_publisher(
            LaserScan,
            '/scan',  # Output: temizlenmiş scan (RF2O ve SLAM için)
            50
        )
        
        self.get_logger().info('Scan Preprocessor başlatıldı')
        self.get_logger().info(f'  Min range: {self.min_range} m')
        self.get_logger().info(f'  Max range: {self.max_range} m')
        self.get_logger().info(f'  Range filter: {self.range_filter_enabled}')
        self.get_logger().info(f'  Outlier filter: {self.outlier_filter_enabled}')
    
    def cb_scan(self, msg: LaserScan):
        """Scan verisini temizle ve yayınla"""
        filtered_scan = LaserScan()
        filtered_scan.header = msg.header
        filtered_scan.angle_min = msg.angle_min
        filtered_scan.angle_max = msg.angle_max
        filtered_scan.angle_increment = msg.angle_increment
        filtered_scan.time_increment = msg.time_increment
        filtered_scan.scan_time = msg.scan_time
        filtered_scan.range_min = max(msg.range_min, self.min_range)  # Minimum range'i yükselt
        filtered_scan.range_max = min(msg.range_max, self.max_range)  # Maximum range'i sınırla
        
        # Range değerlerini kopyala
        ranges = list(msg.ranges)
        
        # 1. Range filtering: çok yakın ve çok uzak değerleri kırp
        if self.range_filter_enabled:
            for i in range(len(ranges)):
                if ranges[i] < self.min_range or ranges[i] > self.max_range:
                    ranges[i] = float('inf')  # Geçersiz olarak işaretle
        
        # 2. Outlier filtering: komşu noktalardan çok farklı olanları kırp
        if self.outlier_filter_enabled and len(ranges) > 2:
            filtered_ranges = ranges.copy()
            for i in range(1, len(ranges) - 1):
                # Geçerli nokta kontrolü
                if ranges[i] == float('inf') or ranges[i] == float('-inf') or np.isnan(ranges[i]):
                    continue
                
                # Komşu noktaları kontrol et
                prev_valid = ranges[i-1] != float('inf') and ranges[i-1] != float('-inf') and not np.isnan(ranges[i-1])
                next_valid = ranges[i+1] != float('inf') and ranges[i+1] != float('-inf') and not np.isnan(ranges[i+1])
                
                if prev_valid and next_valid:
                    # Komşu noktalardan ortalama mesafe
                    avg_neighbor = (ranges[i-1] + ranges[i+1]) / 2.0
                    diff = abs(ranges[i] - avg_neighbor)
                    
                    # Eğer komşulardan çok farklıysa outlier olarak işaretle
                    if diff > self.outlier_threshold:
                        filtered_ranges[i] = float('inf')
                
                elif prev_valid:
                    # Sadece önceki komşu var
                    diff = abs(ranges[i] - ranges[i-1])
                    if diff > self.outlier_threshold:
                        filtered_ranges[i] = float('inf')
                
                elif next_valid:
                    # Sadece sonraki komşu var
                    diff = abs(ranges[i] - ranges[i+1])
                    if diff > self.outlier_threshold:
                        filtered_ranges[i] = float('inf')
            
            ranges = filtered_ranges
        
        # Filtered scan'i oluştur
        filtered_scan.ranges = ranges
        filtered_scan.intensities = msg.intensities  # Intensities'i olduğu gibi kopyala
        
        self.pub_scan.publish(filtered_scan)

def main():
    rclpy.init()
    node = ScanPreprocessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()





