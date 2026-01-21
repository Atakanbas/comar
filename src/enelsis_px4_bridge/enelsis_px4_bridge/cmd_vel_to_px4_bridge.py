#!/usr/bin/env python3
"""
CMD_VEL to PX4 Bridge
ROS2 cmd_vel komutlarını PX4 TrajectorySetpoint'e dönüştürür
PX4 Offboard mode için hazırlanmıştır
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
import math
import time

class CmdVelToPx4Bridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_px4_bridge')
        
        # Parameters
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('min_forward_speed', 0.1)  # Minimum ileri hız (m/s)
        self.declare_parameter('max_forward_speed', 0.5)  # Maximum ileri hız (m/s)
        self.declare_parameter('enable_offboard', True)   # Offboard mode'u otomatik aktif et
        
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self.min_forward_speed = self.get_parameter('min_forward_speed').get_parameter_value().double_value
        self.max_forward_speed = self.get_parameter('max_forward_speed').get_parameter_value().double_value
        self.enable_offboard = self.get_parameter('enable_offboard').get_parameter_value().bool_value
        
        # Subscribers
        self.sub_cmd_vel = self.create_subscription(
            Twist,
            cmd_vel_topic,
            self.cb_cmd_vel,
            10
        )
        
        # Publishers (PX4 topics)
        self.pub_offboard_mode = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            10
        )
        
        self.pub_trajectory_setpoint = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            10
        )
        
        self.pub_vehicle_command = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            10
        )
        
        # State
        self.current_cmd_vel = Twist()
        self.last_cmd_vel_time = time.time()
        self.cmd_vel_timeout = 0.5  # 500ms timeout
        
        # Offboard mode activation
        self.offboard_setpoint_counter = 0
        self.offboard_activated = False
        
        # Timer for offboard mode activation and setpoint publishing
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz
        
        self.get_logger().info('CMD_VEL to PX4 Bridge başlatıldı')
        self.get_logger().info(f'  CMD_VEL topic: {cmd_vel_topic}')
        self.get_logger().info(f'  Min forward speed: {self.min_forward_speed} m/s')
        self.get_logger().info(f'  Max forward speed: {self.max_forward_speed} m/s')
        self.get_logger().info(f'  Auto offboard: {self.enable_offboard}')
    
    def cb_cmd_vel(self, msg: Twist):
        """CMD_VEL callback - komutları kaydet"""
        self.current_cmd_vel = msg
        self.last_cmd_vel_time = time.time()
    
    def timer_callback(self):
        """Timer callback - Offboard mode ve setpoint yayınla"""
        current_time = time.time()
        
        # Offboard mode aktivasyonu (ilk 10 saniye)
        if self.enable_offboard and not self.offboard_activated:
            if self.offboard_setpoint_counter < 200:  # 10 saniye (200 * 0.05)
                self.publish_offboard_control_mode()
                self.publish_trajectory_setpoint_zero()  # Sıfır setpoint
                self.offboard_setpoint_counter += 1
                
                # 10. setpoint'te offboard mode'u aktif et
                if self.offboard_setpoint_counter == 10:
                    self.arm_and_set_offboard_mode()
            else:
                self.offboard_activated = True
                self.get_logger().info('Offboard mode aktif edildi')
        
        # CMD_VEL timeout kontrolü
        if current_time - self.last_cmd_vel_time > self.cmd_vel_timeout:
            # Timeout - dur
            self.publish_trajectory_setpoint_zero()
        else:
            # CMD_VEL var - setpoint yayınla
            self.publish_offboard_control_mode()
            self.publish_trajectory_setpoint()
    
    def publish_offboard_control_mode(self):
        """Offboard control mode yayınla"""
        msg = OffboardControlMode()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)  # microseconds
        msg.position = False
        msg.velocity = True   # Velocity control aktif
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.pub_offboard_mode.publish(msg)
    
    def publish_trajectory_setpoint(self):
        """Trajectory setpoint yayınla (CMD_VEL'den)"""
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)  # microseconds
        
        # Position (NaN = kontrol etme)
        msg.position = [float('nan'), float('nan'), float('nan')]
        
        # Velocity (NED frame - PX4 için)
        # ROS2 ENU -> PX4 NED dönüşümü
        # ENU: x=forward, y=left, z=up
        # NED: x=north, y=east, z=down
        # Dönüşüm: NED_x = ENU_y, NED_y = ENU_x, NED_z = -ENU_z
        vx = self.current_cmd_vel.linear.x  # ENU forward
        vy = self.current_cmd_vel.linear.y   # ENU left
        vz = self.current_cmd_vel.linear.z   # ENU up
        
        # NED frame'e dönüştür
        msg.velocity = [vy, vx, -vz]  # NED: [north, east, down]
        
        # Yaw (NED frame - radyan)
        # ENU yaw -> NED yaw: NED_yaw = -ENU_yaw + π/2
        yaw_enu = math.atan2(vy, vx) if (vx != 0 or vy != 0) else 0.0
        yaw_ned = -yaw_enu + math.pi / 2.0
        msg.yaw = yaw_ned
        
        # Yaw speed (NED frame - rad/s)
        msg.yawspeed = -self.current_cmd_vel.angular.z  # NED z-axis ters
        
        # Acceleration (NaN = kontrol etme)
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        
        self.pub_trajectory_setpoint.publish(msg)
    
    def publish_trajectory_setpoint_zero(self):
        """Sıfır setpoint yayınla (dur)"""
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [0.0, 0.0, 0.0]  # NED: dur
        msg.yaw = float('nan')
        msg.yawspeed = 0.0
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        self.pub_trajectory_setpoint.publish(msg)
    
    def arm_and_set_offboard_mode(self):
        """PX4'ü arm et ve offboard mode'a geç"""
        # 1. Arm komutu
        arm_cmd = VehicleCommand()
        arm_cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        arm_cmd.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        arm_cmd.param1 = 1.0  # 1 = arm, 0 = disarm
        arm_cmd.param2 = 0.0
        arm_cmd.target_system = 1
        arm_cmd.target_component = 1
        arm_cmd.source_system = 1
        arm_cmd.source_component = 1
        arm_cmd.from_external = True
        self.pub_vehicle_command.publish(arm_cmd)
        self.get_logger().info('PX4 arm komutu gönderildi')
        
        # 2. Offboard mode komutu
        offboard_cmd = VehicleCommand()
        offboard_cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        offboard_cmd.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        offboard_cmd.param1 = 1.0  # Base mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        offboard_cmd.param2 = 6.0  # Custom mode: PX4_CUSTOM_MAIN_MODE_OFFBOARD
        offboard_cmd.target_system = 1
        offboard_cmd.target_component = 1
        offboard_cmd.source_system = 1
        offboard_cmd.source_component = 1
        offboard_cmd.from_external = True
        self.pub_vehicle_command.publish(offboard_cmd)
        self.get_logger().info('PX4 offboard mode komutu gönderildi')

def main():
    rclpy.init()
    node = CmdVelToPx4Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()




