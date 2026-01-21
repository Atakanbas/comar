from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory('enelsis_bringup')
    
    # Simple Obstacle Stop Behavior
    # Düz bir doğrultuda en düşük hızda gider, engel görünce durur
    simple_obstacle_stop = Node(
        package='enelsis_px4_bridge',
        executable='simple_obstacle_stop',
        name='simple_obstacle_stop',
        output='screen',
        parameters=[{
            'forward_speed': 0.1,  # İleri hız (m/s) - EN DÜŞÜK
            'obstacle_distance': 0.5,  # Engel mesafesi (m)
            'scan_topic': '/scan',
            'cmd_vel_topic': '/cmd_vel',
            'forward_angle_range': 30.0,  # İleri açı aralığı (derece) - önüne bak
        }]
    )
    
    # CMD_VEL to PX4 Bridge
    # ROS2 cmd_vel komutlarını PX4 TrajectorySetpoint'e dönüştürür
    cmd_vel_to_px4 = Node(
        package='enelsis_px4_bridge',
        executable='cmd_vel_to_px4_bridge',
        name='cmd_vel_to_px4_bridge',
        output='screen',
        parameters=[{
            'cmd_vel_topic': '/cmd_vel',
            'min_forward_speed': 0.1,
            'max_forward_speed': 0.5,
            'enable_offboard': True,  # Offboard mode'u otomatik aktif et
        }]
    )
    
    return LaunchDescription([
        simple_obstacle_stop,  # Engel tespiti + CMD_VEL yayınlar
        cmd_vel_to_px4,        # CMD_VEL -> PX4 TrajectorySetpoint
    ])




