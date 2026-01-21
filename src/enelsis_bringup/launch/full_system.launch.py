from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory('enelsis_bringup')

    # Haritalama sistemi
    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(bringup_dir, 'launch', 'full_mapping.launch.py')
        ])
    )

    # Navigation2 stack
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(bringup_dir, 'launch', 'navigation.launch.py')
        ])
    )

    # ============================================
    # CMD_VEL to PX4 Bridge (Nav2 → PX4 Entegrasyonu)
    # ============================================
    # Input: /cmd_vel (geometry_msgs/Twist from Nav2)
    # Output: PX4 Offboard mode commands
    # NOT: enable_offboard=False - Manuel arm/offboard için
    #      PX4'te rover_lidar_guard emergency stop modunda olmalı
    cmd_vel_bridge = Node(
        package='enelsis_px4_bridge',
        executable='cmd_vel_to_px4_bridge',
        name='cmd_vel_to_px4_bridge',
        output='screen',
        parameters=[{
            'cmd_vel_topic': '/cmd_vel',
            'enable_offboard': False,  # Manuel arm/offboard için (güvenlik)
        }]
    )

    return LaunchDescription([
        mapping_launch,      # Haritalama (SLAM + EKF + RF2O + IMU)
        navigation_launch,   # Navigation2 (Obstacle Avoidance + Planning)
        cmd_vel_bridge,      # Nav2 komutlarını PX4'e gönder
    ])




