from launch import LaunchDescription
from launch import conditions
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    """
    Sadece IMU alımı ve Obstacle Distance gönderimi için basit launch dosyası.
    Haritalama, SLAM, RF2O YOK - sadece PX4 ile haberleşme.
    """
    
    bringup_dir = get_package_share_directory('enelsis_bringup')
    desc_dir = get_package_share_directory('enelsis_robot_description')
    bridge_dir = get_package_share_directory('px4_obstacle_publisher')
    
    ydlidar_yaml = os.path.join(bringup_dir, 'config', 'ydlidar_g2.yaml')
    urdf_path = os.path.join(desc_dir, 'urdf', 'enelsis.urdf')
    
    # ============================================
    # STATIC TF (robot_state_publisher)
    # ============================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        arguments=[urdf_path],
    )
    
    # ============================================
    # YDLIDAR G2 Driver (sadece /scan için)
    # ============================================
    ydlidar = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_yaml],
    )
    
    # ============================================
    # PX4 IMU Bridge
    # ============================================
    # PX4'ten IMU verisi alır: /fmu/out/sensor_combined → /imu/data
    # Input: /fmu/out/vehicle_attitude, /fmu/out/sensor_combined
    # Output: /imu/data (sensor_msgs/Imu, frame_id: imu_link)
    px4_imu_bridge = Node(
        package='enelsis_px4_bridge',
        executable='px4_to_imu_bridge',  # Doğru executable adı
        name='px4_to_imu_bridge',
        output='screen',
        parameters=[{
            'att_topic': '/fmu/out/vehicle_attitude',
            'sc_topic':  '/fmu/out/sensor_combined',
            'imu_frame': 'imu_link',
            'imu_topic': '/imu/data',
        }],
    )
    
    # ============================================
    # Obstacle Distance Bridge
    # ============================================
    # /scan → /fmu/in/obstacle_distance
    obstacle_bridge = Node(
        package='px4_obstacle_publisher',
        executable='scan_to_obstacle_distance',
        name='scan_to_obstacle_distance',
        output='screen',
        parameters=[{
            'scan_topic': '/scan',
            'out_topic': '/fmu/in/obstacle_distance',
            'fov_deg': 180.0,
            'bin_deg': 5.0,
            'invert_angle': True,
            'yaw_offset_deg': 0.0,
        }],
    )
    
    # ============================================
    # RViz2 (opsiyonel - launch arg ile kontrol edilir)
    # ============================================
    rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='RViz2 başlatılsın mı? (QGC açıkken false olmalı)'
    )
    
    rviz_config = os.path.join(bringup_dir, 'config', 'enelsis_mapping.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=conditions.IfCondition(LaunchConfiguration('use_rviz')),
    )
    
    return LaunchDescription([
        rviz_arg,               # Launch argument
        robot_state_publisher,  # Static TF
        ydlidar,                # /scan yayınlar
        px4_imu_bridge,         # PX4 IMU → /imu/data
        obstacle_bridge,        # /scan → /fmu/in/obstacle_distance
        rviz,                   # RViz (opsiyonel - use_rviz=true ile)
    ])
