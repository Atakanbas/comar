#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    
    # Package paths
    pkg_enelsis_bringup = FindPackageShare('enelsis_bringup')
    pkg_enelsis_robot_description = FindPackageShare('enelsis_robot_description')
    
    # Config file paths
    ydlidar_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'ydlidar.yaml'])
    rf2o_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'rf2o.yaml'])
    ekf_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'ekf.yaml'])
    slam_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'slam_toolbox.yaml'])
    
    # URDF file path
    urdf_path = os.path.join(
        FindPackageShare('enelsis_robot_description').find('enelsis_robot_description'),
        'urdf', 'robot.urdf'
    )
    
    # Read URDF file
    with open(urdf_path, 'r') as f:
        robot_description = f.read()
    
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': robot_description
        }]
    )
    
    # YDLIDAR G2 Driver
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_config]
    )
    
    # RF2O Laser Odometry
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry_node',
        output='screen',
        parameters=[rf2o_config]
    )
    
    # PX4 IMU Bridge
    px4_imu_bridge_node = Node(
        package='enelsis_px4_bridge',
        executable='px4_imu_bridge',
        name='px4_imu_bridge',
        output='screen'
    )
    
    # EKF Filter (robot_localization)
    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config, {
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    # SLAM Toolbox
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config, {
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        LogInfo(msg='Starting Enelsis robot bringup...'),
        robot_state_publisher_node,
        ydlidar_node,
        rf2o_node,
        px4_imu_bridge_node,
        ekf_filter_node,
        slam_toolbox_node,
    ])

