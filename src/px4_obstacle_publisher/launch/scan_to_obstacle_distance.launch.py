from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_dir = get_package_share_directory('px4_obstacle_publisher')
    config_file = os.path.join(pkg_dir, 'config', 'px4_obstacle_publisher.yaml')
    
    return LaunchDescription([
        Node(
            package="px4_obstacle_publisher",
            executable="scan_to_obstacle_distance",
            name="scan_to_obstacle_distance",
            output="screen",
            parameters=[config_file],
        ),
        # İstersen aç:
        # Node(
        #     package="px4_obstacle_publisher",
        #     executable="obstacle_distance_inspector",
        #     name="obstacle_distance_inspector",
        #     output="screen",
        #     parameters=[{"topic": "/fmu/in/obstacle_distance"}],
        # ),
    ])



