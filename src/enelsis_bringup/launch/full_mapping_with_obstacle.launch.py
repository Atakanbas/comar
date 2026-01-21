from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory("enelsis_bringup")
    bridge_dir  = get_package_share_directory("px4_obstacle_publisher")

    # BU DOSYA ADI SİZDE FARKLIYSA DÜZELT:
    mapping_launch = os.path.join(bringup_dir, "launch", "full_mapping.launch.py")
    bridge_launch  = os.path.join(bridge_dir, "launch", "scan_to_obstacle_distance.launch.py")

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(mapping_launch)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bridge_launch)),
    ])



