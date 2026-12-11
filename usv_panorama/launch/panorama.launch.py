from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("usv_panorama")
    return LaunchDescription([
        Node(
            package="usv_panorama",
            executable="panorama_node",
            name="panorama_node",
            output="screen",
            parameters=[os.path.join(share, "config", "panorama.yaml")],
        )
    ])
