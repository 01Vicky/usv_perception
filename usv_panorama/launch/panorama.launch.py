from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def _default_params_file(share_dir):
    """Pick a sensible default without breaking older installations."""
    for name in (
        "panorama_boat_1280_full.yaml",
        "panorama_indoor_swapped_1280_full.yaml",
        "panorama.yaml",
    ):
        path = os.path.join(share_dir, "config", name)
        if os.path.exists(path):
            return path
    return os.path.join(share_dir, "config", "panorama.yaml")


def generate_launch_description():
    share = get_package_share_directory("usv_panorama")
    default_params = _default_params_file(share)

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description=(
            "panorama_node parameter YAML; e.g. "
            "config/panorama_boat_1280_full.yaml or a full path"
        ),
    )

    panorama_node = Node(
        package="usv_panorama",
        executable="panorama_node",
        name="panorama_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )

    return LaunchDescription([params_file_arg, panorama_node])
