import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """
    `deos_lidar_preprocessor` (Autoware FasterVoxelGridDownsampleFilter tabanlı)
    düğümünü tek başına test etmek için bağımsız ComposableNodeContainer launch dosyası.

    Not: Tam sistemde (`deos_system.launch.py`) bu bileşen doğrudan `perception.launch.py`
    içindeki `deos_perception_container` (`component_container_mt`) içine yüklenir.
    """
    pkg_share = get_package_share_directory("deos_lidar_preprocessor")
    default_param_file = os.path.join(
        pkg_share, "config", "faster_voxel_grid_filter.param.yaml"
    )

    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("param_file", default_value=default_param_file),
        DeclareLaunchArgument("use_intra_process_comms", default_value="true"),

        ComposableNodeContainer(
            name="deos_lidar_preprocessor_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container_mt",
            output="screen",
            composable_node_descriptions=[
                ComposableNode(
                    package="deos_lidar_preprocessor",
                    plugin="deos::lidar::VoxelFilterNode",
                    name="lidar_voxel_filter_node",
                    parameters=[
                        LaunchConfiguration("param_file"),
                        {"deos_root": LaunchConfiguration("deos_root")},
                    ],
                    extra_arguments=[{"use_intra_process_comms": True}],
                ),
            ],
        ),
    ])
