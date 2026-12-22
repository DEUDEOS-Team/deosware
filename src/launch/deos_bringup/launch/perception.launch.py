import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _setup_perception(context):
    dr = LaunchConfiguration("deos_root").perform(context).strip() or "/deos"
    det_model = LaunchConfiguration("detection_model_path").perform(context).strip()
    lane_model = LaunchConfiguration("lane_model_path").perform(context).strip()
    classes_file = LaunchConfiguration("detection_classes_file").perform(context).strip()
    split_proc = LaunchConfiguration("split_hailo_processes").perform(context).strip().lower() in (
        "1", "true", "yes", "on"
    )
    enable_fusion = LaunchConfiguration("enable_licam_fusion").perform(context).strip().lower() in (
        "1", "true", "yes", "on"
    )
    enable_voxel = LaunchConfiguration("enable_voxel_downsample").perform(context).strip().lower() in (
        "1", "true", "yes", "on"
    )
    voxel_param_override = LaunchConfiguration("voxel_filter_param_file").perform(context).strip()

    det_share = get_package_share_directory("deos_object_detector_2d")
    yolo_cfg = os.path.join(det_share, "config", "yolo_detector_params.yaml")

    actions = []
    if split_proc:
        actions.append(
            Node(
                package="deos_object_detector_2d",
                executable="yolo_detector_2d_node",
                name="yolo_detector_2d_node",
                parameters=[
                    yolo_cfg,
                    {
                        "deos_root": dr,
                        "model_path": det_model,
                        "classes_file": classes_file,
                    },
                ],
                output="screen",
                respawn=True,
                respawn_delay=2,
            )
        )
        actions.append(
            Node(
                package="deos_road_segmentation",
                executable="road_segmentation_node",
                name="road_segmentation_node",
                parameters=[{
                    "deos_root": dr,
                    "hef_path": lane_model,
                }],
                output="screen",
                respawn=True,
                respawn_delay=2,
            )
        )
    else:
        # Shared single-process MultiThreadedExecutor sharing one /dev/hailo0 VDevice (ROUND_ROBIN)
        actions.append(
            Node(
                package="deos_road_segmentation",
                executable="hailo_perception_pipeline_node",
                name="hailo_perception_pipeline_node",
                parameters=[
                    yolo_cfg,
                    {
                        "deos_root": dr,
                        "model_path": det_model,
                        "classes_file": classes_file,
                        "hef_path": lane_model,
                    },
                ],
                output="screen",
                respawn=True,
                respawn_delay=2,
            )
        )

    composable_nodes = []

    if enable_voxel:
        voxel_share = get_package_share_directory("deos_lidar_preprocessor")
        voxel_cfg = voxel_param_override or os.path.join(
            voxel_share, "config", "faster_voxel_grid_filter.param.yaml"
        )
        composable_nodes.append(
            ComposableNode(
                package="deos_lidar_preprocessor",
                plugin="deos::lidar::VoxelFilterNode",
                name="lidar_voxel_filter_node",
                parameters=[
                    voxel_cfg,
                    {"deos_root": dr},
                ],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        )

    if enable_fusion:
        licam_share = get_package_share_directory("licam_fusion")
        deos_fusion_cfg = os.path.join(licam_share, "config", "deos_fusion_params.yaml")
        composable_nodes.append(
            ComposableNode(
                package="licam_fusion",
                plugin="licam_fusion::FusionNode",
                name="licam_fusion_node",
                parameters=[
                    deos_fusion_cfg,
                    {"deos_root": dr},
                ],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        )

    if composable_nodes:
        actions.append(
            ComposableNodeContainer(
                name="deos_perception_container",
                namespace="",
                package="rclcpp_components",
                executable="component_container_mt",
                output="screen",
                respawn=True,
                respawn_delay=2,
                composable_node_descriptions=composable_nodes,
            )
        )

    return actions


def generate_launch_description():
    """
    Autoware Perception & LiDAR Preprocessing Layer:
      - Hailo-8 2D Object/Sign/Light Detector + Road Segmentation (shared VDevice ROUND_ROBIN)
      - C++20 deos_lidar_preprocessor (Autoware FasterVoxelGridDownsampleFilter, intra-process zero-copy)
      - C++20 licam_fusion 3D LiDAR-Camera Frustum/Histogram Fusion (consumes fullframe cloud)
    """
    return LaunchDescription([
        DeclareLaunchArgument("deos_root", default_value="/deos"),
        DeclareLaunchArgument("detection_model_path", default_value="/ros2_ws/models/yolov8s.hef"),
        DeclareLaunchArgument("detection_classes_file", default_value=""),
        DeclareLaunchArgument("lane_model_path", default_value="/ros2_ws/models/model.hef"),
        DeclareLaunchArgument("split_hailo_processes", default_value="false"),
        DeclareLaunchArgument("enable_licam_fusion", default_value="true"),
        DeclareLaunchArgument("enable_voxel_downsample", default_value="true"),
        DeclareLaunchArgument("voxel_filter_param_file", default_value=""),
        OpaqueFunction(function=_setup_perception),
    ])
