import os

import launch
import launch.actions
import launch.events
import launch_ros.actions
import launch_ros.event_handlers
import launch_ros.events.lifecycle
import lifecycle_msgs.msg
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    ld = LaunchDescription()

    cloud_topic = LaunchConfiguration("cloud_topic", default="/deos/sensors/lidar/cloud_unstructured_fullframe")
    odom_topic = LaunchConfiguration("odom_topic", default="/deos/localization/odom/ekf")
    imu_topic = LaunchConfiguration("imu_topic", default="/deos/sensors/imu/data")
    icp_odom_topic = LaunchConfiguration("icp_odom_topic", default="/deos/localization/odom/icp")
    localization_param_dir = LaunchConfiguration(
        "localization_param_dir",
        default=os.path.join(
            get_package_share_directory("pcl_localization_ros2"),
            "param",
            "localization.yaml",
        ),
    )

    pcl_localization = launch_ros.actions.LifecycleNode(
        name="pcl_localization",
        namespace="",
        package="pcl_localization_ros2",
        executable="pcl_localization_node",
        remappings=[
            ("/cloud", cloud_topic),
            ("cloud", cloud_topic),
            ("/odom", odom_topic),
            ("odom", odom_topic),
            ("/imu", imu_topic),
            ("imu", imu_topic),
            ("/odometry/icp", icp_odom_topic),
            ("odometry/icp", icp_odom_topic),
        ],
        parameters=[localization_param_dir],
        output="screen",
    )

    to_inactive = launch.actions.EmitEvent(
        event=launch_ros.events.lifecycle.ChangeState(
            lifecycle_node_matcher=launch.events.matches_action(pcl_localization),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
        )
    )

    from_inactive_to_active = launch.actions.RegisterEventHandler(
        launch_ros.event_handlers.OnStateTransition(
            target_lifecycle_node=pcl_localization,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                launch.actions.EmitEvent(
                    event=launch_ros.events.lifecycle.ChangeState(
                        lifecycle_node_matcher=launch.events.matches_action(pcl_localization),
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                    )
                ),
            ],
        )
    )

    ld.add_action(from_inactive_to_active)
    ld.add_action(pcl_localization)
    ld.add_action(to_inactive)
    return ld
