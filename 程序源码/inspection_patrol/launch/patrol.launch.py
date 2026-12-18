from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulator = Node(
        package="inspection_patrol",
        executable="world",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[
            {
                "case": LaunchConfiguration("case"),
                "map_id": LaunchConfiguration("map_id"),
                "output": LaunchConfiguration("output"),
                "drop_scan_at_step": ParameterValue(
                    LaunchConfiguration("drop_scan_at_step"), value_type=int
                ),
                "feedback_deadline": ParameterValue(
                    LaunchConfiguration("feedback_deadline"), value_type=float
                ),
                "wall_period": ParameterValue(
                    LaunchConfiguration("wall_period"), value_type=float
                ),
            }
        ],
    )
    navigation = Node(
        package="inspection_patrol",
        executable="navigator",
        parameters=[{"map_id": LaunchConfiguration("map_id"),
                     "max_replans": ParameterValue(LaunchConfiguration("max_replans"), value_type=int),
                     "replan_on_block": ParameterValue(LaunchConfiguration("replan_on_block"), value_type=bool)}],
        namespace=LaunchConfiguration("namespace"),
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="/inspection/sim",
                description="ROS 话题和节点的命名空间；并行会话须互不相同。",
            ),
            DeclareLaunchArgument("map_id", default_value="warehouse", choices=["warehouse", "transfer", "gate", "junction"]),
            DeclareLaunchArgument("max_replans", default_value="1", choices=["1","2"]),
            DeclareLaunchArgument("replan_on_block", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("case", default_value="crossing"),
            DeclareLaunchArgument("output", default_value="/tmp/inspection-run"),
            DeclareLaunchArgument("wall_period", default_value="0.1"),
            DeclareLaunchArgument("feedback_deadline", default_value="20.0"),
            DeclareLaunchArgument("drop_scan_at_step", default_value="-1"),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=simulator,
                    on_exit=[EmitEvent(event=Shutdown(reason="仿真结束"))],
                )
            ),
            navigation,
            simulator,
        ]
    )
