from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    NotEqualsSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch localization, RViz2, and optional rosbag2 playback."""
    bag = LaunchConfiguration("bag")
    has_bag = IfCondition(NotEqualsSubstitution(bag, ""))
    config = LaunchConfiguration("config")
    rviz_config = LaunchConfiguration("rviz_config")
    use_sim_time = LaunchConfiguration("use_sim_time")

    package_share = FindPackageShare("lightning")
    default_config = PathJoinSubstitution(
        [package_share, "config", "indoor_mid360s_offline.yaml"]
    )
    default_rviz_config = PathJoinSubstitution(
        [package_share, "config", "lightning.rviz"]
    )

    localization_node = Node(
        package="lightning",
        executable="run_loc_online",
        name="lightning_localization",
        output="screen",
        arguments=["--config", config],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    bag_play = ExecuteProcess(
        cmd=[
            "ros2", "bag", "play", bag, "--clock", "--start-paused",
            "--remap", "/tf:=/lightning/bag_tf",
            "/tf_static:=/lightning/bag_tf_static",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag",
                default_value="",
                description=(
                    "Path to a rosbag2 directory. Playback starts paused. "
                    "Leave empty to disable automatic playback and TF filtering."
                ),
            ),
            DeclareLaunchArgument(
                "config",
                default_value=default_config,
                description="Path to the Lightning-LM YAML configuration file",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=default_rviz_config,
                description="Path to the RViz2 display configuration file",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the simulated clock published by rosbag2",
            ),
            localization_node,
            rviz_node,
            Node(
                package="lightning",
                executable="filter_bag_tf.py",
                output="screen",
                parameters=[{"config_path": config}],
                condition=has_bag,
            ),
            # Give the subscribers time to initialize before replay starts.
            TimerAction(period=1.0, actions=[bag_play], condition=has_bag),
        ]
    )
