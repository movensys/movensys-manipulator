import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_setup(context, *args, **kwargs):
    manipulator_model = os.environ.get("MANIPULATOR_MODEL", "dobot_cr3a")
    loopback = LaunchConfiguration("loopback").perform(context).lower() in ("true", "1")
    # Loopback means there is no simulator, so nothing publishes /clock either.
    use_sim_time = False if loopback else LaunchConfiguration("use_sim_time")

    bridge_params = os.path.join(
        get_package_share_directory("movensys_manipulator_moveit_config"),
        "config", manipulator_model, "sim_bridge.yaml")

    # One bridge per top-level key of the file. A single-arm model has only "sim_bridge";
    # a model with one MoveIt controller per arm has one key per arm.
    with open(bridge_params, "r") as f:
        bridges = yaml.safe_load(f)

    nodes = [
        Node(
            package="movensys_manipulator_moveit_config",
            executable="sim_bridge",
            name=name,
            output="screen",
            parameters=[bridge_params, {"use_sim_time": use_sim_time}],
        )
        for name in bridges
    ]

    if loopback:
        # Feed the commanded positions back as /joint_states. joint_state_publisher reads the
        # joints from /robot_description (moveit.launch.py publishes it) and starts them at 0.
        command_topics = sorted({
            bridge["ros__parameters"].get("isaacsim_command_topic", "/joint_command")
            for bridge in bridges.values()
        })
        nodes.append(Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_loopback",
            output="screen",
            parameters=[{"source_list": command_topics, "rate": 50, "use_sim_time": False}],
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation time",
        ),
        DeclareLaunchArgument(
            "loopback",
            default_value="false",
            description="Run without a simulator: publish the commanded joint positions as "
                        "/joint_states. Implies use_sim_time:=false",
        ),
        OpaqueFunction(function=launch_setup),
    ])
