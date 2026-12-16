import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    """
    Quest controller -> MoveIt Servo POSE teleop (relative clutch).

    Assumes moveit.launch.py (move_group + Servo + RViz) and the sim bridge
    (sim_bridge.launch.py) are already running, and that the
    quest_pose_publisher node is streaming on the other DDS peer.

    One node is started per node name in config/<model>/quest_servo_teleop.yaml.
    A single-arm model has only "quest_servo_teleop", driven by the right
    controller. The bi-manual cell has one node per arm, each driven by the
    controller of that side. Parameters under "/**" go to every node.
    """
    manipulator_model = os.environ.get("MANIPULATOR_MODEL", "dobot_cr3a")
    params_file = os.path.join(
        get_package_share_directory("movensys_manipulator_moveit_config"),
        "config",
        manipulator_model,
        "quest_servo_teleop.yaml",
    )

    if not os.path.exists(params_file):
        raise RuntimeError(
            f"Quest teleoperation is not set up for {manipulator_model}: no {params_file}")
    with open(params_file, "r") as f:
        node_names = [name for name in yaml.safe_load(f) if name != "/**"]

    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation time (true for Gazebo/Isaac Sim)",
        ),
    ] + [
        Node(
            package="movensys_manipulator_moveit_config",
            executable="quest_servo_teleop",
            name=name,
            output="screen",
            parameters=[params_file, {"use_sim_time": use_sim_time}],
        )
        for name in node_names
    ])
