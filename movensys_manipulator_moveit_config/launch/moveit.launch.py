import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def load_yaml(package_name, file_path):
    absolute_file_path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(absolute_file_path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():

    declared_arguments = []

    # RViz config argument
    declared_arguments.append(
        DeclareLaunchArgument(
            "rviz_config",
            default_value="movensys_manipulator_moveit.rviz",
            description="RViz configuration file",
        )
    )

    # ⚠ Add use_sim_time argument
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation time",
        )
    )

    # Publish /robot_description here. Set false when a backend launch (Gazebo
    # sim or wmx_r2_control) already publishes it, so there is a single
    # publisher and the CR3A controller_manager reads the right description.
    declared_arguments.append(
        DeclareLaunchArgument(
            "rsp",
            default_value="true",
            description="Start robot_state_publisher here (set false to defer to a "
                        "backend launch that publishes /robot_description)",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )


def launch_setup(context, *args, **kwargs):

    # Load the argument
    use_sim_time = LaunchConfiguration("use_sim_time")

    manipulator_model = os.environ.get("MANIPULATOR_MODEL", "dobot_cr3a")

    # Build MoveIt config
    # *.srdf -> *.urdf ??
    # ompl, chomp, pilz_industrial_motion_planner.
    moveit_config = (
        MoveItConfigsBuilder("movensys_manipulator")
        .robot_description_semantic(
            file_path=f"config/{manipulator_model}/movensys_manipulator.srdf")
        .robot_description(file_path=f"config/{manipulator_model}/movensys_manipulator.urdf.xacro")
        .robot_description_kinematics(file_path=f"config/{manipulator_model}/kinematics.yaml")
        .joint_limits(file_path=f"config/{manipulator_model}/joint_limits.yaml")
        .trajectory_execution(file_path=f"config/{manipulator_model}/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .pilz_cartesian_limits(file_path=f"config/{manipulator_model}/pilz_cartesian_limits.yaml")
        .planning_pipelines(
            pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"]
        )
        .to_moveit_configs()
    )

    # move_group node
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": use_sim_time}],
    )

    # RViz config
    rviz_base = LaunchConfiguration("rviz_config")
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("movensys_manipulator_moveit_config"), "rviz", rviz_base]
    )

    # RViz node
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": use_sim_time},
        ],
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        condition=IfCondition(LaunchConfiguration("rsp")),
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": use_sim_time},
        ],
    )

    actions = [
        rviz_node,
        robot_state_publisher,
        run_move_group_node,
    ]

    # moveit2_api drives a single arm group, and so does a MoveIt Servo node. A model takes
    # part by shipping their config file; a model without one runs without that node.
    config_dir = os.path.join(
        get_package_share_directory("movensys_manipulator_moveit_config"),
        "config", manipulator_model)

    if os.path.exists(os.path.join(config_dir, "moveit2_client.yaml")):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("movensys_manipulator_moveit_config"),
                    "launch",
                    "moveit2_api.launch.py",
                ])
            ),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
        ))
    else:
        actions.append(LogInfo(
            msg=f"moveit2_api not started: {manipulator_model} has no moveit2_client.yaml"))

    if os.path.exists(os.path.join(config_dir, "servo.yaml")):
        servo_yaml = load_yaml(
            "movensys_manipulator_moveit_config",
            f"config/{manipulator_model}/servo.yaml",
        )
        # A file that holds the Servo parameters themselves configures the one node
        # "servo_node". A model with a Servo node per arm has one top-level key per node
        # instead: the key is the node name and its value that node's parameters.
        if "move_group_name" in servo_yaml:
            servo_nodes = {"servo_node": servo_yaml}
        else:
            servo_nodes = servo_yaml
        for servo_name, servo_params in servo_nodes.items():
            # Each node gets a container of its own. MoveIt logs under the name of the
            # container, not of the node, so this is what tells the arms apart in the log.
            container_name = (
                "servo_container" if len(servo_nodes) == 1 else f"{servo_name}_container")
            actions.append(ComposableNodeContainer(
                name=container_name,
                namespace="",
                package="rclcpp_components",
                executable="component_container_mt",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
                composable_node_descriptions=[
                    ComposableNode(
                        package="moveit_servo",
                        plugin="moveit_servo::ServoNode",
                        name=servo_name,
                        parameters=[
                            {"moveit_servo": servo_params},
                            moveit_config.robot_description,
                            moveit_config.robot_description_semantic,
                            moveit_config.robot_description_kinematics,
                            moveit_config.joint_limits,
                            {"use_sim_time": use_sim_time},
                        ],
                    ),
                ],
            ))
    else:
        actions.append(LogInfo(
            msg=f"MoveIt Servo not started: {manipulator_model} has no servo.yaml"))

    return actions
