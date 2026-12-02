# Real NERO as Bender's right arm: driver + trajectory controllers on a mock, whose state is sent
# to the driver as the command (same scheme as agx_arm_moveit).
# On startup the arm goes to initial_positions.yaml, without planning or collision checking.
# It doesn't start MoveIt. Don't run it next to nero_moveit: both would command the arm.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NAMESPACE = "bender"
CONTROLLER_MANAGER = "nero_controller_manager"


def generate_launch_description():
    config_dir = PathJoinSubstitution([FindPackageShare("bender_moveit_config"), "config"])

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("agx_arm_ctrl"), "launch", "start_single_agx_arm.launch.py"])),
        launch_arguments={
            "arm_type": "nero",
            "can_port": LaunchConfiguration("can_port"),
            "effector_type": LaunchConfiguration("effector_type"),
            "speed_percent": LaunchConfiguration("speed_percent"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_driver")),
    )

    # Only to give nero_controller_manager its description, which it can just read from a topic.
    # The TFs of the arm come from Bender's robot_state_publisher.
    description_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="nero_description_publisher",
        namespace=NAMESPACE,
        parameters=[{"robot_description": ParameterValue(
            Command(["xacro ", PathJoinSubstitution([config_dir, "nero.urdf.xacro"])]),
            value_type=str)}],
        remappings=[
            ("robot_description", "nero_description"),
            ("joint_states", "nero_description/unused_joint_states"),
            ("/tf", "nero_description/unused_tf"),
            ("/tf_static", "nero_description/unused_tf_static"),
        ],
    )

    # Controllers get the namespace of their controller_manager but not its name, so MoveIt finds
    # them as /bender/right_*_controller, just like with the mock
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=NAMESPACE,
        arguments=["--ros-args", "-r", f"controller_manager:__node:={CONTROLLER_MANAGER}"],
        parameters=[PathJoinSubstitution([config_dir, "nero_controllers.yaml"])],
        remappings=[
            ("robot_description", "nero_description"),
            # the state of the mock is the command of agx_arm_ctrl
            (f"/{NAMESPACE}/nero_command_broadcaster/joint_states", "/control/joint_states"),
        ],
        output="screen",
    )

    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "nero_command_broadcaster", "right_arm_controller", "right_gripper_controller",
            "--controller-manager", f"/{NAMESPACE}/{CONTROLLER_MANAGER}",
        ],
        output="screen",
    )

    # move_group and robot_state_publisher read the real arm next to the rest of Bender
    feedback_relay = Node(
        package="topic_tools",
        executable="relay",
        name="nero_feedback_relay",
        parameters=[{"input_topic": "/feedback/joint_states",
                     "output_topic": f"/{NAMESPACE}/joint_states"}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("can_port", default_value="can_nero"),
        DeclareLaunchArgument("effector_type", default_value="agx_gripper"),
        DeclareLaunchArgument(
            "speed_percent", default_value="0", description="1-100, 0 = SDK default"),
        DeclareLaunchArgument(
            "use_driver", default_value="true",
            description="false if agx_arm_ctrl is already running (e.g. in nero_core)"),
        driver,
        description_publisher,
        controller_manager,
        spawner,
        feedback_relay,
    ])
