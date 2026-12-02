# Customized for the /bender namespace, do not regenerate with the MoveIt Setup Assistant
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

CONTROLLER_NAMESPACE = "bender"
# With the real arm these are spawned by nero.launch.py
NERO_CONTROLLERS = ["right_arm_controller", "right_gripper_controller"]


def launch_setup(context):
    moveit_config = MoveItConfigsBuilder("bender", package_name="bender_moveit_config").to_moveit_configs()
    moveit_names = moveit_config.trajectory_execution.get(
        "moveit_simple_controller_manager", {}).get("controller_names", [])
    # names in moveit_controllers.yaml have the namespace as a prefix
    controller_names = [name.split("/")[-1] for name in moveit_names] + ["joint_state_broadcaster"]
    if LaunchConfiguration("nero").perform(context) == "real":
        controller_names = [name for name in controller_names if name not in NERO_CONTROLLERS]

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", f"/{CONTROLLER_NAMESPACE}/controller_manager"],
            output="screen",
        )
        for name in controller_names
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("nero", default_value="mock", choices=["mock", "real"]),
        OpaqueFunction(function=launch_setup),
    ])
