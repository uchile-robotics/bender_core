# Customized for the /bender namespace, do not regenerate with the MoveIt Setup Assistant
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_rsp_launch


def launch_setup(context):
    # With the real arm, the mock must not publish (nor control) the NERO joints
    use_nero_mock = LaunchConfiguration("nero").perform(context) == "mock"
    moveit_config = (
        MoveItConfigsBuilder("bender", package_name="bender_moveit_config")
        .robot_description(mappings={"hardware": "mock", "use_nero": str(use_nero_mock).lower()})
        .to_moveit_configs()
    )
    return [
        GroupAction([
            SetRemap("joint_states", "/bender/joint_states"),
            *generate_rsp_launch(moveit_config).entities,
        ])
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("nero", default_value="mock", choices=["mock", "real"]),
        OpaqueFunction(function=launch_setup),
    ])
