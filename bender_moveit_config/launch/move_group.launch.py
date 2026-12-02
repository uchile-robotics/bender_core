# Customized for the /bender namespace, do not regenerate with the MoveIt Setup Assistant
from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import SetRemap
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("bender", package_name="bender_moveit_config").to_moveit_configs()
    # ros2_control runs in the /bender namespace, and the real NERO state is also sent there
    return LaunchDescription([
        GroupAction([
            SetRemap("joint_states", "/bender/joint_states"),
            *generate_move_group_launch(moveit_config).entities,
        ])
    ])
