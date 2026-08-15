from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("Complete5AxisArm.SLDASM", package_name="complete_5axis_arm_moveit_config").to_moveit_configs()
    return generate_moveit_rviz_launch(moveit_config)
