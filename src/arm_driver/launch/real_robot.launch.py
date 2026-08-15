import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except Exception:
        return {}

def generate_launch_description():
    # Launch Arguments
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM1',
        description='Serial port for ESP32'
    )

    # Package directories
    moveit_config_dir = get_package_share_directory('complete_5axis_arm_moveit_config')
    vision_pkg_dir = get_package_share_directory('vision')

    xacro_path = os.path.join(moveit_config_dir, 'config', 'Complete5AxisArm.SLDASM.urdf.xacro')
    srdf_path = os.path.join(moveit_config_dir, 'config', 'Complete5AxisArm.SLDASM.srdf')
    camera_info_path = os.path.join(vision_pkg_dir, 'config', 'camera_info.yaml')

    # Load URDF and SRDF
    robot_description_content = ParameterValue(Command(['xacro ', xacro_path]), value_type=str)

    with open(srdf_path, 'r') as f:
        robot_description_semantic = f.read()

    kinematics_yaml = load_yaml('complete_5axis_arm_moveit_config', 'config/kinematics.yaml')
    ompl_yaml = load_yaml('complete_5axis_arm_moveit_config', 'config/ompl_planning.yaml')
    joint_limits_yaml = load_yaml('complete_5axis_arm_moveit_config', 'config/joint_limits.yaml')

    moveit_controllers = {
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['arm_controller'],
            'arm_controller': {
                'type': 'FollowJointTrajectory',
                'action_ns': 'follow_joint_trajectory',
                'default': True,
                'joints': [
                    'turntableJoint', 'lowerArmJoint', 'upperArmJoint', 
                    'pitchJoint', 'rollJoint', 'gear1Joint'
                ]
            }
        }
    }

    moveit_params = {
        'robot_description': robot_description_content,
        'robot_description_semantic': robot_description_semantic,
        'robot_description_kinematics': kinematics_yaml,
        'use_sim_time': False,
    }

    # State publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': False}]
    )

    # Static transforms
    manually_link_world_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_world_base',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': False}]
    )

    manually_link_base_to_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_base_camera',
        arguments=['--x', '0', '--y', '0', '--z', '0.7239', 
                   '--yaw', '0', '--pitch', '1.5708', '--roll', '0', 
                   '--frame-id', 'base_link', '--child-frame-id', 'overhead_camera_link'],
        parameters=[{'use_sim_time': False}]
    )

    # Hardware drivers
    arm_driver_dir = get_package_share_directory('arm_driver')
    arm_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(arm_driver_dir, 'launch', 'arm_driver.launch.py')),
        launch_arguments={'port': LaunchConfiguration('port'), 'baudrate': '115200'}.items()
    )

    v4l2_camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        output='screen',
        parameters=[{
            'video_device': '/dev/video0',
            'camera_frame_id': 'overhead_camera_link',
            'camera_info_url': f'file://{camera_info_path}',
            'use_sim_time': False
        }]
    )

    # MoveIt and RViz
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_params,
            ompl_yaml,
            joint_limits_yaml,
            moveit_controllers,
            {
                'use_sim_time': False,
                'default_planning_pipeline': 'ompl',
                'planning_pipelines': ['ompl'],
                'ompl': {
                    'planning_plugin': 'ompl_interface/OMPLPlanner',
                    'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints',
                    'start_state_max_bounds_error': 0.1,
                },
                'trajectory_execution.allowed_execution_duration_scaling': 1.2,
                'trajectory_execution.allowed_goal_duration_margin': 0.5,
                'trajectory_execution.allowed_start_tolerance': 0.01,
            },
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[
            moveit_params,
            ompl_yaml,
            {'use_sim_time': False}
        ]
    )

    # Vision and Control nodes
    vision_node = Node(
        package='vision',
        executable='vision_node',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'surface_height': 0.0,
            'object_z_center': 0.0,
        }]
    )

    brain_node = Node(
        package='brain',
        executable='brain_node',
        name='arm_brain_node',
        output='screen',
        parameters=[moveit_params, {'goal_tolerance': 0.01, 'use_sim_time': False}]
    )

    # Delayed startup timers
    delayed_move_group_and_rviz = TimerAction(period=3.0, actions=[move_group_node, rviz_node])
    delayed_intelligence = TimerAction(period=7.0, actions=[vision_node, brain_node])

    return LaunchDescription([
        port_arg,
        robot_state_publisher_node,
        manually_link_world_to_base,
        manually_link_base_to_camera,
        arm_driver_launch,
        v4l2_camera_node, 
        delayed_move_group_and_rviz,
        delayed_intelligence,
    ])