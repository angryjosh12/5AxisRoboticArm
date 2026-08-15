import os
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.descriptions import ParameterValue

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except Exception:
        return None

def write_temp_yaml(data):
    temp_file = tempfile.NamedTemporaryFile(mode='w', delete=False, suffix='.yaml')
    yaml.dump(data, temp_file)
    temp_file.close()
    return temp_file.name

def generate_launch_description():
    # Package directories
    moveit_config_dir = get_package_share_directory('complete_5axis_arm_moveit_config')
    gazebo_pkg_dir = get_package_share_directory('complete_5axis_arm')

    xacro_path = os.path.join(moveit_config_dir, 'config', 'Complete5AxisArm.SLDASM.urdf.xacro')
    srdf_path = os.path.join(moveit_config_dir, 'config', 'Complete5AxisArm.SLDASM.srdf')

    # Environment settings
    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.dirname(gazebo_pkg_dir)
    )

    # Robot descriptions and parameters
    robot_description_content = ParameterValue(Command(['xacro ', xacro_path]), value_type=str)

    with open(srdf_path, 'r') as f:
        robot_description_semantic = f.read()

    kinematics_yaml = load_yaml('complete_5axis_arm_moveit_config', 'config/kinematics.yaml')
    ompl_yaml = load_yaml('complete_5axis_arm_moveit_config', 'config/ompl_planning.yaml')
    joint_limits_yaml = load_yaml('complete_5axis_arm_moveit_config', 'config/joint_limits.yaml')

    moveit_params = {
        'robot_description': robot_description_content,
        'robot_description_semantic': robot_description_semantic,
        'robot_description_kinematics': kinematics_yaml,
        'use_sim_time': True,
    }

    controllers_temp_yaml = write_temp_yaml({
        'move_group': {
            'ros__parameters': {
                'moveit_controller_manager': 'moveit_ros_control_interface/Ros2ControlManager',
                'moveit_manage_controllers': True,
                'controller_manager_name': '/controller_manager',
            }
        }
    })

    # Robot state publisher and Gazebo
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': True}]
    )

    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros_dir, 'launch', 'gazebo.launch.py'))
    )

    # Static transforms
    manually_link_world_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_world_base',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base_link'],
        parameters=[{'use_sim_time': True}]
    )

    manually_link_base_to_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_base_camera',
        arguments=['-0.6', '0', '0.8', '0', '0.7854', '0', 'base_link', 'camera_link'],
        parameters=[{'use_sim_time': True}]
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'complete_5axis_arm'],
        output='screen'
    )

    # Controller spawners
    spawn_joint_state_broadcaster = Node(
        package="controller_manager", executable="spawner",
        arguments=["joint_state_broadcaster"])
    spawn_arm_controller = Node(
        package="controller_manager", executable="spawner",
        arguments=["arm_controller"])
    spawn_roll_controller = Node(
        package="controller_manager", executable="spawner",
        arguments=["roll_controller"])
    spawn_gripper_controller = Node(
        package="controller_manager", executable="spawner",
        arguments=["gripper_controller"])

    load_controllers_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[
                spawn_joint_state_broadcaster, 
                spawn_arm_controller, 
                spawn_roll_controller, 
                spawn_gripper_controller
            ],
        )
    )

    # MoveIt and RViz
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_params,
            ompl_yaml or {},
            joint_limits_yaml or {},
            controllers_temp_yaml,
            {
                'use_sim_time': True,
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
            ompl_yaml or {},
            {'use_sim_time': True}
        ]
    )

    # Vision and Control nodes
    vision_node = Node(
        package='vision',
        executable='vision_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'surface_height': 0.0,
            'object_z_center': 0.0,
        }]
    )

    brain_node = Node(
        package='brain',
        executable='brain_node',
        name='arm_brain_node',
        output='screen',
        parameters=[moveit_params, {'goal_tolerance': 0.01}]
    )

    # Delayed startup actions
    delayed_move_group_and_rviz = TimerAction(period=10.0, actions=[move_group_node, rviz_node])
    delayed_intelligence = TimerAction(period=16.0, actions=[vision_node, brain_node])

    return LaunchDescription([
        set_gazebo_model_path,
        gazebo,
        robot_state_publisher_node,
        manually_link_world_to_base,
        manually_link_base_to_camera,
        spawn_entity,
        load_controllers_after_spawn,
        delayed_move_group_and_rviz,
        delayed_intelligence,
    ])