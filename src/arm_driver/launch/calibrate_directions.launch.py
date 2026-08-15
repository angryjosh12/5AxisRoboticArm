import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.descriptions import ParameterValue

def generate_launch_description():

    # Launch Arguments
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM1',
        description='Serial port for ESP32 hardware'
    )

    # Package directories
    moveit_config_dir = get_package_share_directory('complete_5axis_arm_moveit_config')
    arm_driver_dir = get_package_share_directory('arm_driver')

    # Load URDF via xacro
    xacro_path = os.path.join(moveit_config_dir, 'config', 'Complete5AxisArm.SLDASM.urdf.xacro')
    robot_description_content = ParameterValue(Command(['xacro ', xacro_path]), value_type=str)

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': False}]
    )

    # Manual joint control GUI
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    # Static transform between world and base link
    static_tf_pub = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base_link']
    )

    # ESP32 driver launch
    arm_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(arm_driver_dir, 'launch', 'arm_driver.launch.py')),
        launch_arguments={'port': LaunchConfiguration('port')}.items()
    )

    # RViz visualization
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        port_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        static_tf_pub,
        arm_driver_launch,
        rviz_node
    ])