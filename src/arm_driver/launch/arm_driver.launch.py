from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    # Launch Arguments
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyACM1',
        description='Serial port for ESP32 bridge'
    )

    baudrate_arg = DeclareLaunchArgument(
        'baudrate',
        default_value='115200',
        description='Baudrate for ESP32 serial communication'
    )

    trajectory_topic_arg = DeclareLaunchArgument(
        'trajectory_topic',
        default_value='/joint_trajectory',
        description='Target joint trajectory topic coming from MoveIt'
    )

    # Node 1: Serial connection to ESP32 board
    esp32_serial_node = Node(
        package='arm_driver',
        executable='esp32_serial_node',
        name='esp32_serial_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': LaunchConfiguration('baudrate')
        }]
    )

    # Node 2: Converts MoveIt trajectories for the motor controller
    trajectory_converter_node = Node(
        package='arm_driver',
        executable='trajectory_converter_node',
        name='trajectory_converter_node',
        output='screen',
        parameters=[{
            'trajectory_topic': LaunchConfiguration('trajectory_topic')
        }]
    )

    # Node 3: Monitors voltage and temperature limits
    safety_monitor_node = Node(
        package='arm_driver',
        executable='safety_monitor_node',
        name='safety_monitor_node',
        output='screen',
        parameters=[{
            'volts_stage1_warning': 10.5,
            'temp_stage1_warning': 55
        }]
    )

    return LaunchDescription([
        port_arg,
        baudrate_arg,
        trajectory_topic_arg,
        esp32_serial_node,
        trajectory_converter_node,
        safety_monitor_node
    ])