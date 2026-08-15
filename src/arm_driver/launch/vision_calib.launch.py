import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Package directories
    vision_pkg_dir = get_package_share_directory('vision')
    camera_info_path = os.path.join(vision_pkg_dir, 'config', 'camera_info.yaml')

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
        arguments=[
            '--x', '0', 
            '--y', '0', 
            '--z', '0.7239', 
            '--yaw', '0', 
            '--pitch', '1.5708', 
            '--roll', '0', 
            '--frame-id', 'base_link', 
            '--child-frame-id', 'overhead_camera_link'
        ],
        parameters=[{'use_sim_time': False}]
    )

    # Camera driver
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

    # Object detection node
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

    return LaunchDescription([
        manually_link_world_to_base,
        manually_link_base_to_camera,
        v4l2_camera_node,
        vision_node,
    ])