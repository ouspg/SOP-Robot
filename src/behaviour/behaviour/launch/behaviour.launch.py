import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    repo_root = os.environ.get('SOP_ROBOT_ROOT', '')
    default_facs_config = (
        os.path.join(repo_root, 'config', 'i2head_facs.yaml') if repo_root else ''
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'facs_config',
                default_value=default_facs_config,
                description='Path to FACS YAML config file',
            ),
            Node(
                package='behaviour',
                executable='face_track',
                name='face_track_node',
                output='screen',
            ),
            Node(
                package='behaviour',
                executable='head_movement',
                name='head_movement_node',
                output='screen',
                parameters=[
                    {
                        'enable_gesture_commands': False,
                    }
                ],
            ),
            Node(
                package='behaviour',
                executable='head_gesture',
                name='head_gesture_node',
                output='screen',
            ),
            Node(
                package='behaviour',
                executable='facs',
                name='facs_node',
                output='screen',
                parameters=[
                    {
                        'facs_config': LaunchConfiguration('facs_config'),
                    }
                ],
            ),
        ]
    )
