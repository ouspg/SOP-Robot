from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='inmoov_i2',
                executable='i2e_webcam',
                name='i2e_webcam_node',
                output='screen',
            ),
            Node(
                package='inmoov_i2',
                executable='i2head_bridge',
                name='i2head_bridge_node',
                output='screen',
                parameters=[
                    {
                        'serial_port': '/dev/ttyACM0',
                        'joint_config' :'config/i2head.yaml'
                    }
                ]
            )
        ]
    )
