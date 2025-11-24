from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='hydrone_tasks',
            executable='sensors_detector',
            name='sensors_detector',
            output='screen'
        ),
        Node(
            package='hydrone_cpp_tasks',
            executable='base_detector',
            name='base_detector',
            output='screen'
        ),
        Node(
            package='hydrone_cpp_tasks',
            executable='inspection_task',
            name='inspection_task',
            output='screen'
        )
    ])
