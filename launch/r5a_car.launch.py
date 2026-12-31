from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='r5a_car', executable='c30d_driver', name='c30d_driver',
             output='screen', emulate_tty=True),
        Node(package='r5a_car', executable='ld14p_driver', name='ld14p_driver',
             output='screen', emulate_tty=True),
        Node(package='r5a_car', executable='avoidance', name='avoidance',
             output='screen', emulate_tty=True),
        Node(package='r5a_car', executable='web_bridge', name='web_bridge',
             output='screen', emulate_tty=True),
    ])
