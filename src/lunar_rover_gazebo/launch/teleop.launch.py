from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Opens an xterm: keep it focused and press keys (i , j l u o m . k; q/z change speed).
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='0.1', description='initial linear speed m/s'),
        DeclareLaunchArgument('turn', default_value='0.2', description='initial turn rate rad/s'),
        Node(package='teleop_twist_keyboard', executable='teleop_twist_keyboard',
             name='teleop_keyboard', prefix='xterm -title "Rover teleop" -e',
             parameters=[{'stamped': True, 'frame_id': 'base_link', 'use_sim_time': True,
                          'speed': LaunchConfiguration('speed'),
                          'turn': LaunchConfiguration('turn')}],
             remappings=[('cmd_vel', '/cmd_vel')],  # tip_guard forwards to the controller
             output='screen'),
    ])
