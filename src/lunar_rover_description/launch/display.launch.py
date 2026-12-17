import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('lunar_rover_description')
    xacro_file = os.path.join(pkg, 'urdf', 'lunar_rover.urdf.xacro')
    rviz_cfg = os.path.join(pkg, 'rviz', 'urdf.rviz')

    # Slider window if joint_state_publisher_gui is installed:
    #   sudo apt install ros-jazzy-joint-state-publisher-gui
    try:
        get_package_share_directory('joint_state_publisher_gui')
        jsp_pkg, jsp_exe = 'joint_state_publisher_gui', 'joint_state_publisher_gui'
    except PackageNotFoundError:
        jsp_pkg, jsp_exe = 'joint_state_publisher', 'joint_state_publisher'

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package=jsp_pkg, executable=jsp_exe, output='screen',
             # arm starts in its stowed pose
             parameters=[{'zeros': {'shoulder_pitch_joint': -1.2, 'elbow_pitch_joint': 2.2}}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             condition=__import__('launch.conditions', fromlist=['IfCondition']).IfCondition(
                 LaunchConfiguration('rviz')),
             output='screen'),
    ])
