import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory('lunar_rover_description')
    gz_pkg = get_package_share_directory('lunar_rover_gazebo')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'lunar_rover.urdf.xacro')
    # Kept in the gazebo package: controller_manager drops arguments containing "robot_description"
    controllers = os.path.join(gz_pkg, 'config', 'controllers.yaml')

    world_arg = DeclareLaunchArgument('world', default_value='lunar_surface.world')
    guard_arg = DeclareLaunchArgument('tip_guard', default_value='true',
                                      description='tilt-based speed limiting; commands go to /cmd_vel')
    world = PathJoinSubstitution([gz_pkg, 'worlds', LaunchConfiguration('world')])

    robot_description = Command(['xacro ', xacro_file, ' controllers_config:=', controllers])

    # model://lunar_rover_gazebo/... resolves through this path
    resource_path = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(gz_pkg) + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': ParameterValue(robot_description, value_type=str), 'use_sim_time': True}],
               output='screen')

    gazebo = ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen')

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'lunar_rover',
                            '-x', '0.0', '-y', '0.0', '-z', '0.5'],
                 output='screen')

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'], output='screen')
    ddc = Node(package='controller_manager', executable='spawner',
               arguments=['diff_drive_controller'], output='screen')

    payload = [Node(package='controller_manager', executable='spawner',
                    arguments=[c], output='screen')
               for c in ('arm_controller', 'gripper_controller', 'lid_controller')]

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen')

    guard = Node(package='lunar_rover_control', executable='tip_guard',
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('tip_guard')), output='screen')

    return LaunchDescription([
        world_arg, guard_arg, guard, resource_path, rsp, gazebo, spawn, bridge,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
        RegisterEventHandler(OnProcessExit(target_action=ddc, on_exit=payload)),
    ])
