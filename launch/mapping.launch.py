import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('my_robot_pkg')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    slam_toolbox = get_package_share_directory('slam_toolbox')

    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    slam_cfg = os.path.join(pkg, 'config', 'slam_params.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'mapping.rviz')

    # Final dünyası henüz yoksa mevcut sera dünyası kullanılır
    default_world = 'greenhouse_final.sdf'
    messages = []
    if not os.path.exists(os.path.join(pkg, 'worlds', default_world)):
        default_world = 'greenhouse.sdf'
        messages.append(LogInfo(
            msg='greenhouse_final.sdf bulunamadı; varsayılan dünya: greenhouse.sdf'))

    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world,
        description='worlds/ klasöründeki SDF dosyasının adı')
    world_path = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])

    spawn_x_arg = DeclareLaunchArgument(
        'spawn_x', default_value='-5.5',
        description='Robotun başlangıç x konumu (m)')
    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y', default_value='0.0',
        description='Robotun başlangıç y konumu (m)')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world_path]}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'my_robot',
                            '-x', LaunchConfiguration('spawn_x'),
                            '-y', LaunchConfiguration('spawn_y'), '-z', '0.1'],
                 parameters=[{'use_sim_time': True}])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}])

    # slam_toolbox lifecycle düğümüdür; kendi launch dosyası onu otomatik etkinleştirir
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_cfg, 'use_sim_time': 'true'}.items())

    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription(messages + [world_arg, spawn_x_arg, spawn_y_arg,
                                         gz, rsp, spawn, bridge, slam, rviz])
