"""Navigasyon modu: dunya + robot + kayitli harita + AMCL + Nav2 + RViz.

Calistirma:
    ros2 launch my_robot_pkg navigation.launch.py
    ros2 launch my_robot_pkg navigation.launch.py map:=/tam/yol/harita.yaml

Baslatilmayanlar: slam_toolbox (harita kayitli), behavior_node ve
tomato_counter (/cmd_vel'e yazar ya da gereksiz yuk olusturur).

Gazebo + robot + kopru kismi mapping.launch.py ile AYNI tutulmali; birinde
yapilan duzeltme digerine de tasinmali.
"""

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
    nav2_bringup = get_package_share_directory('nav2_bringup')

    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'navigation.rviz')
    default_map = os.path.join(pkg, 'maps', 'greenhouse_map.yaml')
    default_params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    messages = []
    if not os.path.exists(default_map):
        messages.append(LogInfo(
            msg='UYARI: maps/greenhouse_map.yaml bulunamadi. Haritayi kaydedip '
                'colcon build calistirin ya da map:=<yol> verin.'))

    # Haritada olmayan yeni engel yalnizca greenhouse_nav.sdf'te var.
    world_arg = DeclareLaunchArgument(
        'world', default_value='greenhouse_nav.sdf',
        description='worlds/ klasorundeki SDF dosyasinin adi')
    world_path = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])

    map_arg = DeclareLaunchArgument(
        'map', default_value=default_map,
        description='Kayitli haritanin .yaml dosyasi (tam yol)')
    params_arg = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='Nav2 parametre dosyasi (tam yol)')

    # Haritalamadaki spawn konumuyla ayni olmali: map cercevesinin orijini
    # haritalamanin basladigi poz oldugu icin dogru baslangic testi buna dayanir.
    spawn_x_arg = DeclareLaunchArgument(
        'spawn_x', default_value='-5.5', description='Robotun baslangic x konumu (m)')
    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y', default_value='0.0', description='Robotun baslangic y konumu (m)')
    spawn_yaw_arg = DeclareLaunchArgument(
        'spawn_yaw', default_value='0.0', description='Robotun baslangic yonu (rad)')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world_path]}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'my_robot',
                            '-x', LaunchConfiguration('spawn_x'),
                            '-y', LaunchConfiguration('spawn_y'), '-z', '0.1',
                            '-Y', LaunchConfiguration('spawn_yaw')],
                 parameters=[{'use_sim_time': True}])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}])

    # Nav2'nin hazir bringup'i: map_server + AMCL + planner, controller,
    # smoother, behavior server, bt_navigator, velocity_smoother,
    # collision_monitor ... ve hepsini aktif eden lifecycle manager.
    # Keepout/speed bolgeleri kullanilmiyor; acik kalirsa maske dosyasi bekler.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_keepout_zones': 'False',
            'use_speed_zones': 'False',
        }.items())

    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription(messages + [
        world_arg, map_arg, params_arg, spawn_x_arg, spawn_y_arg, spawn_yaw_arg,
        gz, rsp, spawn, bridge, nav2, rviz])
