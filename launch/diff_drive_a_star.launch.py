"""
Entorno de simulacion para A* Navigation.

Lanza:
  - Gazebo con test_world_1.sdf
  - ros_gz_bridge (clock, tf, odom, cmd_vel, scan, camara)
  - robot_state_publisher
  - spawn del robot en Gazebo
  - Nav2 localization (AMCL + map_server)  <- publica /map y TF map->odom
  - RViz (opcional)

NO lanza navigation_launch.py, por lo que ningun controller_server
ni collision_monitor escribiran en /cmd_vel. El unico publicador de
/cmd_vel debe ser el path_follower de a_star_navigation.

Uso basico:
  ros2 launch diff_drive_gz_sim diff_drive_a_star.launch.py

Con mapa alternativo:
  ros2 launch diff_drive_gz_sim diff_drive_a_star.launch.py \
    map:=/ruta/a/otro_mapa.yaml

Sin RViz:
  ros2 launch diff_drive_gz_sim diff_drive_a_star.launch.py use_rviz:=false
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('diff_drive_gz_sim')
    pkg_tcsm  = get_package_share_directory('tcsm_sim')

    xacro_file = os.path.join(pkg_share, 'model', 'robot.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'robot.rviz')
    bridge_params = os.path.join(pkg_share, 'parameters', 'bridge_parameters.yaml')
    nav2_params = os.path.join(pkg_share, 'parameters', 'nav2_params.yaml')
    default_map = os.path.join(pkg_tcsm, 'maps', 'restaurant_map.yaml')
    default_world = os.path.join(pkg_tcsm, 'worlds', 'restaurant_world.sdf')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')
    map_file = LaunchConfiguration('map')

    robot_description_raw = xacro.process_file(xacro_file).toxml()

    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={
            'gz_args': world,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_params}'],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    gz_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'differential_drive_robot',
            '-allow_renaming', 'true',
        ],
        output='screen',
    )

    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # AMCL + map_server unicamente.
    # Publica /map (map_server) y TF map->odom (AMCL).
    # NO incluye navigation_launch.py: sin controller_server,
    # sin velocity_smoother, sin collision_monitor en /cmd_vel.
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'localization_launch.py',
            )
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Usar reloj de simulacion',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Lanzar RViz',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=f'-r -v 4 {default_world}',
            description='Argumentos de mundo Gazebo',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Ruta al archivo yaml del mapa para AMCL',
        ),
        gz_launch,
        gz_bridge,
        robot_state_publisher,
        gz_spawn,
        rviz_node,
        localization_launch,
    ])
