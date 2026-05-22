"""
Entorno de simulacion para A* Navigation con MCL custom (mcl_v3).

Reemplaza AMCL (Nav2) por mcl_custom/mcl_v3 para replicar fielmente
el stack del robot real y evaluar como el ruido de localizacion afecta
la navegacion A*.

TF chain:
  Gazebo DiffDrive plugin  →  /tf bridge  →  odom → base_footprint
  mcl_v3                   →  map → odom

Diferencias clave respecto al robot real:
  - laser_yaw_offset: 0.0   (LiDAR apunta adelante en Gazebo)
  - use_sim_time: true
  - Sin EKF (Gazebo provee odom perfecto; EKF no aporta en sim)

Uso:
  ros2 launch diff_drive_gz_sim diff_drive_a_star_mcl.launch.py

Localizar desde pose conocida (no scatter global):
  ros2 launch diff_drive_gz_sim diff_drive_a_star_mcl.launch.py \
    global_localization:=false init_x:=0.0 init_y:=0.0 init_theta:=0.0

Aumentar ruido de movimiento para probar robustez:
  ros2 launch diff_drive_gz_sim diff_drive_a_star_mcl.launch.py \
    motion_noise_x:=0.05 motion_noise_y:=0.05 motion_noise_theta:=0.08
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_gz   = get_package_share_directory('diff_drive_gz_sim')
    pkg_tcsm = get_package_share_directory('tcsm_sim')

    xacro_file   = os.path.join(pkg_gz, 'model', 'robot.xacro')
    rviz_config  = os.path.join(pkg_gz, 'rviz', 'robot.rviz')
    bridge_params = os.path.join(pkg_gz, 'parameters', 'bridge_parameters.yaml')
    default_map  = os.path.join(pkg_tcsm, 'maps', 'restaurant_map.yaml')
    default_world = os.path.join(pkg_tcsm, 'worlds', 'restaurant_world.sdf')

    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # ── launch args ───────────────────────────────────────────────────────────
    use_sim_time        = LaunchConfiguration('use_sim_time')
    use_rviz            = LaunchConfiguration('use_rviz')
    world               = LaunchConfiguration('world')
    map_file            = LaunchConfiguration('map')
    global_localization = LaunchConfiguration('global_localization')
    init_x              = LaunchConfiguration('init_x')
    init_y              = LaunchConfiguration('init_y')
    init_theta          = LaunchConfiguration('init_theta')
    motion_noise_x      = LaunchConfiguration('motion_noise_x')
    motion_noise_y      = LaunchConfiguration('motion_noise_y')
    motion_noise_theta  = LaunchConfiguration('motion_noise_theta')

    # ── Gazebo ────────────────────────────────────────────────────────────────
    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py',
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

    # ── Mapa (sin lifecycle, reemplaza nav2_map_server) ───────────────────────
    map_publisher = Node(
        package='tcsm_sim',
        executable='map_publisher_node',
        name='map_publisher',
        output='screen',
        parameters=[{
            'yaml_filename': map_file,
            'topic': '/map',
            'frame_id': 'map',
            'use_sim_time': use_sim_time,
        }],
    )

    # ── MCL v3 (reemplaza AMCL) ───────────────────────────────────────────────
    mcl_node = Node(
        package='mcl_custom',
        executable='mcl_v3',
        name='mcl_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': use_sim_time,

            'map_topic':         '/map',
            'scan_topic':        '/scan',
            'odom_topic':        '/odom',
            'initialpose_topic': '/initialpose',

            'map_frame':  'map',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',

            # LiDAR apunta adelante en Gazebo (≠ robot real donde es π)
            'laser_yaw_offset': 0.0,

            'num_particles':    500,
            'min_particles':    100,
            'particle_decay_rate': 0.90,
            'beam_step':        4,
            'endpoint_search_radius': 1,
            'max_range_for_scoring': 10.0,

            # Ruido del modelo de movimiento — ajustable via launch args
            'motion_noise_x':     ParameterValue(motion_noise_x,     value_type=float),
            'motion_noise_y':     ParameterValue(motion_noise_y,     value_type=float),
            'motion_noise_theta': ParameterValue(motion_noise_theta, value_type=float),

            'global_localization': ParameterValue(global_localization, value_type=bool),
            'init_x':     ParameterValue(init_x,     value_type=float),
            'init_y':     ParameterValue(init_y,     value_type=float),
            'init_theta': ParameterValue(init_theta, value_type=float),
            'init_std_x':     0.20,
            'init_std_y':     0.20,
            'init_std_theta': 0.30,

            'recovery_enabled':               True,
            'recovery_max_weight_threshold':  0.2,
            'recovery_num_particles':         50,
            'recovery_min_iterations':        10,

            'tf_broadcast_rate':  20.0,
            'tf_lookup_timeout':  0.1,
            'transform_tolerance': 0.1,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',   default_value='true'),
        DeclareLaunchArgument('use_rviz',       default_value='true'),
        DeclareLaunchArgument('world',
            default_value=f'-r -v 4 {default_world}'),
        DeclareLaunchArgument('map',
            default_value=default_map,
            description='Ruta al yaml del mapa (mismo que usa A*)'),
        DeclareLaunchArgument('global_localization', default_value='false',
            description='true=scatter global, false=seed en init_x/y/theta'),
        DeclareLaunchArgument('init_x',     default_value='0.0'),
        DeclareLaunchArgument('init_y',     default_value='0.0'),
        DeclareLaunchArgument('init_theta', default_value='0.0'),
        DeclareLaunchArgument('motion_noise_x',     default_value='0.02',
            description='Ruido traslacion x [m] por update'),
        DeclareLaunchArgument('motion_noise_y',     default_value='0.02',
            description='Ruido traslacion y [m] por update'),
        DeclareLaunchArgument('motion_noise_theta', default_value='0.03',
            description='Ruido rotacion [rad] por update'),
        gz_launch,
        gz_bridge,
        robot_state_publisher,
        gz_spawn,
        rviz_node,
        map_publisher,
        mcl_node,
    ])
