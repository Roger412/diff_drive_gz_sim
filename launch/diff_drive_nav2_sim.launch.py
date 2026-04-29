from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
import os
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('diff_drive_gz_sim')

    xacro_description_file = os.path.join(pkg_share, 'model', 'robot.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'robot.rviz')
    bridge_params = os.path.join(pkg_share, 'parameters', 'bridge_parameters.yaml')
    slam_params = os.path.join(pkg_share, 'parameters', 'mapper_params_online_async.yaml')
    nav2_params = os.path.join(pkg_share, 'parameters', 'nav2_params.yaml')
    map_yaml = os.path.join(pkg_share, 'maps', 'map.yaml')
    default_world = os.path.join(pkg_share, 'worlds', 'restaurant_world.sdf')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_slam = LaunchConfiguration('use_slam')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')
    map_file = LaunchConfiguration('map')

    robot_description_raw = xacro.process_file(xacro_description_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': use_sim_time
        }],
        output='screen'
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'differential_drive_robot',
            '-allow_renaming', 'true'
        ],
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen',
    )

    camera_points_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_points_static_tf',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'depth_camera_link',
            'differential_drive_robot/base_footprint/rgbd_camera'
        ],
        output='screen'
    )

    lidar_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'lidar_link',
            'differential_drive_robot/base_footprint/gpu_lidar'
        ],
        output='screen'
    )

    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': world,
            'on_exit_shutdown': 'true'
        }.items(),
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            )
        ),
        condition=IfCondition(use_slam),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': use_sim_time
        }.items()
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'localization_launch.py'
            )
        ),
        condition=UnlessCondition(use_slam),
        launch_arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'params_file': nav2_params
        }.items()
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'navigation_launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock'
        ),
        DeclareLaunchArgument(
            'use_slam',
            default_value='true',
            description='Run SLAM Toolbox if true, otherwise use map localization'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz'
        ),
        DeclareLaunchArgument(
            'world',
            default_value=f'-r -v 4 {default_world}',
            description='Gazebo world arguments'
        ),
        DeclareLaunchArgument(
            'map',
            default_value=map_yaml,
            description='Full path to map yaml file when use_slam:=false'
        ),

        gz_launch,
        gz_bridge,
        robot_state_publisher_node,
        gz_spawn_entity,
        camera_points_static_tf,
        lidar_static_tf,
        rviz_node,
        slam_toolbox_launch,
        localization_launch,
        nav2_launch,
    ])