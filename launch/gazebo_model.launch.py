import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

from launch_ros.actions import Node


def generate_launch_description():

    # Package / robot names
    robot_xacro_name = 'differential_drive_robot'
    package_name = 'diff_drive_gz_sim'

    # Package paths
    pkg_share = get_package_share_directory(package_name)

    model_file = os.path.join(pkg_share, 'model', 'robot.xacro')
    bridge_params = os.path.join(pkg_share, 'parameters', 'bridge_parameters.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'robot.rviz')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')

    # Robot description from xacro
    robot_description = xacro.process_file(model_file).toxml()

    # Gazebo launch
    gazebo_launch = IncludeLaunchDescription(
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

    # Spawn robot in Gazebo
    spawn_model_node_gazebo = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', robot_xacro_name,
            '-topic', 'robot_description',
        ],
        output='screen',
    )

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time
        }]
    )

    # ROS-Gazebo bridge
    gazebo_ros_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen',
    )

    # RViz
    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': use_sim_time
        }]
    )

    # Static TF for RGBD camera pointcloud frame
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

    # Static TF for lidar frame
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

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock'
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz'
        ),

        DeclareLaunchArgument(
            'world',
            default_value='-r -v 4 empty.sdf',
            description='Gazebo world arguments'
        ),

        gazebo_launch,
        robot_state_publisher_node,
        spawn_model_node_gazebo,
        gazebo_ros_bridge_node,
        rviz_node,
        camera_points_static_tf,
        lidar_static_tf,
    ])