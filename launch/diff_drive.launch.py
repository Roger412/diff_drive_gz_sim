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
    slam_params = os.path.join(pkg_share, 'parameters', 'mapper_params_online_async.yaml')
    map_yaml = os.path.join(pkg_share, 'maps', 'map.yaml')
    default_world = os.path.join(pkg_share, 'worlds', 'test_world_1.sdf')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_slam = LaunchConfiguration('use_slam')
    use_rviz = LaunchConfiguration('use_rviz')
    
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

    lidar_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'lidar_link',
            'laser'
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

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    odometry_node = Node(
        package='movement_control',
        executable='odometry_node',
        name='odometry_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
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


    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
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


        robot_state_publisher_node,
        joint_state_publisher_node,
        lidar_static_tf,
        rviz_node,
        odometry_node,
        slam_toolbox_launch,
    ])