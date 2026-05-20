"""一键启动: lidar_rpc_node + RViz2"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('lidar_rpc')

    rviz_config = PathJoinSubstitution([pkg, 'config', 'lidar.rviz'])
    params_file = PathJoinSubstitution([pkg, 'config', 'lidar_params.yaml'])

    args = [
        DeclareLaunchArgument('host', default_value='192.168.1.100',
                              description='UE LidarRpcServer host IP'),
        DeclareLaunchArgument('port', default_value='41452',
                              description='UE LidarRpcServer port'),
        DeclareLaunchArgument('rate', default_value='20.0',
                              description='Publish rate (Hz)'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Launch RViz2'),
    ]

    lidar_node = Node(
        package='lidar_rpc',
        executable='lidar_rpc_node',
        name='lidar_rpc',
        output='screen',
        parameters=[
            params_file,
            {
                'host': LaunchConfiguration('host'),
                'port': LaunchConfiguration('port'),
                'publish_rate_hz': LaunchConfiguration('rate'),
            },
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [lidar_node, rviz_node])