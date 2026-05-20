from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('lidar_rpc')

    params_file = PathJoinSubstitution([pkg, 'config', 'lidar_params.yaml'])

    args = [
        DeclareLaunchArgument('host', default_value='172.16.100.202',
                              description='UE LidarRpcServer host IP'),
        DeclareLaunchArgument('port', default_value='41452',
                              description='UE LidarRpcServer port'),
        DeclareLaunchArgument('rate', default_value='20.0',
                              description='Publish rate (Hz)'),
        DeclareLaunchArgument('topic', default_value='lidar/points',
                              description='Point cloud topic name'),
        DeclareLaunchArgument('frame_id', default_value='lidar',
                              description='Frame id attached to the point cloud'),
        DeclareLaunchArgument('parent_frame_id', default_value='map',
                              description='Parent frame for the TF broadcast'),
        DeclareLaunchArgument('publish_tf', default_value='true',
                              description='Whether the node publishes map->lidar TF'),
    ]

    lidar_node = Node(
        package='lidar_rpc',
        executable='lidar_rpc_node',
        name='lidar_rpc',
        output='screen',
        parameters=[
            params_file,                               # 基础参数 (yaml)
            {                                           # 命令行参数覆盖 yaml
                'host':            LaunchConfiguration('host'),
                'port':            LaunchConfiguration('port'),
                'publish_rate_hz': LaunchConfiguration('rate'),
                'topic':           LaunchConfiguration('topic'),
                'frame_id':        LaunchConfiguration('frame_id'),
                'parent_frame_id': LaunchConfiguration('parent_frame_id'),
                'publish_tf':      LaunchConfiguration('publish_tf'),
            },
        ],
    )

    return LaunchDescription(args + [lidar_node])
