import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    # slam_toolboxはライフサイクルノードで、付属のlaunchが設定・有効化まで進める。
    slam = IncludeLaunchDescription(
        os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py'),
        launch_arguments={'slam_params_file': os.path.join(share, 'config', 'slam_mapping.yaml')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='home'),
        slam,
        Node(package='amr_navigation', executable='nav_map', name='nav_map', output='screen',
             parameters=[{'mode': 'mapping', 'map_name': LaunchConfiguration('map_name')}]),
    ])
