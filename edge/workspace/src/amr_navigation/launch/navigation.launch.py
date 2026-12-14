import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    params = os.path.join(share, 'config', 'nav2.yaml')
    bt = {'default_nav_to_pose_bt_xml': os.path.join(share, 'behavior_trees', 'navigate_to_pose.xml')}
    nav_nodes = [
        ('nav2_controller', 'controller_server', 'controller_server'),
        ('nav2_planner', 'planner_server', 'planner_server'),
        ('nav2_behaviors', 'behavior_server', 'nav2_behaviors'),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='home'),
        Node(package='amr_navigation', executable='nav_map', name='nav_map', output='screen',
             parameters=[{'mode': 'navigation', 'map_name': LaunchConfiguration('map_name')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[params]),
        *[Node(package=pkg, executable=exe, name=name, output='screen',
               parameters=[params, bt] if name == 'bt_navigator' else [params])
          for pkg, exe, name in nav_nodes],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen',
             parameters=[{'autostart': True, 'node_names': ['amcl'] + [name for _, _, name in nav_nodes]}]),
    ])
