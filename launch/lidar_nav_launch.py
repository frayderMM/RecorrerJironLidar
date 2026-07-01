import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('capytown_lidar_nav')
    default_params = os.path.join(pkg_share, 'config', 'nav_params.yaml')

    return LaunchDescription([
        Node(
            package='capytown_lidar_nav',
            executable='lidar_nav_node',
            name='lidar_nav_node',
            output='screen',
            parameters=[default_params],
        )
    ])
