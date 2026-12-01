import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('parkolohaz_planner')
    params = os.path.join(share, 'config', 'params.yaml')
    rviz_config = os.path.join(share, 'rviz', 'parkolohaz.rviz')
    rviz_args = ['-d', rviz_config] if os.path.exists(rviz_config) else []

    def node(executable):
        return Node(package='parkolohaz_planner', executable=executable, name=executable,
                    parameters=[params], output='screen')

    return LaunchDescription([
        node('map_publisher'),
        node('world_viz'),
        node('planner'),
        node('vehicle_sim'),
        node('pure_pursuit'),
        Node(package='rviz2', executable='rviz2', name='rviz2', arguments=rviz_args),
    ])
