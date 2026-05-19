import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('exploration')
    params_file = os.path.join(pkg_share, 'config', 'grid_map_params.yaml')

    return LaunchDescription([
        Node(
            package='exploration',
            executable='grid_map_exam_node',
            name='grid_map_node',
            output='screen',
            parameters=[params_file]
        )
    ])