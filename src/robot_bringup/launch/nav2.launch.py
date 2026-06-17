from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg = get_package_share_directory('robot_bringup')

    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    map_file = os.path.join(pkg, 'maps', 'map.yaml')

    return LaunchDescription([

        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[
                {'yaml_filename': map_file},
                {'use_sim_time': False}
            ],
            output='screen'
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_controller',
            executable='controller_server',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_planner',
            executable='planner_server',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            parameters=[params],
            output='screen'
        )
    ])