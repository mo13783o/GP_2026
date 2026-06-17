from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    # ==================================================
    # Packages
    # ==================================================
    encoder_pkg = get_package_share_directory('encoder_odometry')
    bringup_pkg = get_package_share_directory('robot_bringup')

    # ==================================================
    # EKF Config
    # ==================================================
    ekf_config_path = os.path.join(
        encoder_pkg,
        'config',
        'ekf.yaml'
    )

    print("EKF CONFIG PATH:", ekf_config_path)

    # ==================================================
    # LiDAR Launch
    # ==================================================
    # lidar_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(
    #             bringup_pkg,
    #             'launch',
    #             'lidar.launch.py'
    #         )
    #     )
    # )

    # ==================================================
    # Encoder + IMU Node
    # ==================================================
    encoder_node = Node(
        package='encoder_odometry',
        executable='encoder_odom_node',
        name='encoder_odometry_node',
        output='screen',
        parameters=[{
            'port': '/dev/ttyACM0'
        }]
    )

    # ==================================================
    # EKF Node
    # ==================================================
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path],
        emulate_tty=True
    )

    # ==================================================
    # cmd_vel Bridge
    # ==================================================
    cmd_vel_bridge = Node(
        package='cmd_vel_bridge',
        executable='bridge',   # Verify with:
        # ros2 pkg executables cmd_vel_bridge
        name='cmd_vel_bridge',
        output='screen'
    )

    # ======================
    # 🖥️ RVIZ
    # ======================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', '/home/mosrorr/GP_2026/slam_config.rviz'],
        output='screen'
    )

    # ==================================================
    # Launch Description
    # ==================================================
    return LaunchDescription([

        # Encoder + IMU
        encoder_node,

        # EKF
        ekf_node,

        # LiDAR
        #lidar_launch,

        # cmd_vel bridge
        cmd_vel_bridge,

    ])