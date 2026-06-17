from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    # ======================
    # 📦 Packages
    # ======================
    bringup_pkg = get_package_share_directory('robot_bringup')
    description_pkg = get_package_share_directory('my_robot_description')

    # ======================
    # 🤖 URDF / XACRO
    # ======================
    urdf_file = os.path.join(
        description_pkg,
        'urdf',
        'final2.xml'
    )

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    # ======================
    # 🔹 Joint State Publisher
    # ======================
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )

    # ======================
    # 🤖 Robot State Publisher
    # ======================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False
        }]
    )

    # ======================
    # 🔹 Odom + EKF + IMU
    # ======================
    odom_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_pkg,
                'launch',
                'full_system.launch.py'
            )
        )
    )

    # ======================
    # 🔹 Lidar
    # ======================
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_pkg,
                'launch',
                'lidar.launch.py'
            )
        )
    )

    # ======================
    # 🔹 SLAM PARAM FILE
    # ======================
    slam_params_file = os.path.join(
        bringup_pkg,
        'config',
        'slam_params.yaml'
    )

    # ======================
    # 🔥 SLAM TOOLBOX
    # ======================
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file]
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

    # ======================
    # 🚀 Launch
    # ======================
    return LaunchDescription([

        # 🔹 Joint states for revolute joints
        joint_state_publisher,

        # 🤖 URDF TF Tree
        robot_state_publisher,

        # 🔹 Encoder + EKF
        odom_launch,

        # 🔹 Lidar
        lidar_launch,

        # 🔥 Delay SLAM startup slightly
        TimerAction(
            period=3.0,
            actions=[slam]
        ),

        # 🖥️ RViz
        rviz_node

    ])