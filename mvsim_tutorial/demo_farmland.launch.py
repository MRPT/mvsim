# ROS2 launch file for the georeferenced farmland demo world (a pickup with a 3D
# LiDAR, IMU, low-cost GNSS and wheel odometry, driving along farm roads).
# Invokes mvsim/launch/launch_world.launch.py
# See: https://mvsimulator.readthedocs.io/en/latest/mvsim_node.html

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    mvsim_dir = get_package_share_directory('mvsim')
    world_file = os.path.join(mvsim_dir, 'mvsim_tutorial', 'demo_farmland.world.xml')

    args = [
        DeclareLaunchArgument('headless', default_value='False',
                              description='Run in headless mode'),
        DeclareLaunchArgument(
            'do_fake_localization', default_value='True',
            description='Publish tf "map" -> "odom" from the ground truth (fake localization). '
                        'Set to False when running SLAM or a localization node (e.g. MOLA).'),
        DeclareLaunchArgument('publish_tf_odom2baselink', default_value='True',
                              description='Publish tf "odom" -> "base_link"'),
        DeclareLaunchArgument('use_rviz', default_value='False',
                              description='Whether to launch RViz2'),
    ]

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mvsim_dir, 'launch', 'launch_world.launch.py')),
        launch_arguments={
            'world_file': world_file,
            'headless': LaunchConfiguration('headless'),
            'do_fake_localization': LaunchConfiguration('do_fake_localization'),
            'publish_tf_odom2baselink': LaunchConfiguration('publish_tf_odom2baselink'),
            'use_rviz': LaunchConfiguration('use_rviz'),
        }.items())

    return LaunchDescription(args + [world])
