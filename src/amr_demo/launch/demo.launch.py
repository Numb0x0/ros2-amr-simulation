"""One-command demo bring-up for the six-room mobile-manipulation scenario.

Order matters (see report, Errors #9 and #16): the simulator must be publishing /clock
and odom->base_footprint before Nav2's lifecycle nodes start, and AMCL must start with
the robot at its spawn pose (the map origin). So: sim now, Nav2 + RViz after a delay,
the mission executive after Nav2.

    ros2 launch amr_demo demo.launch.py
    ros2 run amr_demo send_task "Pick the red box from Room A and place it on the table in Room E"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_demo')
    nav2 = get_package_share_directory('nav2_bringup')
    ws = os.path.expanduser('~/ayush_workspace')

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds',
                                                                   'amr_building.sdf')),
        DeclareLaunchArgument('map', default_value=os.path.join(ws, 'maps',
                                                                 'building_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config',
                                                                         'nav2_params.yaml')),
        DeclareLaunchArgument('use_rviz', default_value='true'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')],
                          'use_rviz': 'false'}.items())

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'map': LaunchConfiguration('map'),
                          'params_file': LaunchConfiguration('params_file')}.items())

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('use_rviz')))

    executive = Node(package='amr_demo', executable='mission_executive', output='screen',
                     parameters=[{'use_sim_time': True}])

    detector = Node(package='amr_demo', executable='red_object_detector', output='screen',
                    parameters=[{'use_sim_time': True}])

    return LaunchDescription(args + [
        sim,
        TimerAction(period=15.0, actions=[nav, rviz]),
        TimerAction(period=30.0, actions=[executive, detector]),
    ])
