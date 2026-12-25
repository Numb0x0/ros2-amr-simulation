"""One-command demo bring-up for the six-room mobile-manipulation scenario.

Order matters: the simulator must be publishing /clock
and odom->base_footprint before Nav2's lifecycle nodes start, and AMCL must start with
the robot at its spawn pose (the map origin). So: sim now, Nav2 + RViz after a delay,
MoveIt (move_group) and the manipulation server after the arm controllers are up, the
mission executive after Nav2. GUI off with gui:=false (server only, faster).

    ros2 launch amr_demo demo.launch.py
    ros2 run amr_demo send_task "Pick the red box from Room A and place it on the table in Room E"
    ros2 run amr_demo send_task "Sort the waste in Room F"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter

from amr_demo.workspace import workspace_root


def generate_launch_description():
    pkg = get_package_share_directory('amr_demo')
    nav2 = get_package_share_directory('nav2_bringup')
    ws = workspace_root()

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds',
                                                                   'amr_building.sdf')),
        DeclareLaunchArgument('map', default_value=os.path.join(ws, 'maps',
                                                                 'building_map_cad.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config',
                                                                         'nav2_params.yaml')),
        DeclareLaunchArgument('use_rviz', default_value='false'),   # true: map and floor coverage
        DeclareLaunchArgument('hri_host', default_value='host.docker.internal'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),     # spawn pose; if not the origin,
        DeclareLaunchArgument('y', default_value='0.0'),     # also give AMCL the pose
        DeclareLaunchArgument('yaw', default_value='0.0'),   # (RViz 2D Pose Estimate)
    ]
    gz_flags = PythonExpression(["'-r ' if '", LaunchConfiguration('gui'),
                                 "' == 'true' else '-s -r '"])

    # an included launch file shares our settings: the 'use_rviz': 'false' it gets would also
    # switch RViz off here, so the user's choice is kept under another name first
    keep_rviz = SetLaunchConfiguration('demo_rviz', LaunchConfiguration('use_rviz'))
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gz_args': [gz_flags, LaunchConfiguration('world')],
                          'use_rviz': 'false', 'x': LaunchConfiguration('x'),
                          'y': LaunchConfiguration('y'),
                          'yaw': LaunchConfiguration('yaw')}.items())

    # Nav2 shuts itself down when one of its nodes gives no sign of life for 4 s on the wall
    # clock. Right on a robot; here one hiccup of a busy computer ended the localisation in the
    # middle of a mission. So no such watch in the simulation (keep it on the real robot).
    nav = GroupAction([SetParameter('bond_timeout', 0.0), IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'map': LaunchConfiguration('map'),
                          # separate processes: under load the composed container's
                          # load_node service timed out and Nav2 never came up (e2e run 1)
                          'use_composition': 'False',
                          'params_file': LaunchConfiguration('params_file')}.items())])

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', os.path.join(pkg, 'config', 'demo.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('demo_rviz')))

    executive = Node(package='amr_demo', executable='mission_executive', output='screen',
                     parameters=[{'use_sim_time': True}])

    detector = Node(package='amr_demo', executable='colour_object_detector', output='screen',
                    parameters=[{'use_sim_time': True}])

    moveit = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('amr_moveit_config'), 'launch', 'move_group.launch.py')))

    manipulation = Node(package='amr_demo', executable='manipulation_server', output='screen',
                        parameters=[{'use_sim_time': True, 'world_name': 'amr_building',
                                     'grip_force': 5.0}])

    hazards = Node(package='amr_demo', executable='hazard_detector', output='screen',
                   parameters=[{'use_sim_time': True}])

    waste = Node(package='amr_demo', executable='waste_detector', output='screen',
                 parameters=[{'use_sim_time': True}])

    hri = Node(package='amr_demo', executable='hri_bridge', output='screen',
               parameters=[{'use_sim_time': True, 'host': LaunchConfiguration('hri_host')}])

    return LaunchDescription(args + [
        keep_rviz,
        sim,
        TimerAction(period=15.0, actions=[nav, rviz]),
        TimerAction(period=30.0, actions=[moveit]),
        TimerAction(period=45.0, actions=[executive, detector, manipulation, hazards, waste, hri]),
    ])
