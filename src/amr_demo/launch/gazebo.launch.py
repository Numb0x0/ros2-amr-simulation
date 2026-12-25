"""Simulation bring-up: Gazebo Harmonic + robot (CAD model by default) + bridge (+ RViz).

    ros2 launch amr_demo gazebo.launch.py gz_args:="-r <world.sdf>"
    model:=<xacro>       amr_cad.urdf.xacro (default, Fusion 360 robot + arm)
                         amr.urdf.xacro     (earlier primitive mecanum base, no arm)
    use_rviz:=false      for automated tests
    clock_step:=0.005    /clock resolution in s (0 = every physics step, 1000 per second)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('amr_demo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    args = [
        DeclareLaunchArgument('gz_args', default_value='-r -s empty.sdf'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('model', default_value=os.path.join(pkg, 'urdf', 'amr_cad.urdf.xacro')),
        DeclareLaunchArgument('clock_step', default_value='0.005'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]
    model = LaunchConfiguration('model')
    has_arm = PythonExpression(["'amr_cad' in '", model, "'"])

    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'amr', '-z', '0.08',
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                            '-Y', LaunchConfiguration('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # only the earlier model without an arm; the CAD robot uses ros2_control for this
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/gripper/left_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/gripper/right_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        ],
        remappings=[('/clock', '/clock_raw')])        # see clock_throttle.py

    clock = Node(package='amr_demo', executable='clock_throttle', output='screen',
                 parameters=[{'step_s': ParameterValue(LaunchConfiguration('clock_step'),
                                                       value_type=float)}])

    # finger force control + contact-force measurement (needs the gripper_controller)
    gripper = Node(package='amr_demo', executable='gripper_force_controller', output='screen',
                   parameters=[{'use_sim_time': True}], condition=IfCondition(has_arm))

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    # switch timeout: on a busy computer the simulation is slow at first; with
                    # the default of 5 s the arm once stayed switched off for the whole run
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '60', '--switch-timeout', '60'],
                    condition=IfCondition(has_arm))

    controllers = RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=[spawner('joint_state_broadcaster'), spawner('arm_controller'),
                 spawner('gripper_controller')]))

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('use_rviz')))

    # Gazebo finds model://horse etc. in the package's gz_models directory
    models = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                       os.path.join(pkg, 'gz_models'))

    return LaunchDescription(args + [models, gz, rsp, spawn, bridge, clock, controllers, gripper,
                                     rviz])
