"""MoveIt 2 move_group for the AMR arm (simulation time, controllers from gz_ros2_control)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('amr_demo'), 'urdf', 'amr_cad.urdf.xacro')
    mc = (MoveItConfigsBuilder('amr', package_name='amr_moveit_config')
          .robot_description(file_path=urdf)
          .robot_description_semantic(file_path='config/amr.srdf')
          .robot_description_kinematics(file_path='config/kinematics.yaml')
          .joint_limits(file_path='config/joint_limits.yaml')
          .trajectory_execution(file_path='config/moveit_controllers.yaml')
          .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
          .planning_scene_monitor(publish_robot_description=True,
                                  publish_robot_description_semantic=True)
          .to_moveit_configs())
    move_group = Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                      parameters=[mc.to_dict(), {'use_sim_time': True}])
    return LaunchDescription([move_group])
