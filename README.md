# ROS 2 AMR Simulation

Differential-drive autonomous mobile robot in Gazebo Harmonic with ROS 2 Jazzy.
360-sample GPU lidar, reactive obstacle avoidance, and SLAM mapping.

**Stack:** ROS 2 Jazzy · Gazebo Harmonic · slam_toolbox · ros_gz_bridge · RViz2

**Run:**
    ros2 launch amr_demo gazebo.launch.py gz_args:="-r src/amr_demo/worlds/amr_world.sdf"
    ros2 run amr_demo obstacle_avoidance
    ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
