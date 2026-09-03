# ROS 2 AMR Simulation

Autonomous mobile robot in Gazebo Harmonic with ROS 2 Jazzy.
Differential drive, 360-sample GPU lidar, SLAM mapping, and
autonomous goal navigation with AMCL localization.

## Capabilities
- Reactive lidar obstacle avoidance
- SLAM mapping (slam_toolbox) of an 8x8 m environment
- Autonomous point-to-point navigation (Nav2)

## Results
- Map: 159 x 159 cells @ 0.05 m/pix
- Navigation: 2/2 goals SUCCEEDED, 0 recoveries
- Final position accuracy: 3.4 cm (tolerance 25 cm)

## Stack
ROS 2 Jazzy - Gazebo Harmonic - slam_toolbox - Nav2 (NavFn + MPPI)
- AMCL - ros_gz_bridge - RViz2

## Robot
Chassis 0.40 x 0.30 x 0.10 m, wheel radius 0.075 m,
wheel separation 0.28 m, robot_radius 0.27 m

## Run
    # Terminal A - simulation
    ros2 launch amr_demo gazebo.launch.py \
      gz_args:="-r src/amr_demo/worlds/amr_world.sdf"

    # Terminal B - navigation
    ros2 launch nav2_bringup bringup_launch.py \
      use_sim_time:=true autostart:=true \
      map:=$HOME/ayush_workspace/maps/amr_map.yaml \
      params_file:=$HOME/ayush_workspace/src/amr_demo/config/nav2_params.yaml

    # Terminal C - visualization
    ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true

## Note
AMCL only updates on motion (update_min_d 0.25 m / update_min_a 0.2 rad).
A stationary robot will show no map -> odom transform. This is expected.
