#!/usr/bin/env bash
# Diagnose "Nav2 commands but the robot does not move": trace the cmd_vel chain
# controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> cmd_vel
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; WORLD=${1:-$WS/src/amr_demo/worlds/amr_building.sdf}; PARAMS=${2:-$WS/src/amr_demo/config/nav2_params.yaml}
source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f slam_toolbox; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f spawner; pkill -9 -f nav_goal_test; sleep 2; }
cleanup
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-r $WORLD" > $OUT/sim_diag.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
sleep 3
echo "== direct /cmd_vel test (no Nav2): truth before/after 2 s at vx=0.2"
gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' '; echo
timeout 3 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null 2>&1
ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1   # MecanumDrive keeps the last command
gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' '; echo
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true autostart:=true slam:=True \
  map:=$WS/maps/amr_map.yaml params_file:=$PARAMS > $OUT/nav2_diag.log 2>&1 &
for i in $(seq 1 90); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && break; sleep 2; done
echo "bt_navigator: $(ros2 lifecycle get /bt_navigator 2>&1)"
for n in controller_server velocity_smoother collision_monitor behavior_server planner_server; do echo "$n: $(ros2 lifecycle get /$n 2>&1)"; done
echo "== scan / odom rates (sim)"; timeout 6 ros2 topic hz /scan 2>&1 | tail -2; timeout 6 ros2 topic hz /odom 2>&1 | tail -2
echo "== clock vs scan stamp"; timeout 3 ros2 topic echo /clock --once 2>&1 | head -4; timeout 3 ros2 topic echo /scan --once --field header 2>&1 | head -5
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: -2.0, y: 0.0}, orientation: {w: 1.0}}}}" > $OUT/diag_goal.log 2>&1 &
sleep 6
for t in /cmd_vel_nav /cmd_vel_smoothed /cmd_vel; do echo "== $t"; ros2 topic info $t 2>&1 | head -3; timeout 4 ros2 topic echo $t --once 2>&1 | head -8; done
echo "== params: $PARAMS"; echo "== collision_monitor_state"; timeout 3 ros2 topic echo /collision_monitor_state --once 2>&1 | head -5
echo "== local costmap footprint cost at robot"; timeout 4 ros2 topic echo /local_costmap/published_footprint --once 2>&1 | head -6
sleep 10
echo "== truth after 16 s of navigation"; gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' '; echo
grep -iE "warn|error" $OUT/nav2_diag.log | grep -v Utils | cut -c1-200 | sort | uniq -c | sort -rn | head -15
cleanup
echo DIAG_DONE
