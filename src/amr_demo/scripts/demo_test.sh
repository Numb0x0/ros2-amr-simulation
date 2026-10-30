#!/usr/bin/env bash
# End-to-end test of the one-command demo: launch, wait for the executive, send tasks,
# compare with Gazebo ground truth, shut down.   Usage: demo_test.sh "<task1>" ["<task2>" ...]
# Env: X Y YAW spawn pose (AMCL is given the same pose), GUI=true for the Gazebo window.
WS=$HOME/ayush_workspace; OUT=$WS/.agent/out
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo amr_moveit_config > $OUT/build_demo.log 2>&1 \
  || { echo BUILD FAILED; tail -30 $OUT/build_demo.log; exit 1; }
echo "build: $(grep -E 'Summary' $OUT/build_demo.log)"
source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f mission_executive; pkill -9 -f move_group; pkill -9 -f manipulation_server; pkill -9 -f red_object_detector; pkill -9 -f spawner; sleep 2; }
cleanup
ros2 daemon stop > /dev/null 2>&1
X=${X:-0.0}; Y=${Y:-0.0}; YAW=${YAW:-0.0}
ros2 launch amr_demo demo.launch.py use_rviz:=${USE_RVIZ:-false} gui:=${GUI:-false} x:=$X y:=$Y yaw:=$YAW > $OUT/demo_launch.log 2>&1 &
for i in $(seq 1 90); do ros2 action list 2>/dev/null | grep -q execute_task && break; sleep 2; done
echo "actions: $(ros2 action list 2>/dev/null | tr '\n' ' ')"
for i in $(seq 1 30); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && break; sleep 2; done
echo "bt_navigator: $(ros2 lifecycle get /bt_navigator 2>&1); amcl instances: $(ros2 node list | grep -c amcl)"
for i in $(seq 1 60); do grep -q "manipulation server ready" $OUT/demo_launch.log && grep -q "You can start planning now" $OUT/demo_launch.log && break; sleep 2; done
echo "move_group: $(grep -c 'You can start planning now' $OUT/demo_launch.log); manipulation server: $(grep -c 'manipulation server ready' $OUT/demo_launch.log)"
QZ=$(python3 -c "import math;print(math.sin($YAW/2))"); QW=$(python3 -c "import math;print(math.cos($YAW/2))")
ros2 topic pub --times 3 -r 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: $X, y: $Y}, orientation: {z: $QZ, w: $QW}}, covariance: [0.04,0,0,0,0,0, 0,0.04,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.02]}}" > /dev/null 2>&1
echo "AMCL initial pose: ($X, $Y, $YAW)"
echo "truth at start: robot $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ') box $(gz model -m red_box -p | tail -2 | head -1 | tr -s ' ')"
for task in "$@"; do
  echo "=================== TASK: $task"
  timeout 600 ros2 run amr_demo send_task "$task"
  echo "truth now: robot $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ') box $(gz model -m red_box -p | tail -2 | head -1 | tr -s ' ')"
done
if [ -n "$SNAP" ]; then
  python3 $WS/src/amr_demo/scripts/save_image.py /detector/debug_image $OUT/detector_debug.png
  timeout 5 ros2 topic echo /detected_object --once 2>&1 | head -12
fi
[ -z "$KEEP" ] && cleanup
echo DEMO_TEST_DONE
