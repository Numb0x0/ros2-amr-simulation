#!/usr/bin/env bash
# End-to-end test of the one-command demo: launch, wait for the executive, send tasks,
# compare with Gazebo ground truth, shut down.   Usage: demo_test.sh "<task1>" ["<task2>" ...]
WS=$HOME/ayush_workspace; OUT=$WS/.agent/out
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo > $OUT/build_demo.log 2>&1 \
  || { echo BUILD FAILED; tail -30 $OUT/build_demo.log; exit 1; }
echo "build: $(grep -E 'Summary' $OUT/build_demo.log)"
source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f mission_executive; sleep 2; }
cleanup
ros2 launch amr_demo demo.launch.py use_rviz:=${USE_RVIZ:-false} > $OUT/demo_launch.log 2>&1 &
for i in $(seq 1 90); do ros2 action list 2>/dev/null | grep -q execute_task && break; sleep 2; done
echo "actions: $(ros2 action list 2>/dev/null | tr '\n' ' ')"
for i in $(seq 1 30); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && break; sleep 2; done
echo "bt_navigator: $(ros2 lifecycle get /bt_navigator 2>&1); amcl instances: $(ros2 node list | grep -c amcl)"
echo "truth at start: $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ')"
for task in "$@"; do
  echo "=================== TASK: $task"
  timeout 600 ros2 run amr_demo send_task "$task"
  echo "truth now: $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ')"
done
if [ -n "$SNAP" ]; then
  python3 $WS/src/amr_demo/scripts/save_image.py /detector/debug_image $OUT/detector_debug.png
  timeout 5 ros2 topic echo /detected_object --once 2>&1 | head -12
fi
[ -z "$KEEP" ] && cleanup
echo DEMO_TEST_DONE
