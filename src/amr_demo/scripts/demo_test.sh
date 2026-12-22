#!/usr/bin/env bash
# End-to-end test of the one-command demo: launch, wait for the executive, send tasks,
# compare with Gazebo ground truth, shut down.   Usage: demo_test.sh "<task1>" ["<task2>" ...]
# Env: X Y YAW spawn pose (AMCL is given the same pose), GUI=true for the Gazebo window.
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo amr_moveit_config > $OUT/build_demo.log 2>&1 \
  || { echo BUILD FAILED; tail -30 $OUT/build_demo.log; exit 1; }
echo "build: $(grep -E 'Summary' $OUT/build_demo.log)"
source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f mission_executive; pkill -9 -f move_group; pkill -9 -f manipulation_server; pkill -9 -f red_object_detector; pkill -9 -f colour_object_detector; pkill -9 -f hazard_detector; pkill -9 -f hri_bridge; pkill -9 -f gripper_force_controller; pkill -9 -f gripper_force; pkill -9 -f safety_supervisor; pkill -9 -f spawner; pkill -9 -f opennav; sleep 2; }
cleanup
ros2 daemon stop > /dev/null 2>&1
X=${X:-0.0}; Y=${Y:-0.0}; YAW=${YAW:-0.0}
for attempt in 1 2 3; do
  ros2 launch amr_demo demo.launch.py use_rviz:=${USE_RVIZ:-false} gui:=${GUI:-false} hri_host:=${HRI_HOST:-host.docker.internal} x:=$X y:=$Y yaw:=$YAW > $OUT/demo_launch.log 2>&1 &
  for i in $(seq 1 90); do ros2 action list 2>/dev/null | grep -q execute_task && break; sleep 2; done
  echo "actions: $(ros2 action list 2>/dev/null | tr '\n' ' ')"
  for i in $(seq 1 90); do [ "$(grep -c 'Managed nodes are active' $OUT/demo_launch.log)" -ge 2 ] && break; sleep 2; done
  echo "Nav2 lifecycle managers active: $(grep -c 'Managed nodes are active' $OUT/demo_launch.log) (need 2)"
  [ "$(grep -c 'Managed nodes are active' $OUT/demo_launch.log)" -ge 2 ] && break
  # Nav2 bring-up can lose a lifecycle reply while the machine is loaded (AMCL change_state
  # timeout -> "Aborting bringup"); every goal is then rejected. Relaunch instead of testing.
  echo "NAV2 BRING-UP FAILED on attempt $attempt: $(grep -m1 -o 'Aborting bringup\|failed to send response to /[a-z_]*/change_state' $OUT/demo_launch.log); relaunching"
  cleanup
done
for i in $(seq 1 90); do grep -q "manipulation server ready" $OUT/demo_launch.log && grep -q "You can start planning now" $OUT/demo_launch.log && break; sleep 2; done
echo "move_group: $(grep -c 'You can start planning now' $OUT/demo_launch.log); manipulation server: $(grep -c 'manipulation server ready' $OUT/demo_launch.log)"
python3 $WS/src/amr_demo/scripts/set_initial_pose.py $X $Y $YAW 2>&1 | tail -1
echo "AMCL initial pose: ($X, $Y, $YAW)"
echo "truth at start:"; python3 $WS/src/amr_demo/scripts/truth.py
for task in "$@"; do
  echo "=================== TASK: $task"
  timeout 600 ros2 run amr_demo ${SENDER:-send_task} "$task"
  echo "truth now:"; python3 $WS/src/amr_demo/scripts/truth.py
done
if [ -n "$SNAP" ]; then
  python3 $WS/src/amr_demo/scripts/save_image.py /detector/debug_image $OUT/detector_debug.png
  timeout 5 ros2 topic echo /detected_object --once 2>&1 | head -12
fi
[ -z "$KEEP" ] && cleanup
echo DEMO_TEST_DONE
