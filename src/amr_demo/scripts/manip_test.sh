#!/usr/bin/env bash
# Physical pick-and-place test without Nav2: CAD robot spawned in Room A facing the red box
# (box 0.345 m ahead of base_footprint), MoveIt + wrist-camera detector + manipulation
# server, then scripts/manip_test.py (look, pick with a deliberately wrong estimate,
# carry, place back on the floor). Ground truth from gz is printed for every step.
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; T=manip
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo amr_moveit_config > $OUT/build_$T.log 2>&1 \
  || { echo BUILD FAILED; tail -30 $OUT/build_$T.log; exit 1; }
source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f spawner; pkill -9 -f move_group; pkill -9 -f red_object_detector; pkill -9 -f manipulation_server; pkill -9 -f gripper_force_controller; pkill -9 -f colour_object_detector; sleep 2; }
cleanup
ros2 daemon stop > /dev/null 2>&1
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-s -r $WS/src/amr_demo/worlds/amr_building.sdf" x:=${X:--6.3} y:=${Y:-3.255} yaw:=${YAW:-1.5708} > $OUT/sim_$T.log 2>&1 &
for i in $(seq 1 90); do ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2>/dev/null | grep -q "name='gripper_controller'.*state='active'" && break; sleep 2; done
echo "controllers: $(ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2>/dev/null | grep -o "name='[a-z_]*', state='[a-z]*'" | tr '\n' ' ')"
echo "box truth at start: $(gz model -m red_box -p | tail -2 | tr -s ' ' | tr '\n' ' ')"
gz service -l | grep -E "entity/system/add" || echo "NO system/add service"
ros2 launch amr_moveit_config move_group.launch.py > $OUT/move_group_$T.log 2>&1 &
for i in $(seq 1 60); do grep -q "You can start planning now" $OUT/move_group_$T.log && break; sleep 2; done
grep -m1 -E "You can start planning now|FATAL" $OUT/move_group_$T.log
ros2 run amr_demo red_object_detector --ros-args -p use_sim_time:=true > $OUT/det_$T.log 2>&1 &
ros2 run amr_demo manipulation_server --ros-args -p use_sim_time:=true -p debug_fix:=${DEBUG_FIX:-false} -p grip_force:=${GRIP_FORCE:-3.0} -p use_grasp_lock:=${GRASP_LOCK:-false} > $OUT/server_$T.log 2>&1 &
sleep 8
python3 $WS/src/amr_demo/scripts/${CLIENT:-manip_test.py} 2>&1
echo "--- manipulation server log"; grep -vE "^\s*$" $OUT/server_$T.log | cut -c1-260 | tail -25
echo "--- detector log"; grep -E "WARN|ERROR|Traceback" $OUT/det_$T.log | cut -c1-300 | head -6
cleanup
echo MANIPTEST_DONE
