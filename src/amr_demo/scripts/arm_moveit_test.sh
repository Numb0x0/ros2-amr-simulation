#!/usr/bin/env bash
# CAD robot + controllers + MoveIt move_group, then run scripts/arm_test.py.
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; T=armtest; R=${1:-0.22}
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo amr_moveit_config > $OUT/build_$T.log 2>&1 \
  || { echo BUILD FAILED; tail -30 $OUT/build_$T.log; exit 1; }
source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f spawner; pkill -9 -f move_group; sleep 2; }
cleanup
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-r $WS/src/amr_demo/worlds/amr_world.sdf" > $OUT/sim_$T.log 2>&1 &
for i in $(seq 1 90); do ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2>/dev/null | grep -q "name='arm_controller'.*state='active'" && break; sleep 2; done
echo "controllers: $(ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers 2>/dev/null | grep -o "name='[a-z_]*', state='[a-z]*'" | tr '\n' ' ')"
ros2 launch amr_moveit_config move_group.launch.py > $OUT/move_group_$T.log 2>&1 &
for i in $(seq 1 60); do grep -q "You can start planning now" $OUT/move_group_$T.log && break; sleep 2; done
grep -m1 -E "You can start planning now|FATAL" $OUT/move_group_$T.log
python3 $WS/src/amr_demo/scripts/arm_test.py $R 2>&1
grep -E "ERROR|Collision|collision" $OUT/move_group_$T.log | head -8
cleanup
echo ARMTEST_DONE
