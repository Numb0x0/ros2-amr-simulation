#!/usr/bin/env bash
# Clean-state Nav2 experiment: kill everything, launch sim, verify spawn pose (truth),
# start Nav2 with the given params, assert exactly one AMCL, send goals, shut down.
# Usage: nav_test.sh <tag> <params.yaml> <map.yaml> <world.sdf> "<x,y,yaw;...>"
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; TAG=$1; PARAMS=$2; MAP=$3; WORLD=$4; GOALS=$5
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_demo > $OUT/build_$TAG.log 2>&1 || { echo BUILD FAILED; exit 1; }
source $WS/install/setup.bash
# no mission executive here, so nobody sends the small objects that the low_objects_layer waits for
ALONE=$OUT/nav2_params_alone.yaml; sed '/low_objects_layer:/,/enabled:/ s/enabled: True/enabled: False/' $PARAMS > $ALONE
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; sleep 2; }
cleanup
echo "leftover procs: $(ps aux | grep -c -E '[g]z sim|[c]omponent_container|[a]mcl')"
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-r $WORLD" > $OUT/sim_$TAG.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
sleep 3
echo "spawn truth pose: $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ')"
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true autostart:=true map:=$MAP params_file:=$ALONE > $OUT/nav2_$TAG.log 2>&1 &
for i in $(seq 1 90); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && break; sleep 2; done
echo "bt_navigator: $(ros2 lifecycle get /bt_navigator 2>&1)"
echo "amcl instances: $(ros2 node list 2>/dev/null | grep -c amcl)"
python3 $WS/src/amr_demo/scripts/nav_goal_test.py --tag $TAG --goals="$GOALS" 2>&1
echo "nav2 errors: $(grep -c -i -E 'error|abort' $OUT/nav2_$TAG.log)"; grep -i -E "error" $OUT/nav2_$TAG.log | tail -5
cleanup
echo NAVTEST_DONE
