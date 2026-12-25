#!/usr/bin/env bash
# Clean-state driving-quality run: launch the building + Nav2 (no arm planning), drive the
# corridor legs, compare the direction of travel with the heading using ground truth.
# Usage: straightness_test.sh <tag> [params.yaml] [loops]
# Env: MODEL=<xacro>, GUI=true, OBSTACLE=x,y,size (a box that is not on the map)
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"
TAG=$1; PARAMS=${2:-$WS/src/amr_demo/config/nav2_params.yaml}; LOOPS=${3:-3}
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo > $OUT/build_$TAG.log 2>&1 || { echo BUILD FAILED; tail -20 $OUT/build_$TAG.log; exit 1; }
source $WS/install/setup.bash
# no mission executive here, so nobody sends the small objects that the low_objects_layer waits for
ALONE=$OUT/nav2_params_alone.yaml; sed '/low_objects_layer:/,/enabled:/ s/enabled: True/enabled: False/' $PARAMS > $ALONE
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f gripper_force; pkill -9 -f spawner; pkill -9 -f opennav; sleep 2; }
cleanup
[ "${GUI:-false}" = true ] && FLAGS="-r" || FLAGS="-s -r"
WORLD=$WS/src/amr_demo/worlds/amr_building.sdf
for attempt in 1 2 3; do
  ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="$FLAGS $WORLD" ${MODEL:+model:=$MODEL} > $OUT/sim_$TAG.log 2>&1 &
  for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
  sleep 4
  ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true autostart:=true use_composition:=False map:=$WS/maps/building_map_cad.yaml params_file:=$ALONE > $OUT/nav2_$TAG.log 2>&1 &
  for i in $(seq 1 60); do [ "$(grep -c 'Managed nodes are active' $OUT/nav2_$TAG.log)" -ge 2 ] && break; sleep 1; done
  [ "$(grep -c 'Managed nodes are active' $OUT/nav2_$TAG.log)" -ge 2 ] && break
  echo "Nav2 bring-up failed (attempt $attempt), relaunching"; cleanup
done
echo "Nav2 lifecycle managers active: $(grep -c 'Managed nodes are active' $OUT/nav2_$TAG.log) (need 2)"
python3 $WS/src/amr_demo/scripts/set_initial_pose.py 0 0 0 2>&1 | tail -1
timeout 1500 python3 $WS/src/amr_demo/scripts/straightness_test.py --tag $TAG --loops $LOOPS ${OBSTACLE:+--obstacle=$OBSTACLE} 2>&1
echo "controller warnings: $(grep -c -E 'missed its desired rate|Failed to make progress|No valid' $OUT/nav2_$TAG.log)"
[ -z "$KEEP" ] && cleanup
echo STRAIGHTNESS_DONE
