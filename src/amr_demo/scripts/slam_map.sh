#!/usr/bin/env bash
# Build a SLAM map of a world: sim + Nav2 in SLAM mode (slam_toolbox instead of AMCL),
# Nav2 tours a list of waypoints on the growing map, then the map is saved.
# Usage: slam_map.sh <world.sdf> <map_out_basename> ["<x,y,yaw;...>"] [params.yaml]
# The default tour has 52 stops and looks behind all furniture of the six rooms. The first one
# (17 stops) did not: 39 % of Room C was missing, and the robot lost its position there.
# Check the result with map_check.py.
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; WORLD=$1; MAPOUT=$2
TOUR="3,0,0;6,0,1.57;6.1,2.3,2.4;3.9,2.5,1.57;3.8,4.2,0.5;5.1,4.4,0;6.5,4.35,0;7.4,4.25,0;8.4,4.1,-1.57;8.35,2.3,3.14;6,1.9,-1.57;6,-2.0,-1.0;7.8,-2.2,-1.57;7.85,-4.2,-1.57;8.1,-5.2,3.14;7.5,-5.1,2.4;6.3,-3.9,3.14;5.6,-5.1,3.14;3.9,-5.0,1.57;3.9,-3.6,3.14;2.2,-4.0,3.14;1.5,-5.0,-1.57;1.3,-3.2,2.4;0,-3.3,3.14;-1.5,-4.8,3.14;-1.6,-2.2,0;0,-1.6,1.57;0,0,3.14;-3,0,3.14;-6,0,-1.57;-6.1,-2.0,3.14;-7.6,-3.0,-1.57;-8.2,-4.3,0;-6.1,-4.2,0;-4.6,-4.2,1.57;-4.2,-2.4,3.14;-6,-1.6,1.57;-6,0,1.57;-6,2.3,3.14;-7.2,3.2,1.57;-7.6,4.9,0;-5.9,4.9,-0.7;-5.3,3.4,-0.7;-3.9,2.3,1.0;-3.6,3.9,0;-2.0,3.9,0;-0.9,4.6,0;0.7,4.6,0;2.4,3.9,-1.57;2.3,2.1,3.14;0.3,2.1,-1.57;0,0,0"
GOALS=${3:-$TOUR}
PARAMS=${4:-$WS/src/amr_demo/config/nav2_params.yaml}
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash
# no mission executive here, so nobody sends the small objects that the low_objects_layer waits for
ALONE=$OUT/nav2_params_alone.yaml; sed '/low_objects_layer:/,/enabled:/ s/enabled: True/enabled: False/' $PARAMS > $ALONE
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f slam_toolbox; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; sleep 2; }
cleanup
ros2 daemon stop > /dev/null 2>&1
echo "params: $PARAMS"
# animals and small things on the floor do not belong in a map
EMPTY=$OUT/world_for_mapping.sdf; grep -v 'model://horse\|model://waste_\|model name="\(red\|green\|blue\)_box' $WORLD > $EMPTY
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-s -r $EMPTY" > $OUT/sim_slam.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
sleep 3
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true autostart:=true slam:=True \
  map:=$WS/maps/amr_map.yaml params_file:=$ALONE > $OUT/nav2_slam.log 2>&1 &
for i in $(seq 1 90); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && break; sleep 2; done
echo "bt_navigator: $(ros2 lifecycle get /bt_navigator 2>&1); amcl: $(ros2 node list | grep -c amcl); slam: $(ros2 node list | grep -c slam)"
python3 $WS/src/amr_demo/scripts/nav_goal_test.py --tag slam_tour --timeout 120 --goals="$GOALS" 2>&1
for k in 1 2 3; do ros2 run nav2_map_server map_saver_cli -f $MAPOUT --ros-args -p use_sim_time:=true -p save_map_timeout:=20.0 2>&1 | tail -2 | grep -q "saved successfully" && { echo "map saved (attempt $k)"; break; }; echo "map save attempt $k failed"; done
ls -la $MAPOUT.*
cleanup
echo SLAM_DONE
