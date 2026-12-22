#!/usr/bin/env bash
# Build a SLAM map of a world: sim + Nav2 in SLAM mode (slam_toolbox instead of AMCL),
# Nav2 tours a list of waypoints on the growing map, then the map is saved.
# Usage: slam_map.sh <world.sdf> <map_out_basename> "<x,y,yaw;...>" [params.yaml]
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; WORLD=$1; MAPOUT=$2; GOALS=$3
PARAMS=${4:-$WS/src/amr_demo/config/nav2_params.yaml}
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f slam_toolbox; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; sleep 2; }
cleanup
ros2 daemon stop > /dev/null 2>&1
echo "params: $PARAMS"
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-s -r $WORLD" > $OUT/sim_slam.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
sleep 3
echo "spawn truth pose: $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ')"
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true autostart:=true slam:=True \
  map:=$WS/maps/amr_map.yaml params_file:=$PARAMS > $OUT/nav2_slam.log 2>&1 &
for i in $(seq 1 90); do ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && break; sleep 2; done
echo "bt_navigator: $(ros2 lifecycle get /bt_navigator 2>&1); amcl: $(ros2 node list | grep -c amcl); slam: $(ros2 node list | grep -c slam)"
python3 $WS/src/amr_demo/scripts/nav_goal_test.py --tag slam_tour --timeout 120 --goals="$GOALS" 2>&1
for k in 1 2 3; do ros2 run nav2_map_server map_saver_cli -f $MAPOUT --ros-args -p use_sim_time:=true -p save_map_timeout:=20.0 2>&1 | tail -2 | grep -q "saved successfully" && { echo "map saved (attempt $k)"; break; }; echo "map save attempt $k failed"; done
ls -la $MAPOUT.*
cleanup
echo SLAM_DONE
