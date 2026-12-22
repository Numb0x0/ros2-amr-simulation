#!/usr/bin/env bash
# Launch the demo, drive to the pick pose, then dump the live TF chain and camera intrinsics.
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"
KEEP=1 bash $WS/src/amr_demo/scripts/demo_test.sh 'Pick the red box from Room A and place it on the table in Room E' > $OUT/tf_diag_demo.log 2>&1
source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash
for pair in "map base_footprint" "map base_link" "base_link camera_optical_frame" "map camera_optical_frame"; do
  echo "== $pair"; timeout 4 ros2 run tf2_ros tf2_echo $pair 2>&1 | grep -m2 -E "Translation|Rotation"
done
echo "== camera_info"; timeout 5 ros2 topic echo /camera/camera_info --once --field k 2>&1 | head -12
echo "== who publishes /tf"; ros2 topic info /tf --verbose 2>&1 | grep -E "Node name|Publisher count"
echo "== raw /tf sample"; timeout 4 ros2 topic echo /tf --once 2>&1 | grep -E "frame_id|z:" | head -8
echo "== truth"; gz model -m amr -p | tail -2
pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f mission_executive; pkill -9 -f red_object_detector; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher
echo TFDIAG_DONE
