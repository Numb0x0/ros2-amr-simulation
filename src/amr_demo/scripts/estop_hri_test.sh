#!/usr/bin/env bash
# Integration test: simulated webcam events (same TCP protocol as hri/hri_webcam.py),
# fist = emergency stop in the middle of a navigation, refusal while stopped, resume,
# then a full natural-language mission and "return home", all through robot_cli.
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
pkill -f fake_hri_events; rm -f /tmp/hri_go
export HRI_TRIGGER=/tmp/hri_go
python3 $WS/src/amr_demo/scripts/fake_hri_events.py 2:face:recognized:Operator 5:wave 8:victory 11:circle_ccw 34:fist > $OUT/hri_events.log 2>&1 &
KEEP=1 HRI_HOST=127.0.0.1 bash $WS/src/amr_demo/scripts/demo_test.sh
source $WS/install/setup.bash
cli() { echo "=================== CLI: $1"; timeout ${2:-600} ros2 run amr_demo robot_cli "$1"; }
yaw() { gz model -m amr -p | tail -1 | awk '{print $3}' | tr -d ']'; }
echo "robot yaw before the circle gesture: $(yaw)"
touch /tmp/hri_go
sleep 17
echo "robot yaw after the circle gesture:  $(yaw)   (0.4 rad/s for 3 s expected: about +1.2 rad)"
cli "Go to Room C" &
sleep 22
echo "--- robot speed 4 s after the fist gesture (odom twist):"
timeout 5 ros2 topic echo /odom --once --field twist.twist 2>/dev/null | tr '\n' ' '; echo
wait
cli "Go to Room A"
cli "resume"
cli "Go to Room C, find the blue object, pick it up and bring it to Room A."
cli "Return to the home position."
echo "truth at the end:"; python3 $WS/src/amr_demo/scripts/truth.py
echo "--- simulated webcam events and the robot's replies"; cat $OUT/hri_events.log
pkill -f fake_hri_events
pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f component_container; pkill -9 -f nav2; pkill -9 -f amcl; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f mission_executive; pkill -9 -f move_group; pkill -9 -f manipulation_server; pkill -9 -f colour_object_detector; pkill -9 -f hazard_detector; pkill -9 -f hri_bridge; pkill -9 -f gripper_force_controller; pkill -9 -f spawner; pkill -9 -f opennav
echo ESTOP_HRI_TEST_DONE
