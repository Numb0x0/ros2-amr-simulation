#!/usr/bin/env bash
# Validate the CAD robot: URDF structure, compiled SDF, spawn physics, controllers, sensors,
# drive kinematics vs ground truth, and an arm trajectory.  Usage: cad_spawn_test.sh [world]
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; T=cadtest
WORLD=${1:-$WS/src/amr_demo/worlds/amr_world.sdf}
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_interfaces amr_demo > $OUT/build_$T.log 2>&1 \
  || { echo BUILD FAILED; tail -30 $OUT/build_$T.log; exit 1; }
source $WS/install/setup.bash
X=$WS/install/amr_demo/share/amr_demo/urdf/amr_cad.urdf.xacro
xacro $X > /tmp/amr_cad.urdf || { echo XACRO FAILED; exit 1; }
echo "== check_urdf"; check_urdf /tmp/amr_cad.urdf | head -8
gz sdf -p /tmp/amr_cad.urdf > $OUT/amr_cad.sdf 2>$OUT/amr_cad_sdf.err; echo "sdf lines: $(wc -l < $OUT/amr_cad.sdf)  errors: $(grep -ci error $OUT/amr_cad_sdf.err)"
grep -o "fdir1[^<]*<" $OUT/amr_cad.sdf | head -4
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f rviz2; pkill -9 -f spawner; sleep 2; }
cleanup
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-r $WORLD" > $OUT/sim_$T.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
sleep 12
echo "== truth pose after settling: $(gz model -m amr -p | tail -2 | tr -s ' ' | tr '\n' ' ')"
echo "== controllers"; timeout 10 ros2 control list_controllers 2>&1 | head -5
echo "== joint_states"; timeout 5 ros2 topic echo /joint_states --once --field name 2>&1 | head -12
echo "== tf base_footprint->tcp"; timeout 4 ros2 run tf2_ros tf2_echo base_footprint tcp 2>&1 | grep -m1 Translation
echo "== tf base_footprint->laser_frame"; timeout 4 ros2 run tf2_ros tf2_echo base_footprint laser_frame 2>&1 | grep -m1 Translation
echo "== scan"; timeout 6 ros2 topic hz /scan --window 10 2>&1 | grep -m1 average
python3 - <<'PY'
import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
rclpy.init(); n=Node('scanprobe'); got=[]
n.create_subscription(LaserScan,'/scan',got.append,1)
while not got: rclpy.spin_once(n,timeout_sec=0.5)
s=got[0]; r=[x for x in s.ranges if math.isfinite(x)]
near=[(round(math.degrees(s.angle_min+i*s.angle_increment)),round(x,3)) for i,x in enumerate(s.ranges) if math.isfinite(x) and x<0.45]
print('frame',s.header.frame_id,'valid',len(r),'/',len(s.ranges),'min',round(min(r),3),'self-hits <0.45 m (deg,m):',near[:20])
PY
echo "== camera"; timeout 6 ros2 topic hz /camera/image --window 5 2>&1 | grep -m1 average
echo "== arm trajectory test (J2 +0.6, J3 +0.8, J4 +0.6 over 4 s)"
timeout 20 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [arm_joint1, arm_joint2, arm_joint3, arm_joint4, arm_joint5, arm_joint6], points: [{positions: [0.0, 0.6, 0.8, 0.6, 0.0, 0.0], time_from_start: {sec: 4}}]}}" 2>&1 | grep -E "status|error_code|Goal"
sleep 1; timeout 5 ros2 topic echo /joint_states --once 2>&1 | grep -A10 "^position" | head -10
echo "== tf base_footprint->tcp after move"; timeout 4 ros2 run tf2_ros tf2_echo base_footprint tcp 2>&1 | grep -m1 Translation
echo "== gripper open 70 mm"; ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.015, 0.015]}" > /dev/null 2>&1; sleep 3
timeout 5 ros2 topic echo /joint_states --once 2>&1 | grep -A10 "^position" | head -10
echo "== drive verification (ground truth vs odom)"
python3 $WS/src/amr_demo/scripts/verify_drive.py --tag $T 2>&1
cleanup
echo CADTEST_DONE
