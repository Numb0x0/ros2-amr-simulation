#!/usr/bin/env bash
# Lidar + slam_toolbox sanity check on the CAD robot (server-only Gazebo).
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"
export PYTHONUNBUFFERED=1
source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash
cleanup() { pkill -9 -f "ros2 launch"; pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; pkill -9 -f spawner; pkill -9 -f slam_toolbox; sleep 2; }
cleanup; ros2 daemon stop > /dev/null 2>&1
ros2 launch amr_demo gazebo.launch.py use_rviz:=false gz_args:="-s -r $WS/src/amr_demo/worlds/amr_building.sdf" > $OUT/sim_check.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
echo "== gz lidar topics: $(gz topic -l | grep -i scan | tr '\n' ' ')"
echo "== /scan (ROS) once:"; timeout 8 ros2 topic echo /scan --once --no-daemon 2>&1 | grep -E "frame_id|range_min|range_max|angle_increment" | head -5
timeout 8 python3 - <<'PY'
import math, rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = Node('scan_probe'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
while not got: rclpy.spin_once(n, timeout_sec=0.5)
m = got[0]; r = m.ranges
fin = [x for x in r if math.isfinite(x)]
print(f'scan: n={len(r)} finite={len(fin)} -inf={sum(1 for x in r if x == -math.inf)} +inf={sum(1 for x in r if x == math.inf)} '
      f'nan={sum(1 for x in r if math.isnan(x))} min={min(fin):.3f} range_min={m.range_min} range_max={m.range_max}')
PY
ros2 launch slam_toolbox online_sync_launch.py use_sim_time:=true > $OUT/slam_check.log 2>&1 &
sleep 25
echo "== slam_toolbox log:"; grep -vE "^\s*$" $OUT/slam_check.log | sed -E 's/\[[0-9]{10}\.[0-9]+\]//' | cut -c1-200 | tail -8
echo "== map->odom: $(timeout 6 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -m1 -E 'Translation|Invalid|does not exist')"
cleanup
echo SENSOR_CHECK_DONE
