#!/usr/bin/env bash
# Build, launch the sim with a world, run ground-truth drive verification, save the
# Gazebo-consumed SDF, then shut everything down.  Usage: verify_drive.sh <tag> [world.sdf]
WS=${AMR_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)}; OUT=${AMR_OUT:-$WS/test_output}; mkdir -p "$OUT"; TAG=${1:-run}
WORLD=${2:-$WS/src/amr_demo/worlds/amr_world.sdf}
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install --packages-select amr_demo > $OUT/build_$TAG.log 2>&1 \
  || { echo BUILD FAILED; tail -20 $OUT/build_$TAG.log; exit 1; }
source $WS/install/setup.bash
xacro $WS/src/amr_demo/urdf/amr.urdf.xacro > /tmp/amr_$TAG.urdf && gz sdf -p /tmp/amr_$TAG.urdf > $OUT/amr_$TAG.sdf 2>&1
pkill -9 -f "gz sim"; pkill -9 -f rviz2; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher; sleep 2
ros2 launch amr_demo gazebo.launch.py gz_args:="-r $WORLD" > $OUT/sim_$TAG.log 2>&1 &
for i in $(seq 1 60); do timeout 3 ros2 topic echo /odom --once > /dev/null 2>&1 && break; sleep 1; done
pkill -f rviz2; sleep 3
echo "processes: gz=$(ps aux | grep -c '[g]z sim')"
python3 $WS/src/amr_demo/scripts/verify_drive.py --tag $TAG 2>&1 | tee $OUT/drive_$TAG.txt
pkill -9 -f "ros2 launch amr_demo"; pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f robot_state_publisher
echo VERIFY_DONE
