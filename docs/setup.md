# Setup

The project targets **Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic**. It was developed in a Docker container on an Apple Silicon Mac.

## Option A: Ubuntu 24.04

1. Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) (`ros-jazzy-desktop`) and the build tools:

   ```bash
   sudo apt update
   sudo apt install ros-dev-tools
   ```

2. Clone the repository and install its dependencies:

   ```bash
   git clone https://github.com/Numb0x0/ros2-amr-simulation.git
   cd ros2-amr-simulation
   source /opt/ros/jazzy/setup.bash
   sudo rosdep init     # first time only
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. Install ONNX Runtime for the animal detector. ROS 2 Jazzy's OpenCV needs NumPy 1.x, so keep the version limit:

   ```bash
   pip install --user --break-system-packages onnxruntime "numpy<2"
   ```

   Without it everything else still works, and the detector logs an error.

4. Build:

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

## Option B: Docker (macOS, Windows or Linux)

This image has ROS 2 Jazzy and a desktop you open in the browser:

```bash
git clone https://github.com/Numb0x0/ros2-amr-simulation.git
cd ros2-amr-simulation
docker run -d --name ros2 -p 6080:80 --shm-size=512m \
  -v "$PWD":/home/ubuntu/ros2-amr-simulation tiryoh/ros2-desktop-vnc:jazzy
```

Open <http://localhost:6080>, start a terminal there, go to `~/ros2-amr-simulation`, and continue from the `source` line in step 2 above.

`docker stop ros2` keeps the container for next time. `docker rm ros2` deletes everything installed in it, but not the repository folder.

## Run the demo

Terminal 1:

```bash
source install/setup.bash
ros2 launch amr_demo demo.launch.py
```

Nodes start in stages over about a minute. Wait for `Mission executive ready` and `manipulation server ready`.

Terminal 2:

```bash
source install/setup.bash
ros2 run amr_demo robot_cli
```

| Launch option | Effect |
|---|---|
| `gui:=false` | No Gazebo window, runs faster |
| `use_rviz:=true` | RViz with the map and the floor coverage. Off by default, because it slows the simulation down |
| `x:=3 y:=0 yaw:=3.14` | Different start pose. Also run `python3 src/amr_demo/scripts/set_initial_pose.py 3 0 3.14` |

To see what the robot sees:

```bash
ros2 run rqt_image_view rqt_image_view /detector/debug_image   # colour detections
ros2 run rqt_image_view rqt_image_view /waste/debug_image      # small objects and their materials
ros2 run rqt_image_view rqt_image_view /safety/debug_image     # animal detections
```

**What is in the building:** Room A has a red box. Room B has red, green and blue. Room C has blue and Room F has green. Room D has two horses, and Room E has the delivery table. Waste lies in Room F (six items) and Room C (three items). The sorting station with four compartments stands at the east end of the corridor.

## Optional: webcam gestures

This runs on the computer that has the webcam, outside the container, with Python 3.9 to 3.12. **It has not been tested with a real camera yet.**

```bash
cd hri
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python3 hri_webcam.py
```

The robot side connects to `host.docker.internal:8765` by default. If ROS 2 runs directly on the same computer, launch the demo with `hri_host:=127.0.0.1`.

## Changing the building

Edit `src/amr_demo/scripts/gen_building_world.py` and run it. It rewrites `worlds/amr_building.sdf` and `config/rooms.yaml` together. If walls or furniture move, make a new SLAM map with `scripts/slam_map.sh` and check it with `scripts/map_check.py`: floor that is missing from the map can cost the robot its position. The waste items come from `scripts/gen_waste_models.py`.

## Troubleshooting

| Problem | Fix |
|---|---|
| Every goal is rejected by Nav2 | Nav2 did not start fully, which happens occasionally under load. Stop the launch and start it again |
| Gazebo behaves oddly or topics are duplicated | An old simulator is still running: `pkill -9 -f "gz sim"` |
| `numpy.core.multiarray failed to import` | A NumPy 2.x from pip is hiding the system version: `pip uninstall numpy --break-system-packages` |
| `package 'amr_demo' not found` | Run `source install/setup.bash` in that terminal |
| The workspace folder is not found | Set it explicitly: `export AMR_WS=/path/to/ros2-amr-simulation` |
