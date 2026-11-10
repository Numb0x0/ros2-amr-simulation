# AI-powered autonomous mobile manipulator (ROS 2 Jazzy + Gazebo Harmonic)

A mecanum-wheel robot with a 6-DOF arm (from the Fusion 360 CAD) that takes plain-English
commands in a terminal and carries them out in a six-room building:

    robot> go to Room B, pick up the green object and deliver it to Room F
    robot> go to Room D and inspect for animals
    robot> stop

It understands the command, drives to the room (Nav2), finds the object of the requested
colour with the wrist RGB-D camera, grasps it with a force-controlled gripper that measures
its own grip force, carries it, puts it down in the destination room and confirms with the
camera. It refuses or reports instead of guessing.

Branch `feature/intelligent-robot` (tag `pre-intelligent-upgrade` = the 2 Nov expo state;
that README is kept as `docs/README_2026-11-02_expo.md`).

| Document | Contents |
|---|---|
| `docs/TEST_REPORT.md` | The ten required tests: expected, actual, evidence, what failed and why |
| `docs/ARCHITECTURE.md` | Diagram, the twelve modules, design decisions, findings |
| `docs/INTERFACES.md` | Every topic, service, action; the client API for a future app |
| `docs/HARDWARE.md` + `docs/hardware/wiring_diagram.svg` | Component list with prices, wiring, ESP32 pin map |
| `docs/ROADMAP.md` | Chat box / voice application plan |
| `docs/LIMITATIONS.md` | What is not done or not verified |
| `docs/CHANGELOG_2026-11-10.md` | Commands run, dependencies installed, files changed |

## Run it (fresh terminals)

Terminal A (Mac): start the container, then open http://localhost:6080 for the desktop.

    docker start ros2

Terminal B (inside the container): build and launch everything.

    cd ~/ayush_workspace
    source /opt/ros/jazzy/setup.bash
    pkill -9 -f "gz sim"
    colcon build --symlink-install --packages-select amr_interfaces amr_demo amr_moveit_config
    source install/setup.bash
    ros2 launch amr_demo demo.launch.py
    # wait about 60 s for "Mission executive ready" and "manipulation server ready"

Options: `gui:=false` (no Gazebo window, faster), `use_rviz:=false`, `x:= y:= yaw:=` start pose
(then also `python3 src/amr_demo/scripts/set_initial_pose.py X Y YAW`).

Terminal C (inside the container): talk to the robot.

    source ~/ayush_workspace/install/setup.bash
    ros2 run amr_demo robot_cli

    robot> go to Room A
    robot> find the red object in Room B
    robot> pick up the green object from Room B and deliver it to Room E
    robot> go to Room D and inspect for animals
    robot> tell me your current location
    robot> show me what your camera sees
    robot> stop                      (emergency stop; "resume" releases it)
    robot> return to the home position

While a mission runs you can keep typing: stop / resume / status / camera are answered at
once, anything else is queued. One command per run: `ros2 run amr_demo robot_cli "go to room c"`.

See what the robot sees: `ros2 run rqt_image_view rqt_image_view /detector/debug_image`
(colour detections) or `/safety/debug_image` (animal detections); in RViz add an Image display.

Terminal D (Mac, optional): gestures and face with your webcam.

    cd ~/ayush_workspace/hri
    python3 -m venv .venv && source .venv/bin/activate && pip install -r requirements.txt
    python3 hri_webcam.py --enroll Ayush     # once: saves 30 face samples locally
    python3 hri_webcam.py --speak

Fist = emergency stop, open palm = hold, victory = acknowledge, waving palm = greeting,
index-finger circle = rotate in place. The container connects to the Mac by itself
(`host.docker.internal:8765`). **This Mac-side program has not been run yet** (see the test report).

## What is where

| Package / folder | Contents |
|---|---|
| `src/amr_demo` | Robot model (`urdf/amr_cad.urdf.xacro`), world generator and world, Nav2 config, launch files, all nodes, test scripts, `test_results/`, `models/yolov8n.onnx`, `gz_models/horse` |
| `src/amr_moveit_config` | MoveIt 2 configuration for the arm |
| `src/amr_interfaces` | `ExecuteTask.action`, `PickObject`, `PlaceObject`, `SetArmPose`, `GripperCommand` services |
| `hri/` | Desktop-webcam program (macOS) and gesture logic with unit tests |
| `maps/` | SLAM map of the building |
| `docs/` | Documentation listed above |

The world is generated: edit `src/amr_demo/scripts/gen_building_world.py` (rooms, objects,
animals) and run it; it rewrites `worlds/amr_building.sdf` and `config/rooms.yaml`.

Objects in the world: Room A red; Room B red, green and blue; Room C blue; Room F green.
Room D holds two horses (the animal-detection room). Room E has the low table; the other
rooms have a floor drop zone.

## Tests

    python3 src/amr_demo/scripts/test_task_parser.py            # 39 command-parsing cases
    python3 hri/test_gesture_logic.py                           # 14 gesture-logic cases
    bash src/amr_demo/scripts/manip_test.sh                     # grasp + force test, no Nav2
    bash src/amr_demo/scripts/demo_test.sh "<command>" ["<command>" ...]   # end to end
    bash src/amr_demo/scripts/estop_hri_test.sh                 # gestures (simulated events), e-stop, CLI

Each end-to-end script prints Gazebo ground truth before and after, so a reported success
can be checked against where the objects really are.
