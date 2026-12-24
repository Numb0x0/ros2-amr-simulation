# Autonomous Mobile Manipulator for Waste Collection and Segregation

**A mecanum-wheel robot with a 6-DOF arm that takes a plain-English command, drives to a room, finds an object with its wrist camera, picks it up with a force-controlled gripper and delivers it. Built in ROS 2 Jazzy and Gazebo Harmonic.**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113) ![MoveIt 2](https://img.shields.io/badge/MoveIt-2-1f6feb) ![Nav2](https://img.shields.io/badge/Nav2-MPPI-2ea44f) ![Python](https://img.shields.io/badge/Python-3.12-3776AB) ![License](https://img.shields.io/badge/software-Apache--2.0-lightgrey)

![Pick-and-place run in Gazebo, 12x speed](docs/media/demo_pick_and_place_12x.gif)

*Screen recording of a simulation run (2 Nov 2026), played at 12x: "Pick the red box from Room A and place it on the table in Room E". [Real-time video](docs/media/demo_pick_and_place.mp4).*

> **Project stage: simulation.** Navigation, manipulation, colour-based perception and command handling work in Gazebo. Waste classification, the on-board sorting compartments and the physical robot are **not built yet**. Coloured boxes stand in for sorted waste items. See [Project status](#project-status).

## Problem and motivation

Mixed waste is hard to recycle, and separating it by hand is slow, unpleasant and unsafe. Most automatic sorters are fixed: the waste has to be brought to them. This project works towards a robot that goes to the waste instead. It should find an item in a building, pick it up, and put it in the right compartment or drop-off point.

That task needs four things to work together: navigation, perception, manipulation and task planning. We built and tested that chain first, in simulation, before spending money on hardware or training a waste classifier.

**Objectives**

1. Navigate a multi-room building autonomously with an omnidirectional base.
2. Find a requested object with an on-board camera, without being told its position.
3. Grasp it with a measured, limited grip force, then carry and place it.
4. Run the whole job from one natural-language command, and report failures honestly.
5. Design the matching hardware: chassis, arm, electronics and wiring.
6. *Next:* classify waste by type and sort it into compartments on the robot.

## Project status

| Area | Implemented and tested in simulation | In progress | Planned |
|---|---|---|---|
| **Mobile base** | Mecanum drive with real strafing, SLAM map of a six-room building, Nav2 room-to-room navigation | Nav2 collision monitor (disabled, cause not isolated) | Real motor control with wheel encoders and IMU |
| **Arm and gripper** | MoveIt 2 planning, top-down pick and place, 5 N force-controlled grasp | Carrying by friction alone (5 of 6 carries succeeded) | Physical arm |
| **Perception** | Red, green and blue object detection with 3D position; map of the floor already seen, with next-best-view search; animal detection (YOLOv8n, tested on horses only) | | **Waste-type classifier** (for example plastic, paper, metal, organic) |
| **Task layer** | Rule-based English commands, mission state machine, emergency stop, terminal interface | Webcam gestures and face greeting: code written, never run with a real camera | Voice input, multi-object missions |
| **Segregation** | Delivery by colour to a chosen room or table | | **Compartments on the robot and type-to-compartment sorting** |
| **Hardware** | CAD of chassis and arm, drawings, component list, pin-level wiring diagram | | Fabrication, assembly and bring-up |

## Results

All results are from Gazebo. End positions were checked against the simulator's ground truth, not only against what the robot reported. Logs are in [`src/amr_demo/test_results/`](src/amr_demo/test_results).

| Test | Result |
|---|---|
| Room-to-room tour while building the SLAM map | 17 / 17 goals reached |
| Pick and deliver by colour: B→E, C→A, F→D, B→F | 4 / 4 delivered, 183 to 260 s each |
| Find a box hidden behind cabinets, in floor that is missing from the map | Found, grasped on the first attempt, delivered |
| Search without a room name: "Bring the red box to Room E" | Room B searched completely, box found in Room A, delivered |
| Share of a room's floor the robot says it has seen, against the simulator's truth | 96 to 99% claimed, 97 to 99% true, in three rooms |
| Choose the requested colour among red, green and blue in one room | Correct object taken, others untouched |
| Grip force at a 5.0 N target | 4.88 to 4.99 N per finger, limit 6 N |
| MoveIt arm motion sequence | 13 / 13 steps, within 2 mm |
| Animal inspection, two horses in Room D | Both reported (confidence 0.89 and 0.75); robot stayed in the doorway |
| Emergency stop during navigation (simulated gesture event) | Base stopped, mission aborted, next command refused until "resume" |

![Floor coverage: the robot looks behind the cabinets of Room C](docs/media/floor_coverage.png)

*Left: floor the robot knows it has seen after "Explore Room C". Right: the same search strategy against fixed viewpoints. Method: [docs/architecture.md](docs/architecture.md#searching-what-was-seen-what-is-left-where-to-look-next).*

These are single runs per case, not a measured success rate. Failures and limits are listed in [docs/testing.md](docs/testing.md).

## System architecture

```mermaid
flowchart LR
    subgraph IN["Commands"]
        CLI["robot_cli<br/>typed English"]
        HRI["hri_bridge<br/>webcam gestures (camera part untested)"]
    end
    subgraph SENS["Sensors (Gazebo)"]
        RGBD["Wrist RGB-D camera"]
        LIDAR["2D lidar"]
    end
    subgraph PERC["Perception"]
        COL["colour_object_detector<br/>HSV + depth"]
        HAZ["hazard_detector<br/>YOLOv8n"]
    end
    subgraph TASK["Task layer"]
        PARSE["task_parser"] --> EXEC["mission_executive<br/>state machine"]
    end
    subgraph SKILL["Motion"]
        NAV["Nav2<br/>AMCL + MPPI"]
        MAN["manipulation_server<br/>+ MoveIt 2"]
        GRIP["gripper_force_controller"]
        MAN --> GRIP
    end
    subgraph ACT["Actuators (Gazebo)"]
        BASE["Mecanum base"]
        ARM["6-DOF arm"]
        FING["Gripper with<br/>contact sensors"]
    end

    CLI --> PARSE
    HRI -->|emergency stop| EXEC
    RGBD --> COL --> EXEC
    RGBD --> HAZ --> EXEC
    LIDAR --> NAV
    LIDAR -->|table edge| EXEC
    EXEC -->|room goals| NAV --> BASE
    EXEC -->|pick, place| MAN --> ARM
    GRIP <-->|force| FING
```

The colour detector also feeds `manipulation_server` directly for the final grasp correction, and the executive drives the base itself for short alignment moves.

**What happens in one mission**

1. `task_parser` turns the sentence into a structured task. If the colour or destination is unclear, it asks instead of guessing.
2. Nav2 drives to the source room, going through the doorways. If no room was named, it searches the rooms one by one.
3. The robot keeps a map of the floor its camera has seen and always moves to the view that shows the most new floor per second, until the colour detector reports the object's 3D position.
4. The base lines up. The arm moves above the object, corrects its aim from the camera, descends, and closes until the finger pads measure 5 N.
5. The robot lifts 3 cm and checks the grip before driving off.
6. It delivers to a table, aligned by fitting the table edge in the lidar scan, or to a floor drop zone.
7. It backs away and looks again to confirm the object is where it was put.

More detail: [architecture](docs/architecture.md), [software modules](docs/software.md), [ROS 2 interfaces](docs/interfaces.md).

## Hardware design

![CAD renders: robot with arm, chassis, exploded chassis](docs/media/cad_robot.png)

*Fusion 360 CAD renders, not photographs. Nothing has been fabricated yet.*

| Subsystem | Selected component | Purpose |
|---|---|---|
| Computer | NVIDIA Jetson Orin Nano 8 GB | Navigation, arm planning, vision |
| Low-level controller | ESP32-WROOM-32 | Wheel speed control, encoders, IMU, force pads |
| Drive | 4 × JGB37-520 12 V encoder gear motors, 97 mm mecanum wheels, 2 × Cytron MDD10A | Omnidirectional motion |
| Lidar | Slamtec RPLIDAR A1M8 | Mapping, localisation, obstacle avoidance |
| Camera | Intel RealSense D435i on the wrist | Colour and depth |
| Arm | 6 joints plus a parallel gripper | Pick and place |
| Grip sensing | 2 × FSR 402 through an ADS1115 | Finger force |
| Safety | E-stop button and 40 A relay | Cuts motor and servo power |

These parts are selected, not integrated. The full component list, power budget, ESP32 pin map and wiring diagrams are in [docs/hardware.md](docs/hardware.md), and the CAD files are in [`cad/`](cad).

## Technology stack

| Area | Used in this repository |
|---|---|
| Middleware | ROS 2 Jazzy, ros2_control, TF2 |
| Navigation | Nav2 (AMCL omni model, NavFn planner, rotation shim + MPPI controller), slam_toolbox |
| Manipulation | MoveIt 2 (OMPL RRTConnect, KDL kinematics) |
| Simulation | Gazebo Harmonic, ros_gz_bridge, gz_ros2_control, RViz |
| Computer vision | OpenCV (HSV and depth), YOLOv8n pretrained on COCO, run with ONNX Runtime |
| Human interaction | MediaPipe Hands and face detection, OpenCV LBPH |
| Languages | Python for all nodes, Xacro/URDF, SDF, Bash |
| Design | Autodesk Fusion 360 (STEP, DXF, drawings) |
| Tools | Docker, colcon, Git |

No model was trained in this project. The animal detector uses published pretrained weights.

## Repository structure

```text
.
├── src/
│   ├── amr_demo/            Main package: nodes, robot model, world, launch, tests
│   │   ├── amr_demo/        ROS 2 nodes (Python)
│   │   ├── config/          Nav2, ros2_control and room definitions
│   │   ├── launch/          demo.launch.py (everything), gazebo.launch.py (simulator only)
│   │   ├── urdf/ meshes/    Robot model generated from the CAD
│   │   ├── worlds/          Six-room building and the first test arena
│   │   ├── scripts/         Test runners, world generator, CAD-to-URDF converter
│   │   └── test_results/    Logs of the recorded test runs
│   ├── amr_interfaces/      Custom action and services
│   └── amr_moveit_config/   MoveIt 2 configuration of the arm
├── hri/                     Webcam gesture and face program (runs outside ROS)
├── maps/                    SLAM maps
├── cad/                     Fusion 360 sources, STEP, DXF, drawings, parts lists
└── docs/                    Architecture, software, hardware, setup, interfaces, testing
```

## Quick start

You need Ubuntu 24.04 with ROS 2 Jazzy, or Docker. Full instructions, including the Docker route on macOS, are in [docs/setup.md](docs/setup.md).

```bash
git clone https://github.com/Numb0x0/ros2-amr-simulation.git
cd ros2-amr-simulation
source /opt/ros/jazzy/setup.bash

sudo apt update
rosdep install --from-paths src --ignore-src -r -y
pip install --user --break-system-packages onnxruntime "numpy<2"   # animal detector only

colcon build --symlink-install
source install/setup.bash
ros2 launch amr_demo demo.launch.py
```

Wait about a minute for `Mission executive ready` and `manipulation server ready`. Then, in a second terminal:

```bash
cd ros2-amr-simulation && source install/setup.bash
ros2 run amr_demo robot_cli
```

```text
robot> pick up the green object from Room B and deliver it to Room F
robot> bring the red box to Room E
robot> explore Room C
robot> what is left to cover?
robot> go to Room D and inspect for animals
robot> where are you
robot> stop
robot> resume
```

Tests that need no simulator:

```bash
python3 src/amr_demo/test/test_task_parser.py      # 49 command-parsing cases (needs pytest)
python3 src/amr_demo/test/test_floor_coverage.py   # 8 tests of the search planner in a small simulated room
python3 hri/test_gesture_logic.py                  # 14 gesture-logic cases
```

## Engineering problems worth reading about

- **The robot reported strafing but did not strafe.** Odometry said 0.73 m sideways while the true motion was 0.00 m. Comparing with the simulator's ground truth exposed the wheel friction model as the cause.
- **The robot drove diagonally.** The controller was allowed 0.71 m/s at 45° but only 0.50 m/s straight ahead, so it chose diagonal. The angle between heading and motion went from 35° to 0°.
- **Odometry missed 7% of every turn.** The error was constant, so it was geometry: simulated wheels gripped at their inner edge. The prediction matched the measurement at four contact widths.
- **The robot could not say what it had not looked at.** It now measures the floor it has seen, plans its next view from that, and reports what is left. An independent check against the simulator agrees to within 2 percentage points in three rooms.
- **The lidar saw the robot's own chassis.** Six standoffs sit in the scan plane. The robot could not leave its start point, and SLAM maps came out rotated. Ignoring returns below 0.45 m took the same kind of tour to 17/17 goals.
- **Grasp corrections overshot.** Camera images were being combined with arm poses that were seconds old, because TF updates queued behind image processing. A multi-threaded executor fixed it.

The causes, evidence and fixes are in [docs/architecture.md](docs/architecture.md#engineering-findings).

## Future scope

1. Collect a waste-image dataset, train a classifier for a few waste types, and publish its result on the existing detector interface.
2. Add compartments to the robot model, and place items by type.
3. Remove the simulator grasp lock: better finger pads or shape, so friction alone holds reliably.
4. Add a forward camera and re-enable the collision monitor for safety while driving.
5. Build the hardware in the staged order in [docs/hardware.md](docs/hardware.md#build-order).
6. Autonomous collection rounds without a command for each item. Exploring a room and listing its objects already works.

## Team and acknowledgements

This is a collaborative Project Based Learning (PBL) project by a student team at Manipal University Jaipur, carried out under faculty guidance.

**AI-assisted development.** We used Claude (Anthropic) as a development assistant for brainstorming, architecture discussions, programming, CAD scripting, debugging and documentation. Its part was substantial: much of the code from 30 October 2026 onwards was written with it. The student team is responsible for understanding, reviewing, integrating, testing and validating the project.

Built on ROS 2, Nav2, MoveIt 2, slam_toolbox, Gazebo, OpenCV, MediaPipe and Ultralytics YOLOv8.

## Licence

The software (`src/`, `hri/`) is under the [Apache License 2.0](LICENSE). Two bundled files have their own terms: the YOLOv8n weights (AGPL-3.0) and the horse model (CC BY 4.0). See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). No licence has been chosen yet for the files in `cad/`, so please ask before reusing them.
