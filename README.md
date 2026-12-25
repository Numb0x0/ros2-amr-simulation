# Autonomous Mobile Manipulator for Waste Collection and Segregation

**A mecanum-wheel robot with a 6-DOF arm that takes a plain-English command, drives to a room, finds small waste with its wrist camera, names the material with a neural network, picks it up with a force-controlled gripper and drops it into the right compartment. Built in ROS 2 Jazzy and Gazebo Harmonic.**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113) ![MoveIt 2](https://img.shields.io/badge/MoveIt-2-1f6feb) ![Nav2](https://img.shields.io/badge/Nav2-MPPI-2ea44f) ![Python](https://img.shields.io/badge/Python-3.12-3776AB) ![License](https://img.shields.io/badge/software-Apache--2.0-lightgrey)

![Pick-and-place run in Gazebo, 12x speed](docs/media/demo_pick_and_place_12x.gif)

*Screen recording of a simulation run (2 Nov 2026), played at 12x: "Pick the red box from Room A and place it on the table in Room E". [Real-time video](docs/media/demo_pick_and_place.mp4).*

> **Project stage: simulation.** Navigation, search, waste classification, manipulation and sorting work in Gazebo, with small rigid items of our own design. The network was also trained and tested on real photos of waste, but the robot itself has **not been built yet**. See [Project status](#project-status).

## Problem and motivation

Mixed waste is hard to recycle, and separating it by hand is slow, unpleasant and unsafe. Most automatic sorters are fixed: the waste has to be brought to them. This project works towards a robot that goes to the waste instead. It should find an item in a building, pick it up, and put it in the right compartment or drop-off point.

That task needs four things to work together: navigation, perception, manipulation and task planning. We build and test that chain in simulation first, before spending money on hardware.

**Objectives**

1. Navigate a multi-room building autonomously with an omnidirectional base.
2. Find a requested object with an on-board camera, without being told its position.
3. Grasp it with a measured, limited grip force, then carry and place it.
4. Run the whole job from one natural-language command, and report failures honestly.
5. Design the matching hardware: chassis, arm, electronics and wiring.
6. Classify waste by material and sort it: paper, plastic, metal and glass.

## Project status

| Area | Implemented and tested in simulation | In progress | Planned |
|---|---|---|---|
| **Mobile base** | Mecanum drive with real strafing, SLAM map of a six-room building, Nav2 room-to-room navigation | Nav2 collision monitor (disabled, cause not isolated) | Real motor control with wheel encoders and IMU |
| **Arm and gripper** | MoveIt 2 planning, top-down pick and place, 5 N force-controlled grasp | Carrying by friction alone (5 of 6 carries succeeded) | Physical arm |
| **Perception** | Red, green and blue object detection with 3D position; map of the floor already seen, with next-best-view search; small waste found by depth and named by a network we trained (92.9% on real photos, 98.3% on simulated items); animal detection (YOLOv8n, tested on horses only) | Photos from the robot's own camera, of local and dirty waste | Wet waste |
| **Task layer** | Rule-based English commands, mission state machine, emergency stop, terminal interface | Webcam gestures and face greeting: code written, never run with a real camera | Voice input, multi-object missions |
| **Segregation** | Sorting station with four compartments, docking by lidar, check by camera | Clear bottles (real depth cameras see them badly) | Larger, soft and crushed items |
| **Hardware** | CAD of chassis and arm, drawings, component list, pin-level wiring diagram | | Fabrication, assembly and bring-up |

## Results

All results are from Gazebo. End positions were checked against the simulator's ground truth, not only against what the robot reported. Logs are in [`src/amr_demo/test_results/`](src/amr_demo/test_results).

| Test | Result |
|---|---|
| **Sort the waste in Room F** (6 items and a coloured box) | 6 / 6 in the right compartment in three runs, each grasped on the first attempt. The box was left alone. Two earlier runs stopped half-way, see [docs/testing.md](docs/testing.md#sorting-waste-24-and-25-december-2026) |
| **Sort the waste in Room C** (3 items and a coloured box) | 3 / 3 in the right compartment in two runs, each grasped on the first attempt. The box was left alone |
| Two items side by side, 1.5 cm apart (Room C, 4 items) | 4 / 4 right. The hand turned by 90° to have room, then came back for the neighbour |
| Material network on pictures it had never seen | 92.9% of 364 real photos, 98.3% of 519 pictures of simulated items |
| Small objects found by depth | All 1,311 items up to 2.4 m away, none reported where there was none |
| Tour of all rooms while building the map | 52 / 52 goals reached |
| Pick and deliver by colour: B→E, C→A, F→D, B→F | 4 / 4 delivered, 183 to 260 s each |
| Find a box hidden behind cabinets, in floor that was missing from the map | Found, grasped on the first attempt, delivered |
| Search without a room name: "Bring the red box to Room E" | Room B searched completely, box found in Room A, delivered |
| Share of a room's floor the robot says it has seen, against the simulator's truth | 96 to 99% claimed, 97 to 99% true, in three rooms |
| Choose the requested colour among red, green and blue in one room | Correct object taken, others untouched |
| Grip force at a 5.0 N target | 4.88 to 4.99 N per finger, limit 6 N |
| MoveIt arm motion sequence | 13 / 13 steps, within 2 mm |
| Animal inspection, two horses in Room D | Both reported (confidence 0.89 and 0.75); robot stayed in the doorway |
| Emergency stop during navigation (simulated gesture event) | Base stopped, mission aborted, next command refused until "resume" |
| Emergency stop while the arm moves | At rest within 1° of joint movement, refused until "resume" |
| A post beside the item to pick up | On one side: the hand turns and takes the item. On both sides: left alone, nothing touched |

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
        WAS["waste_detector<br/>depth + EfficientNet-Lite0"]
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
    RGBD --> WAS --> EXEC
    RGBD --> HAZ --> EXEC
    LIDAR --> NAV
    LIDAR -->|table edge| EXEC
    EXEC -->|room goals| NAV --> BASE
    EXEC -->|pick, place| MAN --> ARM
    GRIP <-->|force| FING
```

The colour and waste detectors also feed `manipulation_server` directly for the final grasp correction, and the executive drives the base itself for short alignment moves.

**What happens in "Sort the waste in Room F"**

1. The robot drives to the room and looks at all of its floor. Every small thing that rises above the floor is noted, whatever it is.
2. It drives to the nearest one, holds the camera 20 cm above it and asks the network: paper, plastic, metal, glass, or something else? If it is less than 80% sure, it looks from another side.
3. Unsure, unknown, or possibly an animal: it leaves the thing alone and says why. Otherwise it picks it up with a force that suits the material, from 2 N for paper to 5 N for glass.
4. At the sorting station it squares up with the lidar, slides sideways to the compartment, drops the item and checks with the camera.
5. At the end it reports what went where and what is still on the floor.

![What the wrist camera saw, and the sorting station afterwards](docs/media/sorting_result.png)

*Room F, 25 December 2026: the six items as the wrist camera saw them with the answer of the network, and the station after the mission.*

![Accuracy of the material network on photos and simulated items](docs/media/waste_network.png)

*Training on simulation alone fails on real photos, and the other way round. Training on both works for both. How it was made, tested and calibrated: [training/README.md](training/README.md).*

**What happens in a pick-and-place mission**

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
| Computer vision | OpenCV (depth, HSV), EfficientNet-Lite0 fine-tuned by us for waste (PyTorch, TrashNet photos and simulated pictures), YOLOv8n pretrained on COCO; both run with ONNX Runtime |
| Human interaction | MediaPipe Hands and face detection, OpenCV LBPH |
| Languages | Python for all nodes, Xacro/URDF, SDF, Bash |
| Design | Autodesk Fusion 360 (STEP, DXF, drawings) |
| Tools | Docker, colcon, Git |

The waste network was trained in this project, starting from published ImageNet weights. The animal detector uses published weights as they are.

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
│   │   ├── models/ gz_models/  Networks (ONNX), simulated waste and sorting station
│   │   ├── scripts/         Test runners, world and waste generators, CAD-to-URDF converter
│   │   └── test_results/    Logs of the recorded test runs
│   ├── amr_interfaces/      Custom action and services
│   └── amr_moveit_config/   MoveIt 2 configuration of the arm
├── training/                How the waste network was trained and tested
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
pip install --user --break-system-packages onnxruntime "numpy<2"   # waste and animal detectors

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
robot> sort the waste in Room F
robot> what waste is in Room C?
robot> collect the plastic from Room F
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
python3 -m pytest src/amr_demo/test                # 104 tests: commands, search, waste finder, sorting, time limits
python3 hri/test_gesture_logic.py                  # 14 gesture-logic cases
```

## Engineering problems worth reading about

- **The robot got lost where its map had a hole.** 39% of one room was missing from the map, and the localisation matched the backs of two cabinets to their fronts. A complete map and honest noise values brought the error from 34 cm to 6 cm.
- **It drove over a paper ball that it knew about.** Its no-go zone was "almost as expensive as a wall". A planner with no other way pays any price that is not infinite.
- **"Accepted" is not "done".** The arm reported that it had stopped at a touch, and had pressed on for 46 mm. Only a test with a hidden post showed it. The emergency stop had the same gap.
- **A bottle was a bird, 52%.** Two views have to agree now, because a false alarm depends on the view and an animal does not.
- **A good test score can be a leak.** In a random split a quarter of the test photos had a twin in the training set. Splitting by object instead of by photo gave the honest number.
- **The robot reported strafing but did not strafe.** Odometry said 0.73 m sideways while the true motion was 0.00 m. Comparing with the simulator's ground truth exposed the wheel friction model as the cause.
- **The robot drove diagonally.** The controller was allowed 0.71 m/s at 45° but only 0.50 m/s straight ahead, so it chose diagonal. The angle between heading and motion went from 35° to 0°.
- **Odometry missed 7% of every turn.** The error was constant, so it was geometry: simulated wheels gripped at their inner edge. The prediction matched the measurement at four contact widths.
- **The robot could not say what it had not looked at.** It now measures the floor it has seen, plans its next view from that, and reports what is left. An independent check against the simulator agrees to within 2 percentage points in three rooms.
- **The lidar saw the robot's own chassis.** Six standoffs sit in the scan plane. The robot could not leave its start point, and SLAM maps came out rotated. Ignoring returns below 0.45 m took the same kind of tour to 17/17 goals.
- **Grasp corrections overshot.** Camera images were being combined with arm poses that were seconds old, because TF updates queued behind image processing. A multi-threaded executor fixed it.

The causes, evidence and fixes are in [docs/architecture.md](docs/architecture.md#engineering-findings).

## Future scope

1. Take a few hundred photos of local, dirty and crushed waste with the robot's own camera, and measure the network on them before trusting it.
2. Longer fingers and a wider opening, so that a normal drinks can fits ([docs/hardware.md](docs/hardware.md#what-sorting-real-waste-asks-of-the-hardware)).
3. Remove the simulator grasp lock: better finger pads or shape, so friction alone holds reliably.
4. Add a forward camera and re-enable the collision monitor for safety while driving.
5. Build the hardware in the staged order in [docs/hardware.md](docs/hardware.md#build-order).
6. A small tray on the robot, so that it carries several items to the station at once.

## Team and acknowledgements

This is a collaborative Project Based Learning (PBL) project by a student team at Manipal University Jaipur, carried out under faculty guidance.

**AI-assisted development.** We used Claude (Anthropic) as a development assistant for brainstorming, architecture discussions, programming, CAD scripting, debugging and documentation. Its part was substantial: much of the code from 30 October 2026 onwards was written with it. The student team is responsible for understanding, reviewing, integrating, testing and validating the project.

Built on ROS 2, Nav2, MoveIt 2, slam_toolbox, Gazebo, OpenCV, MediaPipe and Ultralytics YOLOv8.

## Licence

The software (`src/`, `hri/`) is under the [Apache License 2.0](LICENSE). Two bundled files have their own terms: the YOLOv8n weights (AGPL-3.0) and the horse model (CC BY 4.0). See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). No licence has been chosen yet for the files in `cad/`, so please ask before reusing them.
