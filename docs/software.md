# Software modules

All project nodes are in `src/amr_demo/amr_demo/` and written in Python with `rclpy`. Nav2, MoveIt 2, slam_toolbox and ros2_control are existing packages that we configured.

| Module | What it does |
|---|---|
| [`task_parser.py`](#command-understanding) | English command to structured task. No ROS dependency |
| [`mission_executive.py`](#mission-executive) | Runs the mission as a state machine |
| [`floor_coverage.py`, `floor_watch.py`](#searching) | Map of the floor the camera has seen, and the choice of the next view |
| [`waste_sorting.py`](#sorting-waste) | The sorting mission: identify, decide, pick, deliver, report |
| [`small_objects.py`, `waste_classifier.py`, `waste_detector.py`](#waste-detection) | Finds small objects by depth and names their material |
| [`colour_object_detector.py`](#object-detection) | Finds red, green and blue objects in 3D |
| [`hazard_detector.py`](#animal-detection) | Finds animals with YOLOv8n |
| [`manipulation_server.py`, `arm_client.py`](#pick-and-place) | Pick, place and named arm poses through MoveIt 2 |
| [`gripper_force_controller.py`](#force-controlled-gripper) | Measures and regulates grip force |
| [`robot_cli.py`, `send_task.py`](#interfaces) | Terminal interface |
| [`hri_bridge.py`](#interfaces) | Receives gesture and face events from `hri/` |
| `gz_truth.py` | True positions from the simulator, for checks and logs only |
| `timing.py` | Time limits that also hold in a slow simulation |
| `clock_throttle.py` | Passes the simulated time on in 5 ms steps, so idle nodes do not wake up 1000 times per second |
| `workspace.py` | Finds the workspace folder, wherever the repository was cloned |
| `red_object_detector.py` | Older name for the colour detector, still used by two test scripts |
| `obstacle_avoidance.py`, `fake_lidar.py`, `keyboard_teleop.py`, `counter_*.py` | First-phase learning nodes. The demo does not use them |

## Command understanding

`parse(text, rooms)` normalises the sentence, finds rooms, colours and verbs with regular expressions, and returns a dictionary:

```text
"Go to Room B, pick up the blue object and deliver it to Room F."
→ {intent: pick_and_place, object_colour: blue, source_room: B, destination_room: F, surface: None}
```

There are thirteen intents: `pick_and_place`, `sort`, `find`, `explore`, `inspect`, `navigate`, `home`, `status`, `coverage`, `camera`, `stop`, `resume` and `greet`. The words before each room name decide its role: "from" marks a source, "deliver it to" a destination. The room of the object may be left out, and the robot then searches room by room. Other missing or conflicting information raises a `ParseError` with a question for the user, such as "where should I deliver it?".

## Mission executive

The executive offers the `/execute_task` action and streams its state as feedback. `stop`, `resume`, `status`, `coverage`, `camera` and `greet` are answered at once, even during a mission.

- **Driving.** Nav2 handles room-to-room motion. The route goes through the doorway positions in `rooms.yaml`, because the planner's shortest path cut a door corner and wedged the robot. For the last few centimetres, where Nav2's 0.10 m goal tolerance is too coarse, the executive drives the base itself using odometry. If Nav2 stands still for 4 s less than 1 m before a goal and the straight way is free, the mission node drives the rest itself.
- **Searching.** See [below](#searching). Detections outside the searched rooms are ignored.
- **Approach.** If furniture stands on the straight line to the object, Nav2 first drives to a free point 0.8 m from it.
- **Timeouts** run on simulated time. A limit in wall-clock seconds gave up too early whenever the simulation was slow.
- **Table approach.** A straight line is fitted to the table edge in the lidar scan. The base squares up to it, centres itself and moves in.
- **Verification.** After placing, the robot backs off 0.35 m and must see the object at the expected place.

## Searching

`FloorCoverage` holds the map of seen floor and plans the next view. `FloorWatch` feeds it with the images the detector has examined, the poses at their time stamps, and the lidar. The method, the formulas and the comparison with other rules are in [architecture.md](architecture.md#searching-what-was-seen-what-is-left-where-to-look-next).

| Command | What the robot does |
|---|---|
| "Find the red box in Room A" | Looks until it sees the box, or until no view shows new floor |
| "Find the red box", "Bring the red box to Room E" | The same, room by room, nearest first |
| "Explore Room A", "Explore all rooms" | Looks at all floor, then reports what was seen, what is left and where, and which objects are there |
| "What is left to cover?" | Answered at once, also during a search |
| "Inspect Room D for animals" | Looks in from the door first. Uses the animal detector and a 5 m range |

To watch it, start the demo with `use_rviz:=true`: blue floor is seen, red floor is left.

## Sorting waste

`WasteSorter` belongs to the executive and uses its driving, arm and search functions. The method and its numbers are in [architecture.md](architecture.md#sorting-waste-depth-finds-a-network-names).

| Command | What the robot does |
|---|---|
| "Sort the waste in Room F" | Finds, names, picks and sorts everything in the room |
| "Collect the plastic from Room F" | The same, but takes only that material |
| "What waste is in Room F?" | Drives to each object and names it, without touching anything |

At the end it reports what went where, what stays on the floor and why. The same list is on `/waste/report` as JSON. An object ends in one of these states:

| State | Meaning |
|---|---|
| `sorted` | Dropped, and the camera sees it in the compartment |
| `unconfirmed` | Dropped, but the camera does not see it there |
| `left` | Not sure, not one of the four materials, possibly an animal, too wide, or not asked for |
| `named` | Identified only, as asked |
| `blocked` | No way to it, even after other objects were taken away |
| `failed` | Something went wrong, for example three grasps without success |
| `lost` | No longer where it was |

## Waste detection

`waste_detector` handles every picture of the wrist camera:

1. `small_objects.py` fits the floor plane and returns every small object with position, size and direction. No learning, no colour.
2. Each object is cut out with its depth mask and put on a plain light background, like the training photos.
3. `waste_classifier.py` runs the network with ONNX Runtime and returns five probabilities: paper, plastic, metal, glass, other. Objects with fewer than 40 pixels across get no name, because the picture would be too coarse.
4. The list is published on `/perception/items`. For the object that the mission is working on, the position also goes to the topics that the grasp correction uses.

It also answers "is there something in the compartment?" by counting the pixels inside a given box in front of the robot.

The network file is `models/waste_lite0.onnx` (13.5 MB). How it was made: [training/README.md](../training/README.md).

## Navigation

| Setting (`config/nav2_params.yaml`) | Value |
|---|---|
| Localisation | AMCL with `OmniMotionModel`, odometry noise set to 10% of the way |
| Small objects | A layer of both costmaps, fed by the depth camera (`floor_watch.py`) |
| Global planner | NavFn |
| Local controller | Rotation shim (turn first), then MPPI, `DiffDrive` model, 2000 samples × 56 steps of 0.05 s |
| Speed limits | 0.5 m/s forward, no sideways motion during travel, 1.0 rad/s on the spot |
| Robot radius / inflation | 0.29 m / 0.70 m |
| Goal tolerance | 0.10 m, 0.25 rad |

![SLAM map of the six-room building, before and after](media/slam_map.png)

*Maps built by the simulated robot with slam_toolbox (`maps/building_map_cad`, 5 cm per cell). The first tour left gaps in which the robot lost its position, see [finding 14](architecture.md#14-the-robot-got-lost-where-its-map-had-a-hole).*

MPPI simulates many random velocity sequences, scores each one against cost terms such as obstacles, path and goal, and applies a weighted average. The base could also slide sideways, but between rooms that is switched off, because it made the robot travel diagonally (see [finding 6](architecture.md#6-the-robot-drove-diagonally)).

## Object detection

For each RGB-D frame:

1. Convert to HSV and threshold each colour. Red needs two hue bands, because hue wraps around at 180.
2. Clean the mask with a morphological opening and find contours.
3. Take the median depth `z` inside each blob.
4. Compute its real width, `w · z / fx`, and reject anything outside 1.5 to 15 cm. This removes furniture and floor tints.
5. Back-project the centre to 3D: `X = (u − cx) · z / fx`, `Y = (v − cy) · z / fy`, `Z = z`.
6. Transform to the `map`, `odom` and `base_link` frames, and publish the requested colour.

A 4 cm box is found in every frame up to 3.0 m at 480 × 360, the limit set in the detector (`scripts/detection_range_test.py`). At 320 × 240 it was 2.0 m.

## Animal detection

YOLOv8n runs on the CPU through ONNX Runtime, at up to 3 frames per second on 640 × 640 input. Range comes from the median depth inside the box. During an inspection the robot first looks in from the doorway and enters only if it sees nothing. An animal must appear in at least two frames to be reported. If the doorway view is clear, it enters and looks at all floor. A clear scan is reported with the share of the floor that was really in view, and never as "safe".

If the model file or `onnxruntime` is missing, the node logs an error and the rest of the system keeps running.

## Pick and place

1. Open the gripper and move 12 cm above the object, tool pointing down.
2. Correct the position and face angle from the wrist camera until the change is under 4 mm.
3. Descend in a straight line and close with force control. For waste, a height map from the camera first shows whether there is room for fingers and palm, and the hand turns by 90° if that helps. If a finger pad still feels more than 4 N on the way down, the hand stops, goes up and reports it.
4. Lift 3 cm. The grasp counts only if the measured force and the finger gap have not changed.
5. Lock the object to the gripper for the drive (a simulator joint, see [testing.md](testing.md#known-limits)).
6. Tuck the arm beside its base, inside the robot's footprint.

Inverse kinematics uses KDL, free-space motion uses OMPL RRTConnect, and the vertical moves use MoveIt's Cartesian path service.

## Force-controlled gripper

```text
position mode ──grasp──▶ closing ──both pads touch──▶ force mode ──settled 0.4 s──▶ holding
                            │                            │
                            └─ closed on nothing: fail   └─ above 12 N: fault, open
```

Fingers close at 10 mm/s. The first one to touch waits, pressing lightly, for the other. An integral controller then adjusts the finger force until the measured force matches the target. The default in the full demo is 5 N, and requests are capped at 6 N. For waste the force depends on the material, from 2 N for paper to 5 N for glass (`config/waste.yaml`).

The force comes from Gazebo contact sensors on the finger pads. A real sensor can replace it without code changes above this node: publish `[left, right]` in newtons on `/gripper/force_raw` and start the node with `force_source:=topic`.

## Interfaces

- **`robot_cli`** is an interactive prompt. While a mission runs, stop, resume and status go through at once and other commands are queued.
- **`hri/hri_webcam.py`** runs outside ROS on the computer that has the webcam, since Docker on macOS cannot pass the camera through. MediaPipe finds hand landmarks and `gesture_logic.py` turns them into gestures. Only event names are sent to the robot, never images. Enrolled face samples stay in `hri/face_data/`, which Git ignores. **This program has not been run with a real camera.**

## Robot model from CAD

`scripts/cad/cad_to_urdf.py` reads the STEP assembly of 142 parts and assigns each part to a robot link. It exports the meshes and computes each link's mass, centre of mass and inertia with the parallel-axis theorem. The result is `config/cad_links.yaml` and `meshes/`, which the Xacro file loads. The model weighs 11.5 kg in total.
