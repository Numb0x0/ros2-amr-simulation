# Architecture

```
 YOU                                   INTERFACE LAYER                     (no robot logic here)
 terminal text ------------------> robot_cli ----------------.
 hand / face (desktop webcam) --> hri/hri_webcam.py (macOS)   |  /execute_task (action)
        JSON events over TCP ----> hri_bridge ----------------+-- /estop  /hri/events
 future chat / voice app ---------------------------------------'  /robot_state  /safety/alerts
                                                               |
                                   TASK LAYER                  v
                     task_parser (text -> structured task) -> mission_executive (state machine)
                          |              |                 |                  |
        NAVIGATION        |   PERCEPTION |                 | MANIPULATION     | SAFETY
        Nav2: AMCL Omni,  |   colour_object_detector       | manipulation_    | /estop (latched)
        MPPI Omni, map    |   (HSV + depth + TF)           | server           | hazard_detector
        /navigate_to_pose |   /detected_object*            |  -> MoveIt 2     | (YOLOv8n ONNX)
                          |   /perception/objects          |  -> gripper_     | /safety/detections
                          |                                |     force_       |
                          |                                |     controller   |
                                   ROBOT / SIMULATION
   Gazebo Harmonic: mecanum base (MecanumDrive + roller friction), 6-DOF arm (gz_ros2_control,
   JointTrajectoryController), 2 fingers (effort interface), wrist RGB-D camera, 2D lidar,
   finger-pad contact sensors. ros_gz_bridge: /clock /cmd_vel /odom /scan /tf /camera/*
   /gripper/*_contacts
```

## Modules (one node or file each)

| # | Module | File | Role |
|---|---|---|---|
| 1 | Natural-language command processing | `amr_demo/task_parser.py` | Rule-based grammar -> `{intent, colour, source_room, destination_room, ...}`; ambiguous commands raise an error with the reason |
| 2 | Task planning and execution | `amr_demo/mission_executive.py` | State machine for every intent; reports each state; aborts with the place and reason |
| 3 | Autonomous navigation | Nav2 (`config/nav2_params.yaml`), `maps/building_map_cad` | Room goals come from `config/rooms.yaml`; rooms are entered and left through their doorways |
| 4 | Object detection and localisation | `amr_demo/colour_object_detector.py` | Red/green/blue, HSV + depth + physical size + TF -> map/odom/base poses |
| 5 | Arm manipulation | `amr_demo/manipulation_server.py`, `arm_client.py`, `amr_moveit_config` | Top-down pick/place with camera refinement (repeated until it converges) |
| 6 | Camera and perception plumbing | URDF `camera_link` (wrist RGB-D), `launch/gazebo.launch.py` bridge | `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, TF `camera_optical_frame` |
| 7 | Gripper force control | `amr_demo/gripper_force_controller.py` | Finger force control with measured contact force; over-force fault; hold monitoring |
| 8 | Animal detection and safety | `amr_demo/hazard_detector.py`, executive `inspect()` | YOLOv8n; doorway-first inspection, alerts, safe-distance stop |
| 9 | Gesture recognition | `hri/gesture_logic.py`, `hri/hri_webcam.py` (macOS) | MediaPipe hands -> debounced gestures |
| 10 | Face recognition | `hri/hri_webcam.py` (macOS) | MediaPipe face detection, optional local LBPH enrolment |
| 11 | Voice interaction | `hri/hri_webcam.py --speak` (replies spoken); input not implemented | Speech-to-text will publish text to `/task_command` |
| 12 | Robot status and communication | `/robot_state`, `/task_status`, `/safety/alerts`, `amr_demo/robot_cli.py` | Same topics a future app will read |

## Design decisions

- **Classical vision for colour, a network for animals.** Colour is exactly what HSV measures; a COCO-pretrained YOLO already knows animal categories. Neither needed a dataset.
- **Perception decides, the building plan only guides.** `rooms.yaml` holds rooms, doorways and furniture (like the map). Object positions in it are ground truth for the test verifier; the executive does not read them. Detections outside the commanded room are ignored.
- **Emergency stop is a topic every motion node obeys** (`/estop`, latched): the executive cancels Nav2 and stops its own motion loops, the gripper refuses new motions (and keeps holding), the HRI bridge stops gesture motions. A fist gesture publishes it before any other gesture logic runs. On hardware this is in addition to the power relay (docs/HARDWARE.md).
- **Simulated vs real sensing is one seam.** The grip force comes from Gazebo's contact sensor; a real FSR/load-cell node publishes `/gripper/force_raw` and the controller is started with `force_source:=topic`.
- **The webcam program runs on macOS**, because Docker Desktop cannot pass the camera into the container. Only event names cross the TCP link; no image or face data leaves the Mac.

## Findings from this upgrade worth knowing

- The detector's TF buffer ran seconds late (TF callbacks queued behind image processing in a single-threaded executor), so a fresh image was combined with an old arm pose and each grasp correction overshot by the size of the last arm move. Fix: multi-threaded executor in both detector nodes. After it the second camera fix moves the target 0-1 mm.
- The old gripper squeezed with up to 20 N (position target 8 mm inside the object). It now closes until the pads feel contact and regulates the measured force (5 N by default, limit 6 N).
- The simulator "grasp lock" (DetachableJoint) turns finger-object contact off in Gazebo, so the grip force cannot be measured while it is active. Carrying by friction alone (`use_grasp_lock:=false`, 5 N per finger) was tried: 5 of 6 room-to-room carries arrived, one object was dropped in a doorway (detected and reported). Default therefore: force-controlled grasp and lift check first, then the lock for the drive, with the fingers frozen at the grasp gap.
- Finger joint damping was raised from 2 to 10 N s/m: with 2 the finger position loop was a limit cycle.
