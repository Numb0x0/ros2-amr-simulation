# Architecture

The system is split into five layers. Each layer talks to the next only through ROS 2 topics, services and actions, so a part can be replaced without touching the rest.

| Layer | Nodes | Responsibility |
|---|---|---|
| Interface | `robot_cli`, `send_task`, `hri_bridge` | Turn human input into a request. No robot logic |
| Task | `task_parser` (library), `mission_executive` | Understand the command, sequence the mission, report progress and failures |
| Skills | Nav2, `colour_object_detector`, `hazard_detector`, `manipulation_server`, `gripper_force_controller`, MoveIt 2 | One capability each |
| Control | ros2_control: `arm_controller`, `gripper_controller`, `joint_state_broadcaster` | Joint trajectories and finger forces |
| Robot | Gazebo Harmonic model of the CAD robot | Physics and sensors. This is the layer real hardware would replace |

The diagram is in the [README](../README.md#system-architecture). Message types are in [interfaces.md](interfaces.md), and each node is explained in [software.md](software.md).

## Mission flow: pick and place

```mermaid
stateDiagram-v2
    [*] --> PARSING
    PARSING --> NAV_TO_SOURCE: structured task
    PARSING --> FAILED: ambiguous command
    NAV_TO_SOURCE --> SEARCH
    SEARCH --> APPROACH_OBJECT: object seen in the right room
    SEARCH --> FAILED: not found
    APPROACH_OBJECT --> PICK
    PICK --> PICK_RETRY: missed or out of reach
    PICK_RETRY --> PICK: base corrected from the camera
    PICK_RETRY --> SEARCH: no usable correction
    PICK --> NAV_TO_DESTINATION: grip verified
    PICK --> FAILED: 4 attempts used
    NAV_TO_DESTINATION --> APPROACH_SURFACE: table
    NAV_TO_DESTINATION --> PLACE: floor drop zone
    APPROACH_SURFACE --> PLACE: aligned by lidar
    PLACE --> VERIFY
    VERIFY --> DONE: camera confirms
    VERIFY --> FAILED: object not where it was put
```

Any other step that fails also ends in `FAILED`, naming the step and the reason. An emergency stop ends the mission in `STOPPED`.

## Transform tree

```text
map ─(AMCL)→ odom ─(wheel odometry)→ base_footprint → base_link
                                                       ├─ laser_frame
                                                       ├─ wheel_fl, wheel_fr, wheel_rl, wheel_rr
                                                       └─ link1 → … → link6
                                                                      ├─ tcp
                                                                      ├─ finger_left, finger_right
                                                                      └─ camera_link → camera_optical_frame
```

The camera is on the wrist, so an object's map position depends on every arm joint. That is why transform timing matters so much here (see [the third finding](#3-grasp-corrections-overshot)).

## Design decisions

| Decision | Reason | Cost |
|---|---|---|
| Omnidirectional base | It can shift sideways to line up a grasp without turning | Wheels slip, so odometry drifts |
| Colour thresholds for objects, a neural network for animals | HSV is enough when objects are defined by colour. Animals are not, and a COCO-pretrained YOLOv8n already knows them | Colour alone cannot tell waste types apart, so a trained classifier is needed next |
| Object positions come only from the camera | `config/rooms.yaml` describes rooms, doorways and furniture, like a floor plan. The object positions in it are for checking test results, and the executive does not read them | The robot must search |
| Rule-based command parser | Predictable, testable, and it refuses unclear commands | Fixed grammar, one object per command |
| Force control on the fingers | Objects are held at a chosen force instead of being squeezed as hard as the joint allows | Needs force sensing on the real gripper |
| Emergency stop as a latched topic | Every node that moves something obeys it | An arm motion already running still finishes. The hardware design adds a power relay |
| Simulator lock during the carry | Friction alone dropped the object in 1 of 6 carries | Not possible on a real robot. It is added only after the force grasp and the lift check pass |

## Engineering findings

### 1. The base reported strafing but did not strafe

**Symptom.** Commanded to strafe 0.80 m, the robot reported 0.73 m in `/odom` but truly moved 0.00 m.
**Cause.** The wheels had the same friction in every direction. Wheel odometry counts rotation, so it cannot see slip.
**Fix.** Each wheel now has friction along its roller axis only (`fdir1`, `mu` 1.0 and `mu2` 0.0 in `amr_cad.urdf.xacro`). `scripts/verify_drive.py` compares every motion with Gazebo's true pose. After the fix, odometry and true motion agree at 0.74 m.
**Evidence.** `2026-10-30_drive_baseline_isotropic.txt` and `2026-10-30_drive_fdir1_rollers.txt`.

### 2. The lidar saw the robot itself

**Symptom.** Every goal away from the start point was aborted, and SLAM maps came out rotated and smeared.
**Cause.** Six of the eight chassis standoffs cross the lidar's scan plane, 0.15 to 0.39 m from it. The costmap treated them as walls around the robot. slam_toolbox matched against them, because it does not apply its own minimum range when matching scans.
**Fix.** The simulated lidar ignores returns closer than 0.45 m, and so do the costmaps and AMCL. After that, a tour of the whole building reached 17 of 17 goals.
**On real hardware.** Use a footprint filter (`laser_filters`), or move the standoffs out of the scan plane.
**Evidence.** `2026-10-30_nav_cad_before_fix.log` and `2026-10-30_slam_building_tour_cad.log`.

### 3. Grasp corrections overshot

**Symptom.** Each camera correction moved the gripper too far, by about the size of the previous arm motion.
**Cause.** The detector ran in a single-threaded executor. Transform updates queued behind image processing, so a new image was combined with an arm pose that was seconds old.
**Fix.** Both detectors use a multi-threaded executor, and the camera correction repeats until it moves the target by less than 4 mm. The second correction now moves it by 0 to 1 mm.

### 4. The gripper squeezed too hard and hunted

**Symptom.** Up to 20 N on the object, and fingers wandering between 3 and 14 mm.
**Cause.** The old gripper used a position target 8 mm inside the object. The finger joint also had too little damping for its position loop.
**Fix.** Fingers are now driven by force. They close until the pads feel contact, then regulate the measured force to 5 N. Joint damping went from 2 to 10 N·s/m.

### 5. Arm reach limits the table height

With the tool pointing straight down, the limit of joint 4 (±100°) keeps the tool tip below about 0.23 m. The delivery table is therefore 0.15 m high. A normal table would need a different grasp direction or a longer arm.
