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
    SEARCH --> NAV_TO_SOURCE: no room given, try the next one
    SEARCH --> APPROACH_OBJECT: object seen
    SEARCH --> FAILED: all floor looked at, not found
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

## Searching: what was seen, what is left, where to look next

The robot keeps a map of the floor its camera has really seen. Every search and inspection uses it to decide where to look next, when to stop, and what to report. The code is `floor_coverage.py` (geometry only, no ROS) and `floor_watch.py` (connection to the robot).

![Floor coverage in Room C and compared with fixed viewpoints](media/floor_coverage.png)

*Left: the robot's own map after "Explore Room C" in Gazebo, with its true path. Floor above the dashed line is missing from the SLAM map. Right: simulated searches of all six rooms, three runs each.*

**Three kinds of floor.** Each 5 cm map cell inside a room is *seen*, *obstacle*, or *left*. Floor that is missing from the map also counts as left. This matters in Room C: the mapping tour never looked behind its two cabinets, so a robot that only counts known floor would report the room as complete.

**Measuring what was seen.** For every floor cell in the image, the ray from the camera should meet the ground at a known depth `z`. The cell counts as seen if

```text
measured depth ≥ z − (0.02 m + 0.03 z)      the ray reached the floor
z ≤ 2.9 m                                   near enough to recognise a 4 cm object
turn rate < 0.35 rad/s                      the image is sharp and the pose is certain
```

A shorter measured depth means that something stands in front, so furniture needs no model. The image comes from the detector itself, after it has examined it. "Seen" therefore means that the detector looked there.

**The 2.9 m were measured, not assumed.** `scripts/detection_range_test.py` puts a box at known distances and counts the frames that show it. At 320 × 240 pixels every frame did up to 2.0 m, and only half of them at 2.3 m. At 480 × 360 every frame did up to 3.0 m, so the camera model was changed to that.

**Small objects are no-go zones.** The lidar scans at 14 cm and passes over a 4 cm box, and the chassis clears only 3.5 cm. In the first search of a whole room the robot pushed a box 1.6 m along the floor. The depth camera does see such objects, so every point 2 to 8 cm above the floor now marks a zone for Nav2's keepout filter: the object itself is forbidden, and a ring of 27 cm around it is almost as expensive as an obstacle. (Forbidding the ring too was a mistake: Nav2 tests its whole footprint against forbidden cells, so the margin counted twice, and the robot could not turn between two boxes.) The zone disappears when the object is picked up, or when the camera sees free floor there again.

**Choosing the next view.** For every free standing point on a 0.3 m raster and 24 headings, the planner predicts the unseen floor in view by casting rays on the grid. It takes the view with the highest rate:

```text
rate = new floor in view / (driving time + turning time + looking time)
```

If the object is equally likely to lie anywhere on the unseen floor, the rate is the chance of finding it per second. The robot also looks while it drives, which the compact `survey` arm pose makes possible: the camera view is that of the `look` pose, but nothing reaches outside the robot's own footprint.

**Why the search always ends.** A view either shows new floor or adds a miss to the cells it promised. Missed cells count less, the same view is never taken twice, and after three misses a cell is no longer planned for. It is still reported as left.

**Comparison of rules.** Simulated search of all six rooms, three runs each, with position errors of 3 cm and 0.8° (standard deviation). Depth images and visibility come from the true world geometry.

| Rule | Floor seen, mean | Worst run | Runs that reach 90% | Time to 90% | Mean time to find an object |
|---|---|---|---|---|---|
| Fixed views, 320 × 240 camera (before) | 63% | 54% | 0 / 18 | – | 50 s |
| Fixed views, 480 × 360 camera | 86% | 72% | 8 / 18 | 113 s | 41 s |
| Most new floor, distance ignored | 97% | 89% | 17 / 18 | 109 s | 42 s |
| New floor per √time | 97% | 87% | 16 / 18 | 65 s | 22 s |
| New floor × e^(−time / 12 s) | 98% | 91% | 18 / 18 | 55 s | 20 s |
| New floor per second | 98% | 90% | 17 / 18 | 52 s | 20 s |
| **New floor per second, also looking while driving (used)** | **98%** | **95%** | **18 / 18** | **49 s** | **19 s** |

The mean time to find an object counts only floor that the rule does see, which flatters the fixed views.

**Background.** This is a next-best-view planner. If every view cost the same, picking the largest gain each time would be guaranteed to reach at least 1 − 1/e = 63% of what the best possible set of the same number of views covers, because covered area has diminishing returns (submodularity, Nemhauser et al. 1978; survey by [Krause and Golovin](https://doi.org/10.1017/CBO9781139177801.004)). With driving time in the rule that proof no longer holds, so the choice rests on the comparison above. A similar search for rescue robots is described by [Dornhege et al. 2013](https://gki.informatik.uni-freiburg.de/papers/dornhege-etal-ssrr2013.pdf).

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
| Nose-first travel between rooms, sideways motion only for docking | The lidar and the narrow side face forward, and the motion is predictable. See [finding 6](#6-the-robot-drove-diagonally) | The robot must turn on the spot before it sets off |
| Colour thresholds for objects, a neural network for animals | HSV is enough when objects are defined by colour. Animals are not, and a COCO-pretrained YOLOv8n already knows them | Colour alone cannot tell waste types apart, so a trained classifier is needed next |
| Search by floor really seen, best view per second | It finds objects behind furniture, knows when a room is finished, and can say what it did not see | More computing than fixed viewpoints: 0.1 to 0.3 s per decision |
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

### 6. The robot drove diagonally

**Symptom.** In the corridor the chassis pointed about 35° away from the direction of travel. 53% of the corridor distance was travelled sideways.
**Ruled out.** Commanded straight ahead without Nav2, the base drifted 0.000 m sideways. The wheels were not the cause: `/cmd_vel` itself contained about 0.2 m/s of sideways velocity.
**Cause.** MPPI ran with the `Omni` motion model, and three settings together made diagonal travel attractive.

1. Speed limits apply per axis. At 45° the base may do √(0.5² + 0.5²) = 0.71 m/s, against 0.50 m/s straight ahead, and the critic that rewards progress takes the faster option.
2. `PathAngleCritic` ignored heading errors below `max_angle_to_furthest`, which was 1.0 rad (57°).
3. `PreferForwardCritic` penalises reversing only, never sideways motion.

**A fix that failed.** Making the heading critic stricter while keeping `Omni` gave 43°, worse than before.
**Fix.** Travel now uses the `DiffDrive` model, which has no sideways velocity, behind a `RotationShimController` that turns the robot on the spot first. The last centimetres at an object or a table still use sideways motion, driven by `mission_executive.drive_to()`. The goal tolerance went from 0.25 to 0.10 m and the inflation radius from 0.30 to 0.70 m, so the robot also stays near the middle of doors and corridors.

**The hard case: a box in the exact middle of the corridor.** Left and right cost the same, so the planner, which makes a new path every second, kept changing sides, and the robot turned back and forth. Two settings solved it: turn on the spot only for a new goal (`rotate_to_heading_once`), and a steeper cost slope (`cost_scaling_factor` 3 → 6), which keeps a 0.7 m gap cheap enough to use. Keeping the path until it is blocked looked better in this test, but failed a full mission: the robot stopped beside a door point, and nothing was blocked, so it never asked for a new path.

![Corridor drive before and after](media/driving_before_after.png)

*True poses from Gazebo on the same leg, before and after.*

| Same route, Gazebo ground truth | Before (14 legs) | After (20 legs) |
|---|---|---|
| Angle between heading and motion, corridor mean | 35.4° | 0.0° |
| Corridor distance travelled sideways | 53% | 0% |
| Mean distance from the corridor centre line | 24 cm | 7 cm |
| Goals reached | 14 / 14 | 20 / 20 |

**Evidence.** `2026-12-24_straightness_before.log`, `2026-12-24_straightness_after.log` and `2026-12-24_box_in_corridor_centre.log`. Repeat with `scripts/straightness_test.sh`.

### 7. Odometry under-reported every turn

**Symptom.** Odometry showed 0.93 of the true rotation, with only 0.02° of scatter. Forward and sideways distances were correct to 0.05%.
**Cause.** An error that constant is geometry, not noise. The wheels were modelled as 44.9 mm wide cylinders, and the friction model gripped at their inner edge. The robot turned as if `lx + ly` were shorter by half the wheel width. That predicts a ratio of (0.295 − width / 2) / 0.295.

| Contact width | Predicted | Measured |
|---|---|---|
| 44.9 mm | 0.924 | 0.924 |
| 20 mm | 0.966 | 0.966 |
| 5 mm | 0.992 | 0.992 |
| 2 mm (now) | 0.997 | 0.997 |

**Fix.** Each wheel touches the ground with a 2 mm disc at its centre, where real rollers touch. A full-width guard, 2 mm above the floor, keeps side collisions realistic. The ratio over a full route is now 1.000, and the mean heading error of the localisation, measured when the robot is not turning, fell from 1.2° to 0.8°.
**On real hardware.** Turn ten times on the spot, compare with odometry, and correct `lx + ly`.

### 8. The camera pose was read too early

**Symptom.** The new search looked at a spot, expected 4 m² of new floor and got none. Nearby floor was credited, distant floor was not.
**Cause.** The pose of the camera on the arm was read once, when the arm reported that it had arrived. It was still settling: 0.8° off at that moment, steady a quarter of a second later. A pitch error `δ` changes the expected depth of floor at distance `d` from a camera at height `h` by a share of about `d·δ/h`: 0.8° at 2.9 m is 7%, twice the tolerance.
**Check.** A plane fitted to the depth image gave 34.77° of pitch, the transform tree 34.75°. The geometry was right, only the moment was wrong.
**Fix.** Both poses, base and camera, are now looked up at the time stamp of each image.

### 9. Idle nodes slowed the simulation down

**Symptom.** The full demo ran at 0.2 to 0.3 of real time with 7 of 11 cores busy, although the robot stood still.
**Cause.** Two topics carried 1000 messages per simulated second. Gazebo's joint-state plugin has no rate limit, and `/clock` follows every 1 ms physics step. Every Python node that listened used up to 85% of a core just to receive them.
**Fix.** ros2_control now reports the wheels together with the arm at 100 Hz, and `clock_throttle.py` passes the time on in 5 ms steps.

| Alternating runs, robot idle | Clock every 1 ms | Clock every 5 ms |
|---|---|---|
| Speed relative to real time | 0.23, 0.22 | 0.30, 0.32 |
| Processor cores in use | 7.2, 7.3 | 6.0, 6.1 |

**Evidence.** `2026-12-24_clock_throttle.log`.
**A false start.** The first test of this idea showed no gain, and it was nearly dropped. The joint-state flood was still there, and the computer became slower during the test: the unchanged baseline fell from 0.32 to 0.23. Alternating the two settings separated the effects.
