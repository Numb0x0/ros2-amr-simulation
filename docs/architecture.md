# Architecture

The system is split into five layers. Each layer talks to the next only through ROS 2 topics, services and actions, so a part can be replaced without touching the rest.

| Layer | Nodes | Responsibility |
|---|---|---|
| Interface | `robot_cli`, `send_task`, `hri_bridge` | Turn human input into a request. No robot logic |
| Task | `task_parser` (library), `mission_executive` with `waste_sorting` | Understand the command, sequence the mission, report progress and failures |
| Skills | Nav2, `colour_object_detector`, `waste_detector`, `hazard_detector`, `manipulation_server`, `gripper_force_controller`, MoveIt 2 | One capability each |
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

*Left: the robot's own map after "Explore Room C" in Gazebo, with its true path. Floor above the dashed line was missing from the first map of the building ([finding 14](#14-the-robot-got-lost-where-its-map-had-a-hole)). Right: simulated searches of all six rooms, three runs each.*

**Three kinds of floor.** Each 5 cm map cell inside a room is *seen*, *obstacle*, or *left*. Floor that is missing from the map also counts as left. With the first map this mattered in Room C, where the floor behind two cabinets was missing: a robot that only counts known floor would have reported the room as complete.

**Measuring what was seen.** For every floor cell in the image, the ray from the camera should meet the ground at a known depth `z`. The cell counts as seen if

```text
measured depth ≥ z − (0.02 m + 0.03 z)      the ray reached the floor
z ≤ 2.9 m                                   near enough to recognise a 4 cm object
turn rate < 0.35 rad/s                      the image is sharp and the pose is certain
```

A shorter measured depth means that something stands in front, so furniture needs no model. The image comes from the detector itself, after it has examined it. "Seen" therefore means that the detector looked there.

**The 2.9 m were measured, not assumed.** `scripts/detection_range_test.py` puts a box at known distances and counts the frames that show it. At 320 × 240 pixels every frame did up to 2.0 m, and only half of them at 2.3 m. At 480 × 360 every frame did up to 3.0 m, so the camera model was changed to that.

**Small objects are obstacles too.** The lidar scans at 14 cm and passes over a 4 cm box, and the chassis clears only 3.5 cm. In the first search of a whole room the robot pushed a box 1.6 m along the floor. The depth camera does see such objects, so every point 2 to 8 cm above the floor now marks a cell in a layer of both Nav2 costmaps. Nav2 inflates it like a wall and keeps the robot's centre 0.29 m away. The cell is cleared when the object is picked up, or when the camera sees free floor there again. Getting this right took three attempts, see [finding 10](#10-small-objects-were-not-obstacles-for-the-planner).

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

## Sorting waste: depth finds, a network names

"Sort the waste in Room F" makes the robot look at the whole floor, drive to every small object, name its material, pick it up with a force that suits it, and drop it into the right compartment of the sorting station. The mission is in `waste_sorting.py`, the camera part in `small_objects.py`, `waste_classifier.py` and `waste_detector.py`.

```mermaid
flowchart LR
    A["SURVEY<br/>look at all floor,<br/>list small objects"] --> B["APPROACH<br/>the nearest one"]
    B --> C["IDENTIFY<br/>from 0.2 m above"]
    C -->|below 80 %| C2["look from another side,<br/>up to 3 views"] --> C
    C -->|"sure: paper, plastic,<br/>metal, glass"| D["PICK<br/>force by material"]
    C -->|"other, unsure, animal,<br/>too wide"| L["LEAVE<br/>and say why"]
    D --> E["DOCK<br/>at the station by lidar"] --> F["DROP and look<br/>into the compartment"]
    F --> B
    L --> B
```

![Simulated waste: five groups, ten examples each](media/waste_items.jpg)

*Items of our own design as the robot's camera sees them, none of them used in training. "Other" is what the robot must leave alone.*

**Why not one detector for everything?** A network such as YOLO finds and names in one step, but it only finds what it was trained on. Something unknown stays invisible, and training needs thousands of boxes drawn by hand. Here the two questions are separated:

| Question | Answered by | If it fails |
|---|---|---|
| Is something there, where, how large, which way does it lie? | Geometry: the depth picture | Objects that touch count as one. A real depth camera sees clear glass and plastic badly |
| What is it made of? | A small neural network, on the cut-out object | It says "not sure" or "none of my four kinds", and the robot leaves the object |

**Finding.** In every picture the floor is fitted as a plane by least squares, three times with a narrower band each time, so that objects do not pull it up. This makes the result independent of small errors of the arm: 0.5° of camera tilt would lift the floor by 2.5 cm at 2.9 m, more than half the height of a can. A pixel belongs to an object if it is higher than

```text
6 mm + 3.5 mm · (d / 1 m)²        d = distance
```

because one row of pixels covers more floor the further away it is, and because the noise of a stereo depth camera grows with d² as well. Connected pixels form a region; the smallest rectangle around its points, seen from above, gives position, length, width and direction for the gripper. Only things up to 13 cm high and 18 cm long count.

| Measured in Gazebo against the truth | |
|---|---|
| Items found, up to 2.4 m / 2.4 to 2.6 m away | 100% / 92% |
| False finds in the same 180 pictures | 0 |
| Position error / direction error (median) | up to 8 mm / 0.1° |

**Naming.** EfficientNet-Lite0, a network of 3.4 million weights made for small computers, trained by us on photos of real waste and on simulated items. On pictures it had never seen it names the material of 92.9% of the photos and 98.3% of the simulated items. Data, training, calibration and limits: [training/README.md](../training/README.md).

**Deciding.** A wrong item spoils a compartment of clean material, and an item left behind costs one more walk. We count the first as four times as bad, and then acting is right only above 80% confidence. Below that the hand turns by 90° and looks from another side. The probabilities of the views are averaged.

**Is it alive?** The object finder would also find a mouse. So the animal detector looks at the same place, and if it sees an animal from two directions, the robot does not touch the object. One direction is not enough to decide, see [finding 11](#11-a-bottle-was-a-bird).

**How hard to grip.** Two pads hold an object of mass `m` against its weight and the acceleration `a` of the base by friction `µ`:

```text
F per finger ≥ m (g + a) · S / (2 µ)      a = 2 m/s²,  µ = 0.4,  safety S = 2
```

| Material | Needed for | Force used |
|---|---|---|
| Paper | 20 g: 0.6 N | 2.0 N |
| Plastic | 40 g bottle: 1.2 N | 2.5 N |
| Metal | 40 g can: 1.2 N | 3.0 N |
| Glass | 110 g bottle: 3.2 N | 5.0 N |

The gripper measures the force at both pads and regulates it to this value. That the object is not crushed is **not** shown here, because simulated items are rigid. On the real gripper the force has to start low and rise until the 3 cm test lift holds.

**Room for the hand.** Finding and naming look at the object alone. The hand needs space beside it as well: each finger comes down 34 to 60 mm from the middle, and the palm is 132 mm wide. So every picture taken from above also fills a small height map around the object, 22 × 22 cm with cells of 5 mm. For the planned grasp direction, all cells under the fingers have to be lower than the fingertips, and all cells under the palm lower than the palm. If something is in the way, the robot tries the direction at 90°, provided that the object fits between the fingers that way too. If there is no room at all, it leaves the object for later: perhaps its neighbour is gone by then. Cells that no picture has shown forbid nothing. There the hand feels its way down and stops at a contact, see [finding 16](#16-the-tin-had-corners-that-nobody-could-see).

![Tin and bottle side by side: camera picture and height map](media/hand_room.png)

*Red: where the fingers would land in the first grasp direction, one of them on the bottle. Green: the same after turning the hand by 90°.*

**The station.** Four compartments at the east end of the corridor, 0.20 m high, as high as this arm can reach with the hand tilted by 30°: paper, plastic, metal and glass. These are the materials of the *dry* bin in India's [Solid Waste Management Rules 2026](https://pib.gov.in/PressReleasePage.aspx?PRID=2219676), which ask for four streams at the source (wet, dry, sanitary, special care). The robot fits the front of the station in the lidar scan, squares up to it, and slides sideways to its compartment. This is where the mecanum wheels pay off: no turning, no second approach. After the release the camera looks into the compartment. Only what it sees there counts as sorted.

**What if something is in the way?** The nearest object comes first. From a distance, two things side by side look like one; the picture from above tells them apart, and the neighbour gets its own entry in the list. An object that cannot be reached, or that leaves no room for the hand, is tried again after others have been taken away. If an object is no longer where it was, the robot looks at the whole room once more.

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
| Colour thresholds for coloured boxes, neural networks for waste and animals | HSV is enough when objects are defined by colour. Animals and materials are not. A COCO-pretrained YOLOv8n already knows animals, and for waste we trained a network ourselves | Three detectors instead of one |
| Waste is found by depth and named by a network | Unknown things are noticed and left alone instead of being overlooked | Needs a depth camera; touching objects count as one |
| Doubt means "leave it" | A wrong item spoils a whole compartment | Some items stay on the floor and are reported |
| Sorting station in the building instead of compartments on the robot | The robot stays light, and the compartments hold more than a few items | One walk per item |
| Search by floor really seen, best view per second | It finds objects behind furniture, knows when a room is finished, and can say what it did not see | More computing than fixed viewpoints: 0.1 to 0.3 s per decision |
| Object positions come only from the camera | `config/rooms.yaml` describes rooms, doorways and furniture, like a floor plan. The object positions in it are for checking test results, and the executive does not read them | The robot must search |
| Rule-based command parser | Predictable, testable, and it refuses unclear commands | Fixed grammar, one object per command |
| Force control on the fingers | Objects are held at a chosen force instead of being squeezed as hard as the joint allows | Needs force sensing on the real gripper |
| Emergency stop as a latched topic | Every node that moves something obeys it: base, arm and gripper. The gripper keeps holding | It needs working software. The hardware design adds a power relay |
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

### 10. Small objects were not obstacles for the planner

**Symptom.** In a sorting run the robot drove over a paper ball that it had already found, and pushed it 0.9 m into a corner. Then it reported all seven objects of the room as "too close to furniture".
**First cause.** The objects were no-go zones of Nav2's keepout filter. Filters are applied *after* the inflation, so the ring around an object had to be drawn into the mask by hand. With 100 (forbidden) for the ring the robot could not turn between two boxes, because Nav2 tests its whole footprint against such cells and the margin counted twice. With 99 it could. But 99 of 100 becomes 251 in the costmap, and the planner only stops at 253. As long as another way was open it took that one. When the ball closed the last way, it drove over it.
**Second cause.** The list of small objects was only updated during the search. The ball was gone, but in the robot's map it still closed the way out of the corner.
**Fix.** The objects are a costmap layer *below* the inflation, so they get exactly the same ring as a wall. The list stays up to date whenever the gripper is empty. Before driving to a place that it does not have to reach, the robot asks the planner whether there is a way, and takes another one if not.
**Lesson.** "Almost as expensive as an obstacle" is not an obstacle. A planner takes the cheapest way, whatever it costs.
**Evidence.** `test/test_costmaps.py` checks the order of the layers.

### 11. A bottle was a bird

**Symptom.** One mission ended with "Bird detected 0.4 m away". In another the robot left a bottle on the floor: the material network said plastic, 100%, the animal detector said bird, 52%.
**Cause.** YOLOv8n has never seen a floor from 20 cm above. Among 360 pictures of waste only one contained a "bird" (37%), but a mission has thousands of pictures.
**Fix.** To stop the robot, one picture with 60% or two pictures within 1.5 s are needed. For a small thing on the floor, any suspicion makes the robot look from another side, and two directions have to agree. A false alarm depends on the view, an animal does not.
**What this leaves open.** An animal that is recognised from one side only passes this test. The material network is then the last barrier: it has to be 80% sure of paper, plastic, metal or glass. Neither was tested with small animals.

### 12. The controller cut a corner

**Symptom.** "Failed to make progress" beside a cabinet, with a good path around it.
**Cause.** Within 1.4 m of the goal, MPPI stops following the path and heads straight for the goal. With a corner in between, the two wishes cancelled out and the robot stood still.
**Fix.** It follows the path until 0.5 m before the goal (`threshold_to_consider`). The robot started to move within seconds after the change.

### 13. The foot of a wall became an object

**Symptom.** A 2 m long "small object" closed the way, and the robot got stuck between two cabinets.
**Cause.** For a moment the localisation was 6° off. The foot of a wall landed on floor that had been seen before, and its upper part was ignored there.
**Fix.** Whether something is low or is the foot of something tall is now decided within one picture, where the position error is the same for both. Two other explanations, the range limit and the pitch of the camera while driving, were tested first and were wrong (the pitch error is below 0.13°).
**Evidence.** `test_floor_coverage.py`, test "foot of a wall": it fails on the old code.

### 14. The robot got lost where its map had a hole

**Symptom.** In Room C the robot reported objects that were not there, called a real one "no longer there", hit a cabinet, and in the end believed to be 1.9 m from its true position.
**Cause.** 39% of the free floor of Room C was missing from the map, everything behind two cabinets. The mapping tour of 30 October had never looked there. When the robot drives in such a gap, the lidar sees the backs of the cabinets. They are not on the map, so AMCL matches them to the nearest thing that is: their fronts, 0.5 m away. Step by step this pulls the estimated position off.
**What made it worse.** AMCL was told to distrust the wheels. Its `alpha` parameters are variances: the usual 0.2 means an error of √0.2 = 45% of every metre. The wheel odometry of the simulated robot errs by about 1%.
**Fix.** A new map from a tour with 52 stops that looks behind all furniture, and `alpha` values for 10% error, which still leaves room for real wheel slip. `scripts/map_check.py` measures how complete and how true a map is.

| Room C, behind the cabinets, two different runs | Old map, old noise | New map, new noise |
|---|---|---|
| Free floor missing from the map | 39% | 4% |
| Position error, median | 0.34 m | 0.06 m |
| Position error, largest | 0.38 m, in another run lost | 0.09 m |

**Which of the two changes did it?** One drive through Room C was recorded and played back into AMCL four times. Everything is equal except the map and the noise values. The numbers are the position error behind the cabinets, median and largest:

| | Odometry noise 45% per metre | 10% per metre |
|---|---|---|
| Map with the hole | 0.69 m, up to 2.42 m | 0.15 m, up to 0.22 m |
| Complete map | 0.15 m, up to 0.24 m | **0.05 m, up to 0.07 m** |

Each change alone repairs most of it, and only both together bring the error to one map cell. The first cell of the table shows the fault itself: in the playback the estimate ran away just like the real one. It is one playback per cell, and AMCL works with random numbers, so small differences mean nothing. The simulated wheels hardly slip (odometry alone was at most 0.09 m off), so real wheels need their own measurement before a noise value is chosen.

**Lesson.** This gap was known since the morning and had been treated as a feature of the search ("the robot also finds floor that is not on the map"). It was a fault of the map.

![The map before and after](media/slam_map.png)

### 15. The measuring tool stopped the experiment

**Symptom.** Grasps took minutes, a time limit ran out in the middle of a lift, and once the localisation shut itself down.
**Cause.** After every grasp the test code asks the simulator for the true position of the object. The command for that, `gz model`, makes Gazebo write out its complete state. With the waste in the building this took 13 s, and the simulation nearly stood still. Nav2 then missed the sign of life of a node for 4 s and switched it off. Several time limits counted seconds on the wall clock, while the robot lived through only a fifth of them.
**Fix.** The same positions come from one message of a topic in 0.8 s (`gz_truth.py`). All limits now need the time to pass on both clocks, the robot's and the wall clock (`timing.py`). The watch over Nav2's nodes is off in the simulation, and must stay on in the real robot.

### 16. The tin had corners that nobody could see

**Symptom.** The hand came down over a food tin, and the over-force guard switched the gripper off at 42 N. The camera had measured the tin correctly: 54 × 54 mm in an opening of 68 mm.
**Cause.** The picture showed a cylinder, but its collision shape in the simulator was a box around it. The grasp turns the hand to any angle for a round item, and a 54 mm square is 76 mm wide across its corners. One finger stood on such a corner.
**Fix, first part.** Standing round items have a cylinder as collision shape. That repairs the simulation only: in the real world something will stand beside an item one day.
**Fix, second part: feel.** A finger pad with more than 4 N on it now stops the hand on its way down. The first version of this did nothing, and only a test with a hidden post showed it: the robot reported "stopped", but the hand had pressed on for another 46 mm. Cancelling an `ExecuteTrajectory` goal is not enough. MoveIt (Jazzy) accepts the cancellation and still drives the motion to its end. The message `stop` on `/trajectory_execution_event` really stops it: now the hand halts about 1 mm after the contact and goes back up.
**Fix, third part: look first.** While the camera looks down on the object, the robot builds a height map of its surroundings and checks the places where fingers and palm will come down, see [Room for the hand](#sorting-waste-depth-finds-a-network-names).
**What came with it.** The emergency stop had the same gap. It stopped the base, but not an arm that was already moving. Now it does, within 1° of joint movement.

| `scripts/hand_room_test.py`, a post of 60 mm beside the tin | Result |
|---|---|
| On one side | The hand turns by 90° and takes the tin, 3.0 N, no other contact |
| On both sides | "No room for the hand", nothing touched, tin not moved |
| On one side, camera switched off for the test | Finger touches the post, hand stops after 0.2 and 1.3 mm in two runs (before: 46 mm) |

**Not solved.** The force at the contact still reaches 40 N, because in the simulator neither the finger nor the post gives way. A real finger needs a soft pad, and the last centimetres should be slower.
**Lesson.** "Accepted" is not "done". A safety function counts only after a test in which it was needed.

### 17. The mission node died without a word

**Symptom.** In the middle of a sorting job the robot stood still. No error at the command line, the simulation and all other nodes were fine.
**Cause.** The process of the mission node had ended with `InvalidHandle: cannot use Destroyable because destruction was requested`. For every search the node created a subscription and destroyed it afterwards. While one thread destroys it, the executor in another thread may just be collecting everything it has to wait for. rclpy (Jazzy) guards the subscription itself, but not the event handler that belongs to it, and the exception ends `spin()`.
**Proof.** A test with nothing but such a subscription and a spinning executor failed the same way, once in about 55,000 times. The mission node had done it only a few dozen times before: on a busy computer the moment is longer.
**Fix.** Subscriptions are created once and stay. Messages that nobody needs at the moment are ignored. The command line now reports it within about 10 s when the mission node is gone.
**Lesson.** Create ROS objects at the start of a node, not during its work. And a component that can die needs somebody who notices.
