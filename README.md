# AI-Powered Autonomous Mobile Manipulation Robot (ROS 2 Jazzy + Gazebo Harmonic)

A mecanum-wheel mobile robot with a 6-DOF arm, built from the Fusion 360 CAD model, that
takes a plain-English command and carries it out in a six-room building:

    "Pick the red box from Room A and place it on the table in Room E"

parse -> navigate to Room A -> find the box with the wrist camera -> line up -> grasp it
(physical, friction-held) -> carry it through the corridor -> square up to the table with
the lidar -> place it -> back off and confirm with the camera -> report.

Branch `feature/mobile-manipulation` (main keeps the earlier differential-drive project;
tag `expo-fallback-diffdrive`).

## Run the demo

    cd ~/ayush_workspace
    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install --packages-select amr_interfaces amr_demo amr_moveit_config
    source install/setup.bash

    # Terminal 1: Gazebo (GUI) + RViz + Nav2 + MoveIt + camera detector + manipulation + executive
    ros2 launch amr_demo demo.launch.py
    # wait ~60 s, until the log shows "Mission executive ready" and "manipulation server ready"

    # Terminal 2: give the command (prints every state as it happens)
    source ~/ayush_workspace/install/setup.bash
    ros2 run amr_demo send_task "Pick the red box from Room A and place it on the table in Room E"

To run it again, stop Terminal 1 (Ctrl+C) and relaunch: the box goes back to Room A.
Options: `gui:=false` (server-only Gazebo, faster), `use_rviz:=false`, and a start pose
`x:= y:= yaw:=` (then set the same pose with RViz "2D Pose Estimate", or
`python3 src/amr_demo/scripts/set_initial_pose.py X Y YAW`).
Other commands the parser understands: "go to room C", "take the red box from room A to the
table in room E", ... (`scripts/test_task_parser.py`).

Automated end-to-end test with ground truth: `bash src/amr_demo/scripts/demo_test.sh "<command>"`.

## System

    text command --> task_parser --> mission_executive (state machine, /execute_task action)
                                        |-- Nav2 (AMCL Omni, MPPI Omni, map building_map_cad)
                                        |-- red_object_detector (wrist D435i RGB-D, HSV + depth)
                                        |-- /scan line fit (table edge)   |-- /odom fine moves
                                        '-- manipulation_server --> MoveIt 2 (move_group, KDL, OMPL)
                                                                    '-> arm/gripper controllers
                                                                        (gz_ros2_control)
    Gazebo Harmonic: CAD robot (URDF from STEP), mecanum roller friction, gpu_lidar, rgbd camera

| Package | Contents |
|---|---|
| `amr_demo` | URDF/xacro (CAD robot `amr_cad.urdf.xacro`, old primitive model kept), meshes, worlds, Nav2 params, launch, nodes, test scripts, `test_results/` |
| `amr_moveit_config` | SRDF, kinematics, joint limits, OMPL, controller mapping, `move_group.launch.py` |
| `amr_interfaces` | `ExecuteTask.action`, `PickObject.srv`, `PlaceObject.srv`, `SetArmPose.srv` |

Mission states: PARSING -> NAV_TO_SOURCE (through doorways) -> SEARCH (look pose, base turns)
-> APPROACH_OBJECT -> PICK (one retry) -> NAV_TO_DESTINATION -> APPROACH_SURFACE -> PLACE ->
VERIFY -> DONE. Any failure stops and reports where and why.

## How each part works

- **CAD -> URDF** (`scripts/cad/`): every one of the 142 STEP parts assigned to a link,
  meshes in metres, convex-hull collisions for the arm, masses from the BOM, inertias from
  the meshes. Joint positions/limits from the Fusion parameters. Total 11.5 kg.
- **Mecanum base**: gz MecanumDrive + per-wheel anisotropic friction (`fdir1`) so the
  wheels really strafe (checked against Gazebo ground truth, not odometry).
- **Perception**: wrist RGB-D camera, red HSV mask + depth median + intrinsics -> 3D point,
  published in map / odom / base_link with a face-yaw estimate. Look pose: camera 0.56 m
  high, 35 deg down; at 1.5 m the box position is within ~1 cm.
- **Grasp** (manipulation_server): top-down pre-grasp, camera refinement from above, straight
  descent, effort-limited close (20 N), contact check from the finger joints (empty: -8 mm,
  40 mm box: ~0), 3 cm friction lift and a check that the box rose with it; only then the
  grasp is locked with a Gazebo DetachableJoint added at run time (so the box cannot slip
  while driving). Place: descend, unlock, open, retreat. The box is never teleported.
- **Table approach**: Nav2 to a pre-approach pose, then a least-squares fit of the table edge
  in the lidar scan gives distance, angle and centre; the base squares up and drives in.

## Results (simulation, logs in `src/amr_demo/test_results/`)

| Test | Result |
|---|---|
| MoveIt arm sequence (`arm_moveit_test.sh`) | 13/13 steps, TCP within 2 mm |
| SLAM tour of the building, CAD robot | 17/17 goals, map `maps/building_map_cad` |
| Physical pick / carry / place (`manip_test.sh`) | 4/4; 30 mm friction lift; placed within 1 mm |
| End-to-end, GUI + RViz on, start (0, 0, 0) | SUCCESS in 238 s; box on the Room E table at (0.005, -4.545, 0.170) |
| End-to-end, start (3, 0, 180 deg), "Take the red box from room A to the table in room E" | SUCCESS in 179 s; box at (-0.003, -4.545, 0.170) |

The end-to-end logs (`2026-11-02_e2e_*.log`) list every state with timings, the camera
corrections, the grasp checks and Gazebo ground truth. Earlier failed runs and their root
causes are in the commit messages (`git log`).

## Design decisions and known limitations (say these at the expo)

- **Lidar self-occlusion (the main Nav2 problem).** The lidar sits where the CAD puts it
  (x 185 mm, scan plane 139 mm, in the 70 mm bay between the plates), but six of the eight
  12 mm plate standoffs are in that scan plane (0.15-0.39 m away). Nav2 saw obstacles all
  around the robot (no plan possible) and SLAM matched them (rotated, smeared map): 0/17
  goals. The simulated lidar ignores returns under 0.45 m (a stand-in for a laser
  self-filter); after that 17/17. On the real robot: `laser_filters` footprint filter, or
  move the standoffs out of the CAD keep-out band. Mounting the lidar on the top plate would
  be worse: the arm base 60 mm behind it would block about a quarter of the scan.
- **Table height 0.15 m.** With the tool pointing down, the J4 limit (+-100 deg) caps the
  TCP at ~0.23 m, so the destination is a low table; floor picks reach 0.155-0.285 m from J1.
- **Grasp lock.** Friction alone holds the 80 g box in the lift test; the DetachableJoint is
  added only after contact and lift are confirmed, to keep the carry robust in simulation.
  The lift check reads the box height from Gazebo; on hardware that would be the wrist
  camera or a gripper force sensor.
- **Collision monitor** scan source disabled: the CAD scan plane is below its height filter,
  so it never saw a point, yet it withheld velocity commands (root cause not isolated).
- **Object location** comes only from the camera; the semantic map (`config/rooms.yaml`)
  gives rooms, doorways and furniture, like a building plan. The box's true pose in that file
  is used only to print verification numbers.
- Voice input and a learned detector (YOLO) are the next stage; the detector's outputs are
  already the interface a learned model would publish.
