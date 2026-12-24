# Testing and known limits

Every robot test ran in Gazebo Harmonic. The end-to-end scripts print Gazebo's true object poses before and after each mission, so a reported success can be checked against where things really are. Logs are in [`src/amr_demo/test_results/`](../src/amr_demo/test_results).

## System tests (10 November 2026)

Seven of ten passed. The other three need a real webcam.

| # | Test | Outcome | Result |
|---|---|---|---|
| 1 | Red object, Room B → Room E table | On the table at (0.000, −4.549, 0.170), 183 s | Pass |
| 2 | Blue object, Room C → Room A | In the drop zone at (−6.05, 2.36), 222 s | Pass |
| 3 | Green object, Room F → Room D | In the drop zone at (−6.08, −2.29), 260 s | Pass |
| 4 | Pick only the green object among red, green and blue | Green moved to Room F, others untouched, 207 s | Pass |
| 5 | Grip force matches the target | Target 5.0 N: 4.88 to 4.99 N per finger. Target 3.0 N: 3.0 to 3.13 N | Pass |
| 6 | Detect animals and keep away | Two horses reported with positions, robot stayed in the doorway | Pass, horses only |
| 7 | Webcam hand gestures | 14/14 logic tests with synthetic landmarks. Never run with a camera | Not verified |
| 8 | Recognise an enrolled face | Never run with a camera | Not verified |
| 9 | Emergency stop by fist gesture | A simulated fist event stopped the base and the mission. Recognition of a real fist is untested | Partly verified |
| 10 | Full mission from one typed sentence | Blue object, Room C → Room A, 256 s | Pass |

Logs: tests 1, 4 and 6 in `2026-11-10_final_test1_test4_test6.log`, tests 2 and 3 in `2026-11-10_final_test2_test3.log`, tests 9 and 10 in `2026-11-10_test9_test10_estop_gestures_cli_mission.log`.

## Component tests

| Test | Result | Log |
|---|---|---|
| Command parser | 39 / 39 | Run `src/amr_demo/test/test_task_parser.py` |
| Gesture logic | 14 / 14 | Run `hri/test_gesture_logic.py` |
| MoveIt arm sequence | 13 / 13 steps, within 2 mm | `2026-10-30_arm_moveit_test.log` |
| Pick, carry and place without navigation | 4 / 4 steps | `2026-10-30_manip_test.log` |
| Building tour during SLAM | 17 / 17 goals | `2026-10-30_slam_building_tour_cad.log` |
| Drive accuracy against ground truth | Strafe matches odometry after the friction fix | `2026-10-30_drive_*.txt` |

## Clean-clone check (22 December 2026)

After the repository was reorganised, a fresh copy in a different folder was built and run headless on ROS 2 Jazzy. The machine was a 2-core x86-64 computer without a GPU, with packages from RoboStack instead of Ubuntu.

| Check | Result | Log (`2026-12-22_clean_clone_…`) |
|---|---|---|
| Build of all three packages | Pass | |
| Full demo start-up: Nav2, MoveIt, controllers, all nodes | Pass | |
| "Go to Room B" and "Where are you?" | Pass, true position (−0.01, 2.04) for a goal of (0.0, 2.2) | `navigation.log` |
| Pick and place without navigation, demo settings (5 N, lock) | Pass, 5.0 / 5.0 N after the lift | `manip_locked.log` |
| Same test, 3 N and friction only | Lift passed, then the box was lost in the carry. The robot detected the loss | `manip_friction_dropped.log` |
| Full pick-and-deliver mission | Not completed: a simulator pose query timed out on this slow machine after a good grasp (4.83 / 4.91 N) | |

The complete missions in the first table ran on the development machine on 10 November, before this reorganisation.

## Driving and perception checks (24 December 2026)

Run after the driving fix, on the development machine. Every value is compared with Gazebo's true poses.

| Test | Result |
|---|---|
| Room tour, 20 legs, 78 m | 20 / 20 goals, no recoveries, 0.0° between heading and motion |
| Three deliveries in a row: red A → E (table), blue C → A, green F → D | 3 / 3, every grasp on the first attempt at 5.0 / 5.0 N, no navigation recoveries. The computer was overloaded and the simulation ran at 40% speed |
| 0.3 m box, not on the map, beside the corridor centre | Avoided on all 3 passes, smallest gap 0.29 m |
| 0.4 m box, not on the map, exactly in the centre | Passed without contact on all 8 passes, 21 to 32 s each, smallest gap 0.14 m, 2 recoveries in total. The old controller hit the box and lost its position |
| Box moved secretly to 3 random places in Room B | Found 3 / 3, errors of 5 to 9 cm |
| Red can placed instead of the red box | Reported as "red box found": the detector knows colour and size, not type |
| Search for an object that is not there, Room A | Correctly reported as not found. The camera had covered 88% of the free floor within its 2.3 m detection range |
| Animal inspection of Room C, coverage claim | Reported 99%. True line of sight past the cabinets was about 75% |

## Failures that shaped the design

| What happened | Cause | Change |
|---|---|---|
| Over-force fault with a 43 N peak: a finger landed on the object | Camera data combined with an old arm pose, and an unstable finger position loop | Multi-threaded detectors, repeated camera correction, more finger damping |
| Object dropped in a doorway while carried by friction | It creeps down the pads as the base moves | Simulator lock for the carry by default. A drop is now detected and reported |
| After "resume", every grasp was refused | The mission node released its own stop but did not publish it | Stop and resume are always published on `/estop` |
| Every goal rejected after launch | Nav2 start-up lost a lifecycle reply under load, about 1 launch in 12 | Clear error message, and the test scripts relaunch. The cause is still open |
| A mission was dropped at a door with "Nav2 returned status 6" | Nav2's planner had 20 ms to acknowledge a request. On a busy computer one reply came late, and Nav2 aborted the goal without a retry | `default_server_timeout` raised to 1000 ms |

## Known limits

**Main gaps**

- **No waste recognition.** Objects are 4 cm boxes identified by colour.
- **No sorting compartments** on the robot model.
- **No hardware.** Nothing here has run on a physical robot.

**Manipulation**

- The carry uses a Gazebo joint that locks the object to the gripper. It is added only after the force grasp and the lift check pass, but a real robot has no such lock. With friction only (`use_grasp_lock:=false`), 5 of 6 carries succeeded.
- Grip force is a physics-engine contact force. It has no noise, drift or hysteresis, unlike a real force pad.
- Floor deliveries land within about 15 cm of the drop-zone mark.

**Perception and safety**

- The robot does not track which floor it has seen, so it cannot plan a complete search. The coverage figure of an inspection ignores furniture and is too high in cluttered rooms.
- Objects are recognised by colour and size only, and the command must name the room.
- The animal detector covers ten animal classes, but only horses were tested.
- Animals are not watched for while the robot carries something, because the wrist camera then points at the floor.
- The Nav2 collision monitor's scan source is disabled. When enabled it blocked every motion command, and the cause has not been isolated.
- An emergency stop halts the base at once, but an arm motion already running still finishes.
- The lidar passes over objects 4 cm tall, so Nav2 cannot avoid them.

**Commands**

- One object per command, in English, with a fixed grammar.

## Running the tests

Simulation tests need the workspace built and no other simulation running. They stop every running Gazebo and Nav2 process first. Output goes to `test_output/`.

```bash
bash src/amr_demo/scripts/verify_drive.sh check        # base motion against ground truth
bash src/amr_demo/scripts/straightness_test.sh check   # heading against true direction of travel
OBSTACLE=-3,0,0.4 bash src/amr_demo/scripts/straightness_test.sh box   # with a box that is not on the map
bash src/amr_demo/scripts/arm_moveit_test.sh           # arm motion sequence
bash src/amr_demo/scripts/manip_test.sh                # grasp and force, no navigation
bash src/amr_demo/scripts/demo_test.sh "go to Room C"  # end to end, any command
bash src/amr_demo/scripts/estop_hri_test.sh            # simulated gestures and emergency stop
```

Options are set as environment variables, for example `GUI=true` to show Gazebo, or `X=3 Y=0 YAW=3.14` for a different start pose.
