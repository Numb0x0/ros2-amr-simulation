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
| Command parser, floor coverage, small-object finder, sorting book-keeping, time limits, costmap settings | 104 / 104 | Run `python3 -m pytest src/amr_demo/test` in a sourced workspace |
| Gesture logic | 14 / 14 | Run `hri/test_gesture_logic.py` |
| MoveIt arm sequence | 13 / 13 steps, within 2 mm | `2026-10-30_arm_moveit_test.log` |
| Pick, carry and place without navigation | 4 / 4 steps | `2026-10-30_manip_test.log` |
| Building tour during SLAM | 17 / 17 goals on 30 October, 52 / 52 on 25 December with a tour that looks behind all furniture | `2026-10-30_slam_building_tour_cad.log`, `2026-12-25_slam_tour_52_stops.log` |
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

These ran before the search was rewritten. The last two rows led to the next section.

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

## Search and floor coverage (24 December 2026)

"Really seen" is computed by `scripts/coverage_check.py` from Gazebo's true robot pose and the true furniture, by exact ray casting. The robot has neither. Percentages refer to the true free floor of the room.

| Task | Robot says seen | Really seen | Claimed wrongly |
|---|---|---|---|
| Find a green object in Room A, where there is none | 96.0% | 97.4% | 0.9% |
| Explore Room B | 98.5% | 99.1% | 0.3% |
| Explore Room C, whose floor behind two cabinets is missing from the map | 96.2% | 98.0% | 1.0% |

Most of the wrongly claimed floor lies at the edge of a view and disappears when 5 cm of position error is allowed.

| Mission | Result |
|---|---|
| Blue box moved secretly behind the cabinets of Room C, deliver to Room A | Found at (5.02, 4.86), true position (5.00, 4.90). Grasped on the first attempt, delivered |
| "Bring the red box to Room E", no room given | Room B searched (98% seen), box spotted in Room A from its doorway, placed 13 mm from the target point |
| "Bring the green box to Room A", no room given | Found after 3 views, grasped on the first attempt, delivered |
| Do the boxes of Room B stay in place during a full search? | First version: one was pushed 1.6 m. With keep-out zones: all three untouched |
| Share of frames in which a 4 cm box is detected | 320 × 240: 100% up to 2.0 m, about half at 2.3 m. 480 × 360: 100% up to 3.0 m |
| Inspect Room C for animals | Nothing found. Reported 97% of the floor seen, really 96.1% within the credited 5 m. In the morning the old calculation had reported 99% with about 75% really in view |
| Inspect Room D for animals | Both horses reported from the doorway at 4 m (confidence 0.78 and 0.76). The robot stayed outside |

Logs: `2026-12-24_search_missing_object.log`, `…_explore_and_inspect.log`, `…_hidden_box_mission.log`, `…_search_without_room.log`, `…_detection_range.log` and `…_clock_throttle.log`.

Offline, the planner searched all six rooms 18 times per rule. The table is in [architecture.md](architecture.md#searching-what-was-seen-what-is-left-where-to-look-next).

## Sorting waste (24 and 25 December 2026)

`scripts/sorting_check.py` compares the robot's report with the true place and material of every item in the simulator. The robot has neither.

| Mission | In the right compartment | In a wrong one | Grasped on the first attempt | Left on purpose |
|---|---|---|---|---|
| **Room F, three runs**, the last one on the development machine: carton, paper ball, bottle, can, tin, jar | 6 of 6 each time | 0 | 18 of 18 | The green box, "not one of my four kinds of waste" |
| **Room C, two runs**: cardboard tube, flask, small bottle | 3 of 3, twice | 0 | 6 of 6 | The blue box |
| **Room C, final version, the tin put 1.5 cm beside the flask** | 4 of 4 | 0 | 4 of 4, the hand turned by 90° for the tin | The blue box |
| "Collect the plastic from Room C" | 1 of 1 | 0 | 1 of 1 | Paper, "not asked for", and the blue box |
| "What waste is in Room C?" (names it, touches nothing) | 3 of 3 named correctly | 0 | | The blue box |
| Room F, run stopped at the tin | 4 of 4 before the stop | 0 | 4 of 5 | The green box |
| Room F, run in which the mission node died | 3 of 3 before the crash | 0 | 3 of 3 | The green box |

All 7 objects of Room F and all 4 of Room C were found, 1 to 7 cm from their true places. The flask beside the tin was first listed 12 cm off, near enough to find it again. Room F took 15 minutes on the robot's clock, for a floor of 26 m² and six trips to the station. All complete runs together: 29 items, 29 in the right compartment, 29 grasped on the first attempt. Both failures and their causes are in the table [below](#failures-that-shaped-the-design).

![The sorting result of Room F](media/sorting_result.png)

**The network alone**, on pictures it had never seen: 92.9% of 364 real photos and 98.3% of 519 pictures of simulated items got the right material. Details in [training/README.md](../training/README.md).

**The finder alone** (`scripts/waste_studio.py --range-test`, 15 kinds of items):

| Distance | Items found |
|---|---|
| 0.6 to 2.4 m | 1311 of 1311 |
| 2.4 to 2.6 m | 92% |
| 2.6 to 2.8 m | 72% |
| 2.8 to 3.0 m | 55% |

Floor counts as searched only up to 2.4 m. In the same 180 pictures nothing was reported where nothing lay.

**Localisation where the old map had a gap.** 39% of Room C, the floor behind two cabinets, was missing from the map of 30 October. The same mission, with the robot's own position compared with the true one:

| Behind the cabinets of Room C | Old map, old noise values | New map, new noise values |
|---|---|---|
| Free floor missing from the map | 39% | 4% |
| Position error, median | 0.34 m | 0.06 m |
| Position error, largest | 0.38 m, and once lost by 1.9 m | 0.09 m |
| Mission | Phantom objects, a real one "no longer there", a cabinet touched | 3 of 3 items sorted |

Logs: `2026-12-25_final_version_development_machine.log`, `…_sorting_room_F.log`, `…_sorting_room_C.log`, `…_sorting_two_side_by_side.log`, `…_what_waste_is_in_room_C.log`, `…_collect_plastic_room_C.log`, `…_sorting_room_F_failed_runs.log`, `…_localisation_room_C.log`, `…_localisation_replay.log`, `…_hand_room_and_arm_stop.log`, `…_short_drives.log`, `…_slam_tour_52_stops.log` and `2026-12-24_waste_finder_range.log`.

**Something beside the object.** `scripts/hand_room_test.py` puts posts, 60 mm high, beside the food tin:

| Post | Result |
|---|---|
| Where a finger would land | Hand turned by 90°, tin taken at 3.0 N, no other contact |
| On both sides | Left alone: "no room for the hand". 0 N, tin moved 0 mm |
| Where a finger lands, but the camera may not report it | Finger touches the post, hand stops about 1 mm later and goes up |

**Emergency stop while the arm moves.** `scripts/estop_arm_test.py`: at rest within 1° of joint movement, a new command is refused, and after "resume" the arm works again.

## Failures that shaped the design

| What happened | Cause | Change |
|---|---|---|
| Over-force fault with a 43 N peak: a finger landed on the object | Camera data combined with an old arm pose, and an unstable finger position loop | Multi-threaded detectors, repeated camera correction, more finger damping |
| Object dropped in a doorway while carried by friction | It creeps down the pads as the base moves | Simulator lock for the carry by default. A drop is now detected and reported |
| After "resume", every grasp was refused | The mission node released its own stop but did not publish it | Stop and resume are always published on `/estop` |
| Every goal rejected after launch | Nav2 start-up lost a lifecycle reply under load, about 1 launch in 12 | Clear error message, and the test scripts relaunch. The cause is still open |
| The search expected 4 m² of new floor and got none | Large depth images were lost on the way, and the camera pose was read while the arm was still settling | The detector passes on a small copy, and poses are taken at the time stamp of the image |
| A box was pushed 1.6 m during a search | The lidar passes over 4 cm objects, and the chassis clears only 3.5 cm | Small objects seen by the depth camera became keep-out zones for Nav2 |
| The robot could not turn between two boxes | The keep-out zones already contained the robot's radius, and Nav2 added it again | Only the object itself was forbidden, the ring around it expensive. Not good enough, see the next line |
| A paper ball was pushed 0.9 m although the robot knew it was there | An expensive ring is no wall: with no other way free, the planner led straight through it | The objects are now a costmap layer below the inflation, with the same ring as a wall |
| The robot lost its position behind the cabinets of Room C (1.9 m off) and hit furniture | 39% of that room was missing from the map, and AMCL trusted the odometry so little that wrong matches could pull the position away | New map with a complete tour, realistic odometry noise |
| A bottle was left on the floor as "bird, 52%" | The animal detector has never seen a floor from 20 cm above | Two looks from different sides have to agree |
| A finger was pressed onto a food tin with 42 N | The tin's collision shape was a box with corners that nobody could see, and nothing stopped the hand on its way down | Round shapes for round things. The robot now checks a height map for room beside the object, and a finger that touches something stops the hand |
| The hand reported "stopped" and had pressed on for 46 mm. The emergency stop did not reach a moving arm either | MoveIt (Jazzy) accepts the cancellation of `ExecuteTrajectory`, but does not stop | The arm is stopped through `/trajectory_execution_event`: about 1 mm after the contact, and within 1° of joint movement after an emergency stop |
| Localisation shut down in the middle of a grasp, and time limits ran out | A simulator query used for checking took 13 s and nearly stopped the simulation; several limits counted wall-clock seconds | A query that takes 0.8 s; limits count on the robot's clock |
| The mission node died in the middle of a job ("InvalidHandle"), and the robot stood still without a word | For every search a subscription was created and destroyed. In rclpy (Jazzy) that kills the executor if it happens at the wrong moment: once in about 55,000 times in a test of its own, more often on a busy computer | All subscriptions stay for the life of the node. The command line reports it when the mission node is gone |
| The robot could not leave a gap between two cabinets ("Failed to make progress") | It stood 0.35 m from them, at the edge of what Nav2 calls a collision | Standing points keep 0.42 m |
| The search spent two minutes on one viewpoint although the robot stood 14 cm beside it | It had overshot the point next to a cabinet. The goal was behind it, and the controller neither turned nor reversed | A robot that has stood still for 4 s within 0.5 m of a viewpoint turns to the right direction and looks from there. The coverage map uses the true standing point anyway |
| An item was skipped at first: "could not drive there", with a free way of 0.6 m ahead | The controller stood still in front of the goal and used up all recoveries. A different controller setting did not cure it | After 4 s without movement the robot checks the straight way (map, camera, lidar) and drives the last part slowly itself. 40 of 40 short drives arrived, 2 of them this way |
| A mission was dropped at a door with "Nav2 returned status 6" | Nav2's planner had 20 ms to acknowledge a request. On a busy computer one reply came late, and Nav2 aborted the goal without a retry | `default_server_timeout` raised to 1000 ms |

## Known limits

**Main gaps**

- **No hardware.** Nothing here has run on a physical robot.
- **Simulated waste is easier than real waste.** The items are rigid, clean, at most 58 mm wide, and lie alone, two of them once side by side. Real waste is larger, crushed, dirty, wet, and lies in heaps.
- **The network has not seen photos from this robot's camera.** Its real-photo result comes from TrashNet: clean objects in front of a white board.
- **Clear glass and plastic** give good depth in the simulator, but often not in a real depth camera.
- Wet waste is not sorted. Paper covers paper and cardboard.

**Manipulation**

- The carry uses a Gazebo joint that locks the object to the gripper. It is added only after the force grasp and the lift check pass, but a real robot has no such lock. With friction only (`use_grasp_lock:=false`), 5 of 6 carries succeeded.
- A finger that touches something unseen stops at once, but the contact reaches 40 N, because nothing in the simulation gives way. The real pads have to be soft.
- Grip force is a physics-engine contact force. It has no noise, drift or hysteresis, unlike a real force pad.
- Floor deliveries land within about 15 cm of the drop-zone mark.

**Perception and safety**

- Floor behind furniture that no free standing point can see stays unseen. The robot reports it, but it cannot move furniture or look with the arm from another angle.
- The credited search range (2.9 m) was measured for 4 cm red, green and blue boxes in simulated light. Other objects and real light need their own measurement.
- The 5 m range credited to an animal inspection is an assumption. It has not been measured per species.
- An animal within 1.5 m ends the whole mission, also a search through several rooms.
- In colour missions objects are recognised by colour and size only.
- Two small objects that touch count as one.
- Whether an animal is told from waste was not tested with small animals.
- The animal detector covers ten animal classes, but only horses were tested.
- Animals are not watched for while the robot carries something, because the wrist camera then points at the floor.
- The Nav2 collision monitor's scan source is disabled. When enabled it blocked every motion command, and the cause has not been isolated.
- Nav2's controller sometimes stands still less than 1 m before a goal although the way is free (3 of 54 short drives). The robot notices it and drives the rest itself. Why the controller does it has not been isolated.
- The lidar passes over objects 4 cm tall. Nav2 avoids those that the wrist camera has seen, but not one that the robot meets for the first time while driving with the arm folded or with something in the gripper.

**Commands**

- English, with a fixed grammar. Only the sorting mission handles several objects in one command.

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

# with demo.launch.py running:
python3 src/amr_demo/scripts/detection_range_test.py                # at what distance is a 4 cm box still seen?
python3 src/amr_demo/scripts/coverage_check.py C out/roomC out/stop # is the claimed coverage of Room C true?
python3 src/amr_demo/scripts/sorting_check.py                       # after "sort the waste in Room F": is the report true?
python3 src/amr_demo/scripts/hand_room_test.py                      # what if something stands beside the object?
python3 src/amr_demo/scripts/estop_arm_test.py                      # does the emergency stop reach a moving arm?

# without a simulation:
python3 src/amr_demo/scripts/map_check.py                           # how true and complete is the map?
```

Options are set as environment variables, for example `GUI=true` to show Gazebo, or `X=3 Y=0 YAW=3.14` for a different start pose.
