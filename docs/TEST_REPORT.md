# Test report, 10 Nov 2026

All robot tests ran headless in Gazebo Harmonic inside the `ros2` container
(`gui:=false use_rviz:=false`), started from the corridor at (0, 0). Every end-to-end run
prints Gazebo ground truth before and after, so "success" below is checked against where
the objects really ended up, not only against what the robot reported. Logs:
`src/amr_demo/test_results/2026-11-10_*.log`; raw job output: `.agent/out/0NN_*.log`.

**Result: 7 of the 10 required tests pass in simulation. Tests 7 and 8 were not run and
Test 9 is verified only from the event onwards: all three need your webcam on macOS.**

| # | Test | Expected | Actual | Result | Evidence |
|---|---|---|---|---|---|
| 1 | Room B, red object -> Room E | Finds the red box among red/green/blue, grasps, places on the Room E table | Placed at (0.000, -4.549, 0.170) on the table; 183 s | PASS | `final_test1_test4_test6.log` |
| 2 | Room C, blue object -> Room A | Finds blue, delivers to Room A | On the Room A drop zone at (-6.05, 2.36); camera check 1 cm; 222 s | PASS | `final_test2_test3.log` |
| 3 | Room F, green object -> Room D | Finds green, delivers to Room D | On the Room D drop zone at (-6.08, -2.29); 260 s | PASS | `final_test2_test3.log` |
| 4 | Several objects in one room, pick the requested colour | In Room B (red, green, blue) takes only the green one | green_box_b moved to Room F; red and blue untouched in ground truth; 207 s | PASS | `final_test1_test4_test6.log` |
| 5 | Correct contact force while gripping | Measured pad force equals the commanded grip force, below the safe limit | Target 5.0 N: measured 4.88-4.99 N per finger at grasp, 5.0/5.0 N after the lift, peak 4.99 N (limit 6 N); 0 over-force events in the final runs. At 3 N target: 3.0-3.13 N | PASS (simulated contact force) | `grip:` lines in the same logs; `.agent/out/047, 052, 059` |
| 6 | Room with animals: recognise, alert | Stops outside, reports each animal with confidence and position | "2 animals have been identified (horse)", 0.89 and 0.75 (0.93 / 0.86 in an earlier run), positions (-7.5, -3.8) and (-4.5, -4.0) vs true (-7.7, -4.0) and (-4.4, -3.9); robot stayed in the doorway. Room A (no animals): "No animals detected ... scan result, not a guarantee" | PASS (horses only) | `final_test1_test4_test6.log` |
| 7 | Hand gestures through the desktop webcam | Fist, palm, victory, wave, circle recognised | **Not run.** The webcam program is written but could not be executed (needs macOS and your camera). Gesture logic: 14/14 unit tests with synthetic landmarks. Robot side with simulated events: greeting, acknowledgement, rotation (+1.06 rad measured), refusal while busy | NOT VERIFIED | `hri/test_gesture_logic.py`, `test9_test10_estop_gestures_cli_mission.log` |
| 8 | Enrolled face recognised locally, greeting | "Hello <name>" | **Not run** (same reason). The robot answers a simulated "recognized: Ayush" event with "Hello Ayush! I am online and ready for your commands." | NOT VERIFIED | same log |
| 9 | Emergency stop by fist gesture | Robot stops, mission aborts, nothing moves until "resume" | Simulated fist event during "Go to Room C": mission STOPPED, base velocity 0 four seconds later, next command refused, "resume" released it. The camera recognising a real fist is untested | PARTLY VERIFIED | same log |
| 10 | Full mission from one natural-language terminal command | "Go to Room C, find the blue object, pick it up and bring it to Room A." through `robot_cli` | Parsed, executed, blue_box_c in Room A at (-6.10, 2.38); 256 s (this run used friction carry) | PASS | same log |

Other checks: command parser 39/39 (`scripts/test_task_parser.py`); "Find the red object in
Room C" (none there) -> "no red object seen in Room C"; "Bring me the blue object" ->
"which room is the blue object in?"; "Return to the home position" -> arrived, 0.06 m;
"Tell me your current location" -> room/pose/state; baseline regression of the 2 Nov demo
before any change: SUCCESS 183 s.

## Failures on the way and what was done

| Run | What happened | Cause | Correction | Verified by |
|---|---|---|---|---|
| Grasp bench test (jobs 049, 050) | "over-force fault (peak 43 N)": a finger landed on top of the box | Two causes. (a) The detector's TF buffer ran seconds late, so each camera correction overshot by the size of the last arm move. (b) The finger position loop was a limit cycle (fingers wandered between 3 and 14 mm) | (a) multi-threaded executor in the detector nodes; camera fix repeated until it moves < 4 mm. (b) finger damping 2 -> 10 N s/m, lower gains, 68 mm opening | Second camera fix now moves the target 0-1 mm; 0 over-force events since |
| Place with the old lock (job 047) | 17 and 99 N spikes when the object was released | Gazebo computes no contact for a locked box: the force-controlled fingers closed into it, then the lock opened | Fingers frozen at the grasp gap while locked; release stops 2 mm above the surface | Jobs 069, 070: 0 over-force events |
| Friction carry (job 068, Test 2) | Blue object dropped in the Room A doorway; next mission refused ("already holding") | Object creeps down the pads while the base drives (5 N per finger); stale "holding" flag | Default back to the simulator lock for the carry; flag cleared after a reported drop | Jobs 069, 070 |
| E-stop run 1 (job 064) | After "resume" every grasp failed: "emergency stop active" | The executive released its own stop but did not publish it; the gripper never heard | Executive publishes `/estop` on stop and resume | Job 066 |
| E-stop run 2 (job 065) | Every goal "rejected by Nav2" | Nav2 bring-up failed at launch (AMCL lifecycle reply lost under load) | Clear error message; test scripts relaunch. Root cause not removed | 1 failure in about 12 launches |
| CLI (jobs 062-066) | `robot_cli` crashed at start, then "Return to the home position" returned at once | A method named `handle` shadowed an rclpy attribute; "position" was treated as a status question | Renamed; the CLI classifies commands with the same parser as the robot | Job 067 |
