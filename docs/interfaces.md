# ROS 2 interfaces

Everything a client such as a terminal or an app needs is in the first table. The rest is internal.

## Client API

| Name | Type | Direction | Meaning |
|---|---|---|---|
| `/execute_task` | action `amr_interfaces/ExecuteTask` | client -> robot | `command` (plain English) -> feedback `state`, `detail` -> result `success`, `message`, `task_json` |
| `/task_command` | `std_msgs/String` | client -> robot | Same text entry without feedback (for a speech-to-text node) |
| `/estop` | `std_msgs/Bool`, latched | any -> robot | `true` = emergency stop, `false` = release. Highest priority. Stops base and arm, the gripper keeps holding |
| `/robot_state` | `std_msgs/String` JSON, latched, 1 Hz | robot -> client | `location, pose, state, detail, busy, holding, estop, coverage, hazards` |
| `/task_status` | `std_msgs/String` | robot -> client | `STATE: detail` stream |
| `/safety/alerts` | `std_msgs/String` JSON | robot -> client | `{type, room, text, detections[]}` |
| `/coverage/floor` | `nav_msgs/OccupancyGrid`, latched | robot -> client | Floor seen (1) and left (98) in the rooms being searched. RViz colour scheme `costmap` |
| `/coverage/status` | `std_msgs/String` JSON, latched | robot -> client | Per room: `percent, seen_m2, left_m2, searching, left: [[m2, x, y]]` |
| `/waste/report` | `std_msgs/String` JSON, latched | robot -> client | One entry per object: `x, y, status, material, p, size, compartment, confirmed, note` |
| `/waste/markers` | `visualization_msgs/MarkerArray`, latched | robot -> client | The same as coloured markers for RViz |
| `/waste/debug_image` | `sensor_msgs/Image` | robot -> client | Wrist camera with the small objects and their materials |
| `/hri/events` | `std_msgs/String` JSON | robot -> client | `{event, say}` from gestures and face events |
| `/detector/debug_image` | `sensor_msgs/Image` | robot -> client | Wrist camera with colour detections |
| `/safety/debug_image` | `sensor_msgs/Image` | robot -> client | Wrist camera with animal detections |

**Mission states:** `PARSING, PARSED, NAV_TO_SOURCE, NAVIGATING, SEARCH, FOUND, APPROACH_OBJECT, IDENTIFY, PICK, PICK_RETRY, PICKED, NAV_TO_STATION, DOCK, DROPPED, ITEM, NAV_TO_DESTINATION, APPROACH_SURFACE, ALIGNED, PLACE, PLACED, VERIFY, SCAN, ALERT, DONE, FAILED, STOPPED, REPLY`.

**Commands understood** (all variants are in `src/amr_demo/test/test_task_parser.py`)

```text
go to Room X
find the <red|green|blue> object [in Room X]
explore Room X | explore all rooms
what is left to cover
pick up the <colour> object [from Room X] and deliver it to Room Y [on the table]
sort the waste [in Room X]
collect the <paper|plastic|metal|glass> from Room X
what waste is in Room X
go to Room X and inspect for animals
where are you
show me what your camera sees
stop
resume
return to the home position
```

## Internal interfaces

| Name | Type | Publisher / server | Used by |
|---|---|---|---|
| `/navigate_to_pose` | action `nav2_msgs/NavigateToPose` | Nav2 | executive |
| `/compute_path_to_pose` | action `nav2_msgs/ComputePathToPose` | Nav2 | executive: is there a way, without moving? |
| `/manipulation/pick` | srv `amr_interfaces/PickObject` | manipulation_server | executive |
| `/manipulation/place` | srv `amr_interfaces/PlaceObject` | manipulation_server | executive |
| `/manipulation/arm_pose` | srv `amr_interfaces/SetArmPose` (`tuck, look, scan, survey, survey_far, candle, over, over_left, over_right, drop`) | manipulation_server | executive |
| `/manipulation/release` | srv `std_srvs/Trigger` | manipulation_server | executive: open the gripper over a compartment |
| `/manipulation/status` | `std_msgs/String` JSON, latched | manipulation_server | executive (backup for lost service replies) |
| `/gripper/grasp` | srv `amr_interfaces/GripperCommand` (`grasp, open, status`) | gripper_force_controller | manipulation_server |
| `/gripper/position_command` | `std_msgs/Float64MultiArray` | arm_client | gripper_force_controller |
| `/gripper/force` | `std_msgs/Float32MultiArray` [left N, right N] | gripper_force_controller | anyone |
| `/gripper/state` | `std_msgs/String` JSON, latched | gripper_force_controller | executive, apps |
| `/gripper/force_raw` | `std_msgs/Float32MultiArray` | future hardware force-sensor driver | gripper_force_controller (`force_source:=topic`) |
| `/gripper/left_contacts`, `/gripper/right_contacts` | `ros_gz_interfaces/Contacts` | Gazebo contact sensors | gripper_force_controller (simulation) |
| `/gripper_controller/commands` | `std_msgs/Float64MultiArray` finger forces (N) | gripper_force_controller | ros2_control |
| `/perception/target_colour` | `std_msgs/String`, latched | executive | colour_object_detector |
| `/perception/items` | `std_msgs/String` JSON | waste_detector | executive. Every small object: position, size, direction, probabilities |
| `/perception/target_item` | `geometry_msgs/PointStamped`, latched | executive | waste_detector: the object to follow (NaN = none) |
| `/perception/surroundings` | `nav_msgs/OccupancyGrid`, 5 mm cells | waste_detector | manipulation_server: height in mm of everything around the object in front of the hand, -1 = not seen |
| `/perception/look_inside` | `std_msgs/Float32MultiArray`, latched | executive | waste_detector: box in front of the robot in which to count pixels |
| `/detected_object`, `_odom`, `_base` | `geometry_msgs/PoseStamped` | colour_object_detector or waste_detector | executive, manipulation_server |
| `/perception/objects` | `std_msgs/String` JSON | colour_object_detector | apps |
| `/safety/detections` | `std_msgs/String` JSON | hazard_detector | executive |
| `/coverage/low_objects` | `nav_msgs/OccupancyGrid`, latched | executive | both Nav2 costmaps. Small objects that the lidar passes over |
| `/perception/looked`, `/perception/items_looked`, `/safety/looked` | `sensor_msgs/Image` 32FC1, 160 x 120 | the three detectors | executive (floor coverage). Depth of the frame just examined, used only during a search |
| `/clock_raw` | `rosgraph_msgs/Clock` | Gazebo bridge | clock_throttle, which publishes `/clock` in 5 ms steps |
| `/camera/image`, `/camera/depth_image`, `/camera/camera_info` | sensor_msgs | Gazebo wrist RGB-D camera | detectors |
| `/scan`, `/odom`, `/cmd_vel`, `/tf`, `/joint_states` | standard | Gazebo / ros2_control | Nav2, executive |

## Transforms

`map -> odom -> base_footprint -> base_link -> ... -> link6 -> {tcp, camera_link -> camera_optical_frame, finger_left, finger_right}`, `base_link -> laser_frame`.

## Webcam link

TCP port 8765, one JSON object per line. The webcam program is the server and `hri_bridge` connects to it.

Webcam program -> robot: `{"type":"gesture","name":"fist|open_palm|victory|wave|circle_cw|circle_ccw","confidence":0.9}`, `{"type":"face","event":"present|absent|recognized","name":"..."}`

Robot -> webcam program: `{"say":"..."}`.
