# Architecture

How the three tasks are built. [`RESULTS.md`](RESULTS.md) shows how they ran.

- [Design principles](#design-principles)
- [System overview](#system-overview)
- [Task 1: map generation](#task-1-map-generation)
- [Task 2: localization and station discovery](#task-2-localization-and-station-discovery)
- [Task 3: pick and place](#task-3-pick-and-place)
- [ROS interfaces](#ros-interfaces)
- [Known limitations](#known-limitations)

## Design principles

| Principle | What follows from it |
|---|---|
| One launch file per task | A single command starts the simulation, the navigation, the perception and the node of the task. |
| ROS as it is meant to be used | The nodes talk through topics, actions and services, and never call them through a shell command. Processes are started by launch files only. |
| No hardcoded stations or cubes | The station poses and the grasp come from ArUco detections at run time. Only the release at the place station is a fixed sequence, see [Manipulation](#manipulation). |
| No knowledge of the world | Viewpoints for the search are drawn from the live map, so the search is not tied to one world. |

## System overview

### The chain of results

Each task saves a file that the next one reads, so they run in order:

```mermaid
graph LR
    T1["Task 1<br/>autonomous mapping"] -->|"map.pgm, map.yaml<br/>194 × 224 cells of 5 cm"| T2["Task 2<br/>localize, find the stations"]
    T2 -->|"found_markers.yaml<br/>a pose for each station"| T3["Task 3<br/>pick and place"]
    T1 -.->|"the same map, loaded by Nav2"| T3
```

`task3_pick_place.py` reads `~/tiago_ws/found_markers.yaml` in the state `INIT` and drives to
the poses in it, so it never has to detect the station markers itself. Without the file it
stops there.

### Nodes and data flow

```mermaid
graph TD
    subgraph SIM["Gazebo simulation"]
        TIAGO["TIAGo<br/>base, 7-DoF arm, gripper"]
        LA["IFRA Link Attacher plugin"]
    end

    subgraph PERC["Perception"]
        AR1["aruco_ros marker_publisher<br/>25 cm markers, Task 2"]
        AR2["aruco_ros marker_publisher_cubes<br/>7 cm markers, Task 3"]
    end

    subgraph NAV["Mapping and navigation"]
        EXP["explore_lite<br/>Task 1"]
        SLAM["SLAM Toolbox<br/>Task 1"]
        AMCL["map server and AMCL<br/>Tasks 2 and 3"]
        BT["Nav2<br/>planner and controller"]
    end

    subgraph OURS["Nodes of this project"]
        T2["task2_navigator.py"]
        T3["task3_pick_place.py"]
    end

    TIAGO -->|"/head_front_camera/rgb/image_raw"| AR1
    TIAGO -->|"/head_front_camera/rgb/image_raw"| AR2
    TIAGO -->|"/scan_raw"| SLAM
    TIAGO -->|"/scan_raw"| AMCL
    TIAGO -->|"/scan_raw"| T2
    AR1 -->|"/aruco_station/markers"| T2
    AR2 -->|"/aruco_cubes/markers"| T3
    AMCL -->|"/amcl_pose, /map"| T2
    AMCL -->|"/amcl_pose"| T3
    SLAM -->|"/map"| EXP
    EXP -->|NavigateToPose| BT
    T2 -->|NavigateToPose| BT
    T3 -->|NavigateToPose| BT
    T3 -->|"AttachLink, DetachLink"| LA
    BT -->|"/nav_vel"| TIAGO
    T2 -->|"FollowJointTrajectory, cmd_vel"| TIAGO
    T3 -->|"FollowJointTrajectory, cmd_vel"| TIAGO
```

### Topic relays

The TIAGo workspace and Nav2 use different names for the same topics. The launch files start
`topic_tools relay` processes instead of changing the packages:

| From | To | Why | Tasks |
|---|---|---|---|
| `/mobile_base_controller/odom` | `/odom` | Nav2 expects the standard odometry topic | 1, 2, 3 |
| `/nav_vel` | `/mobile_base_controller/cmd_vel_unstamped` | From the velocity output of Nav2 to the base controller | 1, 2, 3 |
| `/scan_raw` | `/scan` | Laser source of the Nav2 costmaps | 2, 3 |

### Launch sequence

Each stage needs the topics and TF frames of the one before it, so the launch files delay the
stages with `TimerAction`. `navigation.launch.py` holds what Tasks 2 and 3 have in common:
Gazebo, the relays and Nav2.

| Stage | Task 1 | Task 2 | Task 3 |
|---|---|---|---|
| Gazebo and TIAGo | 0 s | 0 s | 0 s |
| Fold the arm | 20 s | in the node | in the node |
| Topic relays | 25 s and 30 s | 5 s | 5 s |
| Nav2 | 40 s, with SLAM | 15 s, with the saved map | 15 s, with the saved map |
| Marker detector | none | 25 s, 25 cm markers | 25 s, 7 cm markers |
| Task | 55 s, `explore_lite` | 35 s, `task2_navigator.py` | 50 s, `task3_pick_place.py` |
| Map saver | 475 s | none | none |

Task 3 waits until 50 s because AMCL needs a settled TF tree for the global localization.

## Task 1: map generation

`explore_lite` picks frontiers on the occupancy grid of SLAM Toolbox and sends them to Nav2 as
`NavigateToPose` goals until none remains. The launch file then runs `map_saver_cli`.

The arm is folded at 20 s, before the exploration begins. In its default pose the arm of TIAGo
stands in the view of the base laser. That paints obstacles into the map that do not exist, and
the choice of frontiers jumps back and forth. The joint positions
`[2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]` keep it clear of the laser plane.

The result is a grid of 5 cm cells with the origin `[-3.49, -8.24, 0]`, in [`../maps/`](../maps).

## Task 2: localization and station discovery

`scripts/task2_navigator.py`, started by the launch file under the node name `task2_navigator`.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> LOCALIZE: robot moved to its start pose, arm folded
    LOCALIZE --> DISCOVER_PICK: AMCL converged, or 150 s over
    DISCOVER_PICK --> GOTO_PICK: marker 26 confirmed
    GOTO_PICK --> DISCOVER_PLACE: station reached
    DISCOVER_PLACE --> GOTO_PLACE: marker 238 confirmed
    GOTO_PLACE --> DONE: station reached
    DONE --> [*]: found_markers.yaml written

    DISCOVER_PICK --> DISCOVER_PICK: next viewpoint
    DISCOVER_PLACE --> DISCOVER_PLACE: next viewpoint
```

A marker counts whenever it is seen. If the place marker turns up while the robot looks for the
pick station, the state `DISCOVER_PLACE` ends at once later on.

### Global localization

The launch file moves the robot away from the place where the mapping began, so AMCL has to
solve the global problem. The node calls `/reinitialize_global_localization`, which spreads the
particles over the whole map, and then waits for a measurement and not for a time: the
covariances of AMCL have to fall below 0.07 for x and y and below 0.15 for yaw.

Meanwhile the robot turns at 0.4 rad/s, and after every full turn it drives for 1.5 s at
0.15 m/s, forwards and backwards by turns. In a symmetric corridor the scan looks the same from
several poses, and turning on the spot does not change that. The short drives do.

After the first 2.5 turns the node checks every 40 s whether the sum of the covariances has
fallen by 30 % since the last check. If not, it spreads the particles again. After 150 s it goes
on without convergence.

### Search

Viewpoints are drawn at random from the free cells of `/map`:

| Constraint | Value |
|---|---|
| Distance from any cell that is not free | 0.80 m |
| Distance between viewpoints | 2.00 m |
| Distance from viewpoints of earlier patrols | 1.50 m |
| Distance from places where the robot got stuck | 1.50 m |
| Viewpoints per patrol | 8 |
| Draws | up to 400, then 400 more with half of the earlier viewpoints forgotten |

If 8 viewpoints cannot be found like that, the rest are any free cells. At the end of a patrol a
new one is drawn, so the search does not run out of targets.

A marker on a side surface never enters the picture of a camera that looks straight ahead. At
each viewpoint the robot therefore looks around before it drives on:

| Step | Motion | Duration |
|---|---|---|
| Turn | The base turns at 0.25 rad/s, head at −0.05 rad pitch | `2π / 0.25 × 1.15`, about 29 s |
| Scan left | The head pans to +0.4 rad (23°) | 1.5 s |
| Scan right | The head pans to −0.8 rad (46°) | 1.5 s |

### Detection filter

ArUco detection has false positives, most of all at flat angles. A station is confirmed when the
detections pass these limits:

| Limit | Value |
|---|---|
| Range | 0.30 m to 6.00 m |
| Height above the floor | 0.00 m to 2.20 m |
| Detections that agree | 3 |
| Distance from their mean | 0.50 m |

### Pose in front of a station

The goal is not the marker itself but the point 0.60 m from it on the line to the robot, with the
robot facing the marker. The robot saw the marker from that side, so the side is free of walls.
PyKDL carries the detection from `base_footprint` to `map`. Only if the position of the robot is
still unknown does the normal of the marker give the direction instead.

The drive ends early once the robot is within 1.20 m of the marker.

### Reaction to obstacles

The recovery of Nav2 does not cover every case in cluttered rooms, so the node also watches
`/scan_raw` itself:

| Parameter | Value |
|---|---|
| Watched sector | ±32° around the front |
| Distance that counts as blocked | 0.40 m |
| Scans in a row | 3 |

When the front is blocked, the node cancels the Nav2 goal and stops. The rest depends on the
space behind the robot:

- With 0.50 m or more behind it, the robot backs up for 1.2 s. Every third time in a row it then
  also turns for 3 s in a random direction.
- With less, it turns to the clearest of 12 sectors and, if the way there is free, drives
  forwards for 1 s. The place is remembered, and new viewpoints keep away from it.

After that the state goes on and sends its goal again.

### Saved station poses

At the end the node writes both poses to `found_markers.yaml`. These are the poses in front of
the stations and not those of the markers. From the recorded run:

```yaml
marker_26:   { x: 1.2259, y: -1.9627, z: 0.0, qz: -0.1985, qw: 0.9801 }   # pick
marker_238:  { x: 1.2921, y: -7.1602, z: 0.0, qz:  0.8997, qw: -0.4365 }  # place
```

## Task 3: pick and place

`scripts/task3_pick_place.py`, started by the launch file under the node name
`pick_place_navigator`.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> LOCALIZE: arm folded, station poses loaded
    LOCALIZE --> GOTO_PICK: AMCL converged, or 150 s over
    GOTO_PICK --> DISCOVER_CUBE: station reached
    DISCOVER_CUBE --> GRASP: cube detected
    GRASP --> GOTO_PLACE: gripper closed, arm folded
    GOTO_PLACE --> PLACE: station reached
    PLACE --> GOTO_PICK: next cube
    PLACE --> DONE: both cubes placed
    DONE --> [*]
```

Every state can also end in `DONE` when a step fails, see [Failures](#failures).

### Cube detection

The error of an ArUco pose grows with the difference between the configured and the real size of
the marker, so one detector cannot serve both sizes. Each task starts its own:

| Task | Node | `marker_size` | `reference_frame` | Output |
|---|---|---|---|---|
| 2 | `marker_publisher` | 0.25 | `base_footprint` | `/aruco_station/markers` |
| 3 | `marker_publisher_cubes` | 0.07 | `base_footprint` | `/aruco_cubes/markers` |

The arm needs the cube relative to the robot, and `base_footprint` gives just that, without a
detour through `map`.

In `DISCOVER_CUBE` the base turns on the spot at 0.35 rad/s in one direction, with the head at
−0.55 rad pitch, until the marker of the cube is confirmed. The limits are tighter than for the
stations, because the arm acts on the result:

| Limit | Value |
|---|---|
| Range | 0.15 m to 2.00 m |
| Detections that agree | 2 |
| Distance from their mean | 0.05 m |
| Search time | 20 s, about 400° of turning |

The detection ignores every marker except the one of the current cube. `CUBE_SEQUENCE = [63, 582]`
sets the order: after `PLACE` the index moves on and the same states run for the next cube.

### Manipulation

The node moves the joints through one `FollowJointTrajectory` client each for the arm, the torso,
the gripper and the head:

| Phase | Torso | Head pitch | Gripper |
|---|---|---|---|
| Driving to a station | 0.10 m after the first grasp | −0.35 rad | unchanged |
| Cube search | unchanged | −0.55 rad | unchanged |
| Grasp | 0.20 m, then 0.10 m | −0.55 rad | 0.044 m, then 0.030 m |
| Place | 0.20 m, 0.30 m, then 0.10 m | −0.35 rad | 0.030 m, then 0.044 m |

Two sets of arm joint positions are the basis of all motions:

```python
ARM_FOLD   = [2.60, -1.50,  0.60, 2.00, 1.20, -1.39, 2.00]  # for driving
BASE_REACH = [1.44,  0.50, -0.40, 1.20, 0.60, -0.30, 2.00]  # over the table
```

**The pick follows the detection.** `_calculate_arm_position_from_cube()` turns the position of
the cube in `base_footprint` into the joints 1, 2, 3 and 5. The others stay at `BASE_REACH`:

```python
positions[0] = clamp( 1.0 + (x - 0.3) * 1.2,  0.8,  2.0)
positions[1] = clamp( 0.3 + y * 1.2,         -0.5,  0.9)
positions[2] = clamp(-0.4 + z * 0.3,         -0.6, -0.1)
positions[4] = clamp( 0.5 + z * 0.2,          0.3,  0.7)
```

This is a linear fit that was found by trial on this arm, not inverse kinematics. MoveIt runs in
the simulation, but nothing here uses it to plan. From there joint 3 lowers the gripper by
0.05 rad, the gripper closes, `/ATTACHLINK` joins the cube to it, and the arm folds.

**The place is a fixed sequence.** From the pose in front of the station the robot raises the
torso, reaches out to `BASE_REACH`, lowers joint 3 by 0.10 rad, raises the torso to 0.30 m, turns
the base 120° to the left, opens the gripper, calls `/DETACHLINK`, lifts and folds the arm and
lowers the torso. The turn brings the cube over the table. This works because the robot always
stops at the same pose, but it is the weakest part of the design.

### Grasping

The gripper really closes, on both finger joints, before the Link Attacher joins the cube to it,
and it opens before the link is taken away. Friction and other physics parameters of the
simulation are unchanged. If the Link Attacher does not answer or refuses, the node logs that and
goes on with what the closed gripper holds by friction.

### Threads

The node runs on a `MultiThreadedExecutor` with a `ReentrantCallbackGroup`. The state machine
waits for each motion to end, and in the meantime the AMCL and marker callbacks and the answers
of the action servers have to get through.

### Failures

A motion or a drive that fails is tried three times (`MAX_ATTEMPTS`). If the third attempt also
fails, or if the cube does not turn up or the station poses are missing, the node logs the reason
and goes to `DONE`. The last line of the log is `TASK 3 COMPLETE.` or, for example,
`TASK 3 ABORTED: 1 of 2 cubes placed.` The torso is an exception: it only helps the arm, so the
sequence goes on without it.

## ROS interfaces

### Subscribed topics

| Topic | Type | Task |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | 2 |
| `/scan_raw` | `sensor_msgs/LaserScan` | 2 |
| `/aruco_station/markers` | `aruco_msgs/MarkerArray` | 2 |
| `/aruco_cubes/markers` | `aruco_msgs/MarkerArray` | 3 |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 2, 3 |

### Published topics

| Topic | Type | Task |
|---|---|---|
| `/mobile_base_controller/cmd_vel_unstamped` | `geometry_msgs/Twist` | 2, 3 |

### Action clients

| Action | Type | Task |
|---|---|---|
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | 2, 3 |
| `arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 2, 3 |
| `head_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 2, 3 |
| `torso_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 3 |
| `gripper_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 3 |

### Service clients

| Service | Type | Task |
|---|---|---|
| `/reinitialize_global_localization` | `std_srvs/Empty` | 2, 3 |
| `/ATTACHLINK` | `linkattacher_msgs/AttachLink` | 3 |
| `/DETACHLINK` | `linkattacher_msgs/DetachLink` | 3 |

### Parameters of Task 2

| Parameter | Default | Meaning |
|---|---|---|
| `head_pitch_nav` | −0.35 | Head pitch while the robot localizes itself and drives to a viewpoint, in rad |
| `head_pitch_search` | −0.05 | Head pitch while it searches and drives to a station, in rad |
| `test_teleport` | `false` | Move the robot in Gazebo at the start. The launch file sets it to `true` |
| `test_teleport_x`, `_y`, `_yaw` | 0.0 | The start pose, in the world frame of Gazebo |
| `test_teleport_model` | `tiago` | Name of the robot's model in Gazebo |

## Known limitations

- **The map of Task 1 is saved after a fixed 475 s**, not when `explore_lite` has finished. The
  exploration of the recorded world ends well before that. A larger world needs a later time, or
  a saver that waits for the message `All frontiers traversed`.
- **The time of the search in Task 2 varies.** The viewpoints are random, and with bad luck the
  marker is in the last one.
- **The release in Task 3 is open loop.** It relies on the robot always stopping at the same pose
  in front of the table. A table of another height or depth needs new values. The next step would
  be to compute the drop point from the marker, as the pose in front of the station already is.
- **Task 3 times its turns with the clock of the computer.** When the simulation runs slower than
  real time, the robot turns less than the commanded 120° and 400°. The recorded runs, at a
  real-time factor of 0.4 to 0.8, include this effect.
- **There is no inverse kinematics.** The fit from the cube to the joints was found by trial on
  this arm and does not carry over to another one.
- **The grasp is not checked.** The gripper closes to a fixed width, and the Link Attacher joins
  the cube to it at whatever distance the two have.
- **The arm reaches from above onto a level surface.** Cubes on a slope, or at a height that the
  torso cannot make up for with its 0.10 m to 0.30 m, are not handled.
- **The robot fell over at the end of one recorded run**, after `TASK 3 COMPLETE.` had been
  logged. It folds the arm while the torso is still raised, which seems to be close to the limit
  of its stability. Lowering the torso first would remove the risk.
- **The reaction to obstacles can work against the recovery of Nav2** in tight corners. The random
  turn after every third time in a row (`MAX_CONSECUTIVE_EMERGENCIES`) is there to break that
  loop.
