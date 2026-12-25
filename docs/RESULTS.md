# Results

What the robot did in the recorded runs, without teleoperation.
[`ARCHITECTURE.md`](ARCHITECTURE.md) explains how it works.

| Task | Goal | Outcome |
|---|---|---|
| 1: map generation | Map all rooms without help | Complete map, the exploration ended by itself |
| 2: navigation | Localize from an unknown pose, find both stations and drive to them | Both found and reached, poses saved |
| 3: pick and place | Carry cube 63 and then cube 582 to the place station | Both grasped, carried and placed |

- [Task 1: map generation](#task-1-map-generation)
- [Task 2: localization and station discovery](#task-2-localization-and-station-discovery)
- [Task 3: pick and place](#task-3-pick-and-place)
- [Requirements](#requirements)
- [Run times](#run-times)

The pictures of Task 2 show the launch file at work. For those of Tasks 1 and 3 the same nodes
were started from separate terminals.

## Task 1: map generation

### The exploration ends by itself

`explore_lite` drove to every frontier and stopped. The warning
`All frontiers traversed/tried out, stopping.` is its normal end and not an error.

![Log of explore_lite with the message that all frontiers are traversed](images/task1_exploration_complete.png)

### Map and world

Walls, doorways and the feet of the furniture are where they are in Gazebo. The picture was
taken while the map was used for navigation: the coloured bands along the walls are the costmap,
the green arrows are the particles of AMCL.

![RViz with the map, next to the same rooms in Gazebo](images/task1_map_vs_world.png)

### The saved map

The map covers all rooms and both corridors, with cells of 5 cm and the origin
`[-3.49, -8.24, 0]`. The files are [`map.pgm`](../maps/map.pgm) and
[`map.yaml`](../maps/map.yaml). In this picture AMCL is still localizing the robot, so its
particles lie in several groups.

![The whole map in RViz, with the costmap and the particles of AMCL](images/task1_slam_map.png)

## Task 2: localization and station discovery

### Start from an unknown pose

The robot starts away from the place where the mapping began.
`/reinitialize_global_localization` spreads the particles over the whole map. The first
covariances, 6.9973 for x, 8.9269 for y and 9.8416 for yaw, say that the pose is unknown.

![Log of AMCL starting with a uniform distribution, next to the robot in Gazebo](images/task2_global_localization.png)

### Convergence

While the robot turns and drives a little, the covariances fall below the limits of 0.07 for x
and y and 0.15 for yaw. The node goes on to `DISCOVER_PICK`.

![Log with the falling covariances and the change to DISCOVER_PICK](images/task2_amcl_converged.png)

The values from the log of this run, in seconds of real time:

| Time | cov x | cov y | cov yaw |
|---|---|---|---|
| 0 s | 6.9973 | 8.9269 | 9.8416 |
| before 147 s | 0.5909 | 0.4527 | 0.0847 |
| 147 s | 0.3328 | 0.2588 | 0.0657 |
| 152 s | 0.1779 | 0.1495 | 0.0549 |
| 157 s | 0.1467 | 0.1289 | 0.0530 |
| 166 s | 0.0610 | 0.0618 | 0.0458 |

### Both stations found

The search found marker 26 at the pick station and marker 238 at the place station, and the
robot drove to both.

![Log with TASK 2 COMPLETE and the path of the saved file, next to the robot in Gazebo](images/task2_complete.png)

The saved poses are the ones in front of the stations, in
[`found_markers.yaml`](../maps/found_markers.yaml):

| Marker | Station | x | y | qz | qw |
|---|---|---|---|---|---|
| 26 | pick | 1.226 | −1.963 | −0.198 | 0.980 |
| 238 | place | 1.292 | −7.160 | 0.900 | −0.436 |

## Task 3: pick and place

### Cube 63 grasped

The arm reaches for the detected cube and goes down by a fixed step, the gripper closes, and the
Link Attacher joins the cube to it. Then the arm folds for the drive.

![Log with Cube 63 attached, next to the robot at the pick station](images/task3_grasp_cube63.png)

### Reaching for cube 582

The second round, just as the gripper starts to close. The position of the arm follows from the
marker on the cube. The cube is still a little way in front of the fingers here. The link is made
all the same, which is one of the [known limitations](ARCHITECTURE.md#known-limitations).

![The arm over the pick table with cube 582 in front of the gripper](images/task3_arm_reach.png)

### At the place station

The robot in front of the place station, with its arm folded and a cube already on the table.

![Robot at the place station with one cube on the table](images/task3_place_station.png)

### Cube 63 placed

After the release the robot folds its arm, lowers the torso and drives back for cube 582. The
goal in the log, (1.23, -1.96), is the pose that Task 2 saved for the pick station.

![Log of the way back to the pick station, next to cube 63 on the table](images/task3_cube63_placed.png)

### Both cubes placed

![Log with Cube 582 detached and TASK 3 COMPLETE](images/task3_complete.png)

## Requirements

What the project had to fulfil, and how it does:

| Requirement | Fulfilled |
|---|---|
| One launch file for each of the three tasks | Yes: `task1_mapping`, `task2_navigation`, `task3_pick_place` |
| Standard ROS mechanisms, no topics or services through shell commands in the nodes | Yes: topics, actions and services |
| The gripper visibly opens and closes | Yes: both finger joints move between 0.044 m and 0.030 m |
| Gripper and cube aligned before the Link Attacher is used | Roughly: the arm follows the detected cube, but the node does not check the distance |
| Friction and physics of the simulation unchanged | Yes |
| No hardcoded pick and place positions | Partly: the stations and the grasp come from the markers, the release is a fixed sequence ([details](ARCHITECTURE.md#manipulation)) |
| Cube 63 first, then cube 582 | Yes |
| The map fits the world from another start pose | Yes: AMCL converged, see [Convergence](#convergence) |

## Run times

Measured on the development machine, where Gazebo ran at 0.4 to 0.8 of real time:

| Task | Real time |
|---|---|
| 1: mapping | about 8 min, the map is saved 475 s after the launch |
| 2: localization and stations | about 9 min |
| 3: pick and place of both cubes | about 12 min |

The search in Task 2 draws its viewpoints at random, so its time varies from run to run. AMCL
converged in every run.
