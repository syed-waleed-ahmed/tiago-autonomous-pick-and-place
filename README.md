# TIAGo: autonomous mapping, navigation and pick and place

A simulated PAL Robotics TIAGo robot maps an unknown indoor environment, finds its own
position from an unknown start pose, looks for the pick and the place station by their ArUco
markers, and carries two cubes from one to the other. There is no teleoperation, and no
coordinate of a station or a cube is written into the source. It is the final project of the
course Autonomous and Mobile Robotics in the M.Sc. Automation Engineering, University of
Bologna.

[![CI](https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/actions/workflows/ci.yml/badge.svg)](https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![Gazebo Classic](https://img.shields.io/badge/Gazebo-Classic-FF7300)
![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache%202.0-D22128)](LICENSE)

[Architecture](docs/ARCHITECTURE.md) ·
[Results](docs/RESULTS.md) ·
[Lessons learned](docs/LESSONS.md) ·
[Changelog](CHANGELOG.md) ·
[Contributing](CONTRIBUTING.md)

![The map from Task 1 in RViz, next to the simulated rooms with the robot in Gazebo](docs/images/task1_map_vs_world.png)

| Part | What the project uses |
|---|---|
| Robot | TIAGo: differential base, 7-DoF arm, parallel gripper, RGB-D head camera |
| Software | ROS 2 Humble, Gazebo Classic, Nav2, SLAM Toolbox, `explore_lite`, `aruco_ros` |
| Language | Python 3.10 (`rclpy`) |

## Contents

- [What the robot does](#what-the-robot-does)
- [Results](#results)
- [Repository layout](#repository-layout)
- [Setup](#setup)
- [Running](#running)
- [Design](#design)
- [Challenges](#challenges)
- [Academic integrity](#academic-integrity)
- [Contributing](#contributing)
- [Security](#security)
- [Authors](#authors)
- [License](#license)

## What the robot does

### Task 1: map generation

`explore_lite` sends the robot to one frontier of the SLAM Toolbox map after the other, with
Nav2 as the driver, until no frontier remains. The arm is folded first. Otherwise it stands in
the view of the base laser and appears in the map as an obstacle.

`map_saver_cli` saves the map 475 s after the launch, not when the exploration ends. In the
recorded world the exploration ends well before that; a larger world needs a later time (see
[Known limitations](docs/ARCHITECTURE.md#known-limitations)).

**Output:** `~/tiago_ws/map.pgm` and `~/tiago_ws/map.yaml`. The map of the recorded run is
[`maps/map.pgm`](maps/map.pgm) with [`maps/map.yaml`](maps/map.yaml): 194 × 224 cells of 5 cm.

### Task 2: localization and station discovery

The robot starts away from the place where the mapping began, so it has to solve global
localization before anything else. It then searches the map for two 25 cm ArUco markers, ID 26
at the pick station and ID 238 at the place station, and drives to a pose in front of each.

```text
INIT → LOCALIZE → DISCOVER_PICK → GOTO_PICK → DISCOVER_PLACE → GOTO_PLACE → DONE
```

**Output:** `~/tiago_ws/found_markers.yaml` with the two poses. Those of the recorded run are
in [`maps/found_markers.yaml`](maps/found_markers.yaml).

### Task 3: pick and place

The robot carries two 7 cm cubes from the pick to the place station, cube 63 first and then
cube 582. It loads the station poses that Task 2 saved, and finds each cube by the marker on
it. The arm reaches for the detected cube, the gripper closes, and the Link Attacher plugin of
Gazebo joins the two.

```text
INIT → LOCALIZE → GOTO_PICK → DISCOVER_CUBE → GRASP → GOTO_PLACE → PLACE → (repeat) → DONE
```

The cubes are a list that the state machine works through, and the detection ignores every
marker except the one of the current cube, so the order cannot change.

### The tasks build on each other

```text
Task 1 ── map.pgm, map.yaml ──▶ Task 2 ── found_markers.yaml ──▶ Task 3
```

## Results

| Task 1: the finished map | Task 2: AMCL has converged and the search begins |
|---|---|
| ![Occupancy grid of the whole environment in RViz](docs/images/task1_slam_map.png) | ![Log with falling covariances, next to the robot in Gazebo](docs/images/task2_amcl_converged.png) |

| Task 3: cube 63 is grasped and the arm folded | Task 3: cube 63 is placed and the robot returns for cube 582 |
|---|---|
| ![Robot in front of the pick station, next to the log](docs/images/task3_grasp_cube63.png) | ![Cube on the place station, next to the log](docs/images/task3_cube63_placed.png) |

Global localization converged from an unknown pose in every run. The covariances of the
recorded one:

| | cov x | cov y | cov yaw |
|---|---|---|---|
| Start, particles spread over the whole map | 6.9973 | 8.9269 | 9.8416 |
| Converged | 0.0610 | 0.0618 | 0.0458 |

[`docs/RESULTS.md`](docs/RESULTS.md) has all pictures, the measurements and the list of
requirements.

## Repository layout

```text
.
├── tiago_exam/                         ROS 2 package with all the code
│   ├── launch/
│   │   ├── task1_mapping.launch.py       SLAM, exploration, map saver
│   │   ├── task2_navigation.launch.py    25 cm markers, Task 2 node
│   │   ├── task3_pick_place.launch.py    7 cm markers, Task 3 node
│   │   ├── navigation.launch.py          Gazebo, relays and Nav2 for Tasks 2 and 3
│   │   ├── tiago_exam.launch.py          Simulation (course-provided)
│   │   └── tiago_spawn.launch.py         Robot spawn (course-provided)
│   ├── scripts/
│   │   ├── task2_navigator.py            Localization, search, navigation
│   │   ├── task3_pick_place.py           Pick and place
│   │   └── tuck_arm.py                   Arm folding helper (PAL Robotics)
│   ├── CMakeLists.txt
│   └── package.xml
├── maps/                               Map and station poses of the recorded runs
├── docs/                               Architecture, results, lessons learned, images
├── tests/                              Tests that run without ROS
└── NOTICE                              Which files come from other projects
```

The TIAGo workspace and the third-party packages are dependencies and not copies in this
repository. [Setup](#setup) says where they come from.

## Setup

### Prerequisites

- Ubuntu 22.04 with ROS 2 Humble
- Gazebo Classic, Nav2, MoveIt 2, `topic_tools`, `rqt_image_view`

### Workspace

```bash
mkdir -p ~/tiago_ws/src && cd ~/tiago_ws/src

# TIAGo workspace: tiago_robot, tiago_simulation, tiago_navigation,
# pal_gazebo_worlds and the rest of the simulation
git clone https://github.com/ljuba1996/TiagoWorkspace.git .

# Third-party packages
git clone https://github.com/pal-robotics/aruco_ros.git           # marker detection
git clone https://github.com/robo-friends/m-explore-ros2.git      # explore_lite, Task 1
git clone https://github.com/IFRA-Cranfield/IFRA_LinkAttacher.git # grasping, Task 3

# This project
git clone https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place.git
ln -s ~/tiago_ws/src/tiago-autonomous-pick-and-place/tiago_exam ~/tiago_ws/src/tiago_exam
```

### World package

All three tasks start Gazebo through a package named `tiago_exam_worlds`. Make it from the
public `pal_gazebo_worlds`, whose launch file always starts the `eut_kitchen` world, and add a
world of your own:

```bash
cd ~/tiago_ws/src
cp -r pal_gazebo_worlds tiago_exam_worlds
mv tiago_exam_worlds/launch/pal_gazebo.launch.py \
   tiago_exam_worlds/launch/pal_gazebo_exam.launch.py
sed -i 's/pal_gazebo_worlds/tiago_exam_worlds/g' \
  tiago_exam_worlds/{CMakeLists.txt,package.xml,launch/pal_gazebo_exam.launch.py}
sed -i "s/world_name = 'eut_kitchen'.*/world_name = LaunchConfiguration('world_name').perform(context)/" \
  tiago_exam_worlds/launch/pal_gazebo_exam.launch.py

cp /path/to/your.world tiago_exam_worlds/worlds/group26.world
```

`group26` is the name that the launch files ask for (`world_name:=group26`). Tasks 2 and 3
need the station markers 26 and 238 in the world. Task 3 also needs the cubes 63 and 582, as
models named `aruco_cube_exam_id63` and `aruco_cube_exam_id582` with a link named `link`, and
the plugin `libgazebo_link_attacher.so` of the Link Attacher.

### Nav2 map path

The public workspace loads the Nav2 map from a folder of its author's computer and ignores the
`map_path` that Tasks 2 and 3 pass. Point it to `~/tiago_ws/my_map`:

```bash
cd ~/tiago_ws/src
sed -i -e 's|"/home/lar/.*/pmb2_maps"|os.path.expanduser("~/tiago_ws/my_map")|' \
  -e '/"configurations",/d' -e '/"eut_kitchen",/d' \
  pal_navigation_cfg_public/pal_navigation_cfg_bringup/launch/nav_bringup.launch.py
```

### Build

```bash
cd ~/tiago_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Map and station poses

The tasks pass their results on through `~/tiago_ws`:

| File | Written by | Read by |
|---|---|---|
| `~/tiago_ws/map.pgm`, `map.yaml` | Task 1 | you, to copy them into `my_map/` |
| `~/tiago_ws/my_map/map.yaml` | you | Tasks 2 and 3, as the Nav2 map |
| `~/tiago_ws/found_markers.yaml` | Task 2 | Task 3 |

To use the map and the station poses recorded in this repository:

```bash
cp -r ~/tiago_ws/src/tiago-autonomous-pick-and-place/maps ~/tiago_ws/my_map
# Only to run Task 3 without running Task 2 first:
cp ~/tiago_ws/src/tiago-autonomous-pick-and-place/maps/found_markers.yaml ~/tiago_ws/
```

To use the map of your own Task 1 run instead:

```bash
mkdir -p ~/tiago_ws/my_map
cp ~/tiago_ws/map.pgm ~/tiago_ws/map.yaml ~/tiago_ws/my_map/
```

## Running

Each task is a single command:

```bash
# Task 1: autonomous mapping, saves the map at the end (about 8 min)
ros2 launch tiago_exam task1_mapping.launch.py

# Task 2: global localization and station discovery (about 9 min)
ros2 launch tiago_exam task2_navigation.launch.py

# Task 3: pick and place of the cubes 63 and 582 (about 12 min)
ros2 launch tiago_exam task3_pick_place.launch.py
```

Timers in the launch files start Gazebo, the topic relays, Nav2, the marker detector and the
node of the task one after the other. No second terminal is needed.

**Task 2 start pose.** The node first moves the robot in Gazebo, away from the place where the
mapping began, so that it has to localize itself. Change the pose or switch this off with the
parameters `test_teleport`, `test_teleport_x`, `test_teleport_y` and `test_teleport_yaw` in
`tiago_exam/launch/task2_navigation.launch.py`.

**If Gazebo will not restart.** After `Ctrl-C`, `gzserver` sometimes stays alive and breaks the
next launch:

```bash
ps -ef | grep gzserver
kill -9 <pid>
```

## Design

**Stations and cubes are found, not written down.** The station poses come from the ArUco
markers: the goal is the point 0.6 m from the marker towards the place from which the robot
saw it. The grasp follows the position of the cube in `base_footprint`. Only the release is
fixed: at the place station the robot runs a set sequence of joint positions with a turn of
the base in it (see [Known limitations](docs/ARCHITECTURE.md#known-limitations)).

**Localization ends on a measurement.** The robot turns on the spot and drives a little after
every full turn, because poses that look the same from one place differ from another. It goes
on when the covariances of AMCL are below a limit (0.07 for x and y, 0.15 for yaw).

**The search reads the map.** Viewpoints are drawn at random from the free cells of `/map`,
0.8 m away from walls and 2 m away from each other, so the search is not tied to one world.

**Each marker size has its own detector.** The error of an ArUco pose grows with the
difference between the configured and the real size of the marker. Task 2 starts `aruco_ros`
for the 25 cm markers of the stations, Task 3 for the 7 cm markers of the cubes.

**One detection is not enough.** A marker counts after several sightings that agree: 3 within
0.5 m for a station, 2 within 5 cm for a cube.

**The robot also watches its laser itself.** If something is closer than 0.40 m within ±32° of
the front in three scans in a row, the node of Task 2 cancels the Nav2 goal and backs up. With
no room behind, it turns to the clearest of 12 sectors instead.

**Standard ROS mechanisms.** The nodes use topics, actions (`NavigateToPose`,
`FollowJointTrajectory`) and services (`AttachLink`, `DetachLink`,
`/reinitialize_global_localization`), and never drive ROS through a shell command. The start
pose of Task 2 is set with Gazebo's own `gz model`, which is not a ROS interface.

[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) has the diagrams, the start times, the state
machines, the parameters and the ROS interfaces.

## Challenges

- **Most early failures were wiring, not algorithms.** Nav2 listens to `/odom`, TIAGo publishes
  on `/mobile_base_controller/odom`. Nothing crashed and no error appeared: the robot just
  never localized.
- **No filter resolves two places that look the same.** In a symmetric corridor the laser scan
  does not hold the information. Only motion adds it, which is why the robot drives during
  `LOCALIZE`.
- **How exact a detection must be depends on the task.** A marker pose that is good enough to
  drive to is not good enough to grasp with.

[`docs/LESSONS.md`](docs/LESSONS.md) tells what else went wrong and what we changed.

## Academic integrity

This repository is a record of completed coursework, published after the exam as a portfolio
piece. It is not a solution set for anyone currently taking the course. If that is you, work
the problem yourself: the interesting parts of this project are exactly the ones you would
lose by copying.

## Contributing

Problem reports and fixes are welcome. [`CONTRIBUTING.md`](CONTRIBUTING.md) says what fits this
project and how to run the checks, which need no ROS installation.

## Security

Please report a vulnerability privately, as [`SECURITY.md`](SECURITY.md) describes.

## Authors

Group 26, M.Sc. Automation Engineering, University of Bologna:

- Syed Waleed Ahmed
- Habiba Rehman
- Osama Khan

Course: Autonomous and Mobile Robotics, Prof. Gianluca Palli and Prof. Alessio Caporali
(DEI-LAR).

## License

The original work in this repository is released under the Apache License 2.0
([`LICENSE`](LICENSE)), like the PAL Robotics TIAGo packages it builds on. Some files in
`tiago_exam/` come from PAL Robotics or from the course and are redistributed under the same
licence. [`NOTICE`](NOTICE) lists them.
