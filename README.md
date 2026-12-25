<h1 align="center">TIAGo — Autonomous Mapping, Navigation and Pick &amp; Place</h1>

<p align="center">
  <em>Final project — Autonomous and Mobile Robotics, M.Sc. Automation Engineering,<br/>
  University of Bologna</em>
</p>

<p align="center">
  <a href="https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/actions/workflows/ci.yml/badge.svg"></a>
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white">
  <img alt="Ubuntu 22.04" src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white">
  <img alt="Gazebo Classic" src="https://img.shields.io/badge/Gazebo-Classic-FF7300">
  <img alt="Python 3.10" src="https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white">
  <img alt="License Apache 2.0" src="https://img.shields.io/badge/License-Apache%202.0-D22128">
</p>

---

A **PAL Robotics TIAGo** robot that maps an unknown indoor environment on its own,
recovers its position from a random start pose, finds the pick and place stations by
looking for ArUco markers, and transports two cubes between them — end to end, with no
teleoperation and no map coordinates written into the source.

| | |
|---|---|
| **Platform** | TIAGo — differential base, 7-DoF arm, parallel gripper, RGB-D head camera |
| **Stack** | ROS 2 Humble · Gazebo Classic · Nav2 · SLAM Toolbox · `explore_lite` · `aruco_ros` |
| **Environment** | `group26` — course-assigned Gazebo world (not redistributed) |
| **Language** | Python 3.10 (`rclpy`), ~1,750 lines across two task nodes |

## Contents

- [What the robot does](#what-the-robot-does)
- [Results](#results)
- [Repository layout](#repository-layout)
- [Setup](#setup)
- [Running](#running)
- [Design highlights](#design-highlights)
- [Documentation](#documentation)
- [Challenges](#challenges)
- [Academic integrity](#academic-integrity)
- [Authors and license](#authors-and-license)

---

## What the robot does

### Task 1 — Map generation

Frontier-based autonomous exploration builds a complete occupancy grid of the scenario.
`explore_lite` drives Nav2 across the SLAM Toolbox map until no frontier remains. The arm
is folded first so it does not intrude into the base laser's field of view and corrupt the
map.

The map itself is saved by `map_saver_cli` on a fixed timer at t = 475 s, not on an
"exploration finished" signal. In the `group26` world exploration ends well inside that
window; a larger world would need the timer raised (see
[Known limitations](docs/ARCHITECTURE.md#7-known-limitations)).

**Output:** `~/tiago_ws/map.pgm` + `~/tiago_ws/map.yaml`. The map from the recorded run is
[`maps/map.pgm`](maps/map.pgm) + [`maps/map.yaml`](maps/map.yaml): 194 × 224 cells at
5 cm/cell.

### Task 2 — Localization and station discovery

The robot starts from a pose *different from the mapping start*, so it must solve global
localization before it can do anything else. It then searches the environment for two
25 cm ArUco markers that identify the manipulation stations — **ID 26** (pick) and
**ID 238** (place) — and navigates to a standoff pose in front of each.

```
INIT → LOCALIZE → DISCOVER_PICK → GOTO_PICK → DISCOVER_PLACE → GOTO_PLACE → DONE
```

**Output:** `~/tiago_ws/found_markers.yaml`, the discovered station poses. The poses from
the recorded run are in [`maps/found_markers.yaml`](maps/found_markers.yaml).

### Task 3 — Pick and place

Both cubes are transported from the pick station to the place station in the required
order — **ID 63 first, then ID 582** (7 cm cubes, 7 cm markers). `INIT` loads the station
poses Task 2 discovered; the cubes themselves are located by a second, separately
calibrated ArUco detector; the arm aligns, the gripper visibly closes, and the Gazebo
Link Attacher makes the grasp rigid.

```
INIT → LOCALIZE → GOTO_PICK → DISCOVER_CUBE → GRASP → GOTO_PLACE → PLACE → (repeat) → DONE
```

The mission is written as a loop over a target list rather than a straight-line script,
so the prescribed order is enforced by construction — the marker callback ignores every
ID except the current target.

### The three tasks form a chain

Each task consumes the artefact the previous one produced, which is why they run in
order:

```
Task 1 ──map.pgm / map.yaml──▶ Task 2 ──found_markers.yaml──▶ Task 3
```

---

## Results

<table>
<tr>
<td width="50%"><img src="docs/images/task1_slam_map.png" alt="SLAM map"/><br/><sub><b>Task 1</b> — complete SLAM map of the scenario</sub></td>
<td width="50%"><img src="docs/images/task2_amcl_converged.png" alt="AMCL converged"/><br/><sub><b>Task 2</b> — AMCL converged, entering marker discovery</sub></td>
</tr>
<tr>
<td width="50%"><img src="docs/images/task3_grasp_cube63.png" alt="Cube grasped"/><br/><sub><b>Task 3</b> — cube 63 grasped and attached</sub></td>
<td width="50%"><img src="docs/images/task3_cube63_placed.png" alt="Cube placed, returning for the next"/><br/><sub><b>Task 3</b> — cube 63 placed, navigating back for cube 582</sub></td>
</tr>
</table>

Global localization converged from an unknown pose in every run:

| | cov x | cov y | cov yaw |
|---|---|---|---|
| Initial (uniform distribution) | 6.9973 | 8.9269 | 9.8416 |
| Converged | **0.0610** | **0.0618** | **0.0458** |

Full gallery, per-task evidence and the requirement checklist:
**[`docs/RESULTS.md`](docs/RESULTS.md)**.

---

## Repository layout

```
.
├── tiago_exam/                           ROS 2 package — all project code
│   ├── launch/
│   │   ├── task1_mapping.launch.py         SLAM + frontier exploration + map saver
│   │   ├── task2_navigation.launch.py      Nav2 + ArUco (25 cm) + navigator node
│   │   ├── task3_pick_place.launch.py      Nav2 + ArUco (7 cm) + pick-and-place node
│   │   ├── tiago_exam.launch.py            Simulation bringup (course-provided)
│   │   └── tiago_spawn.launch.py           Robot spawn (course-provided)
│   ├── scripts/
│   │   ├── task2_navigator.py              Localization, marker discovery, navigation
│   │   ├── task3_pick_place.py             Pick-and-place state machine
│   │   └── tuck_arm.py                     Arm folding helper
│   ├── config/
│   │   ├── aruco_params_26.yaml            Reference detector parameters (unused:
│   │   ├── aruco_params_238.yaml             the launch files set them inline)
│   │   └── tiago.rviz  ·  wbc.rviz         RViz configurations
│   ├── CMakeLists.txt
│   └── package.xml
├── maps/
│   ├── map.pgm  ·  map.yaml                Map produced by Task 1
│   └── found_markers.yaml                  Station poses discovered by Task 2
├── docs/
│   ├── ARCHITECTURE.md                     System design, state machines, ROS interfaces
│   ├── RESULTS.md                          Full results gallery and requirement checklist
│   ├── LESSONS.md                          Challenges encountered and how they were solved
│   └── images/                             Screenshots from recorded runs
├── tests/                                Task 2 search and package manifest, run without ROS
├── NOTICE                                  Third-party attribution
└── .github/workflows/ci.yml                Syntax, manifest and map checks, tests
```

> Only code written for this project is versioned here. The course TIAGo workspace and
> third-party packages are dependencies, not vendored copies — see [Setup](#setup).

---

## Setup

### Prerequisites

- Ubuntu 22.04 with **ROS 2 Humble**
- Gazebo Classic, Nav2, MoveIt 2, `topic_tools`, `rqt_image_view`

### Workspace

```bash
mkdir -p ~/tiago_ws/src && cd ~/tiago_ws/src

# Course TIAGo workspace — supplies tiago_robot, tiago_simulation,
# tiago_navigation, pal_gazebo_worlds and the rest of the simulation stack
git clone https://github.com/ljuba1996/TiagoWorkspace.git .

# Third-party packages used by the tasks
git clone https://github.com/pal-robotics/aruco_ros.git           # marker detection
git clone https://github.com/robo-friends/m-explore-ros2.git      # explore_lite, Task 1
git clone https://github.com/IFRA-Cranfield/IFRA_LinkAttacher.git # grasping, Task 3

# This project
git clone https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place.git
ln -s ~/tiago_ws/src/tiago-autonomous-pick-and-place/tiago_exam ~/tiago_ws/src/tiago_exam
```

### World package

All three tasks start Gazebo through the package `tiago_exam_worlds`. The course issues it
with each group's world, so it is neither in this repository nor in the public workspace,
and without it every task stops with `package 'tiago_exam_worlds' not found`. If you do not
have it, make one from the public `pal_gazebo_worlds`, whose launch file always starts the
`eut_kitchen` world, and add a world of your own:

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

The task launch files ask for the world `group26`. For a file with another name, change
`world_name:=group26` in them. Tasks 2 and 3 need a world with the station markers 26 and
238, and Task 3 also the cubes 63 and 582.

### Nav2 map path

The public workspace loads the Nav2 map from a folder of its author's computer and ignores
the `map_path` that Tasks 2 and 3 pass. Point it to `~/tiago_ws/my_map`:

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

The tasks pass their artefacts through `~/tiago_ws`:

| File | Written by | Read by |
| --- | --- | --- |
| `~/tiago_ws/map.pgm` + `map.yaml` | Task 1 | — (copy into `my_map/`, below) |
| `~/tiago_ws/my_map/map.yaml` | you | Tasks 2 and 3 (Nav2 map) |
| `~/tiago_ws/found_markers.yaml` | Task 2 | Task 3 |

To use the map and station poses recorded in this repository:

```bash
cp -r ~/tiago_ws/src/tiago-autonomous-pick-and-place/maps ~/tiago_ws/my_map
# Only to run Task 3 without running Task 2 first:
cp ~/tiago_ws/src/tiago-autonomous-pick-and-place/maps/found_markers.yaml ~/tiago_ws/
```

To use the map your own Task 1 run saved instead:

```bash
mkdir -p ~/tiago_ws/my_map
cp ~/tiago_ws/map.pgm ~/tiago_ws/map.yaml ~/tiago_ws/my_map/
```

---

## Running

Each task is a **single launch file**, as the assignment requires.

```bash
# Task 1 — autonomous mapping (~8 min, saves the map automatically at the end)
ros2 launch tiago_exam task1_mapping.launch.py

# Task 2 — global localization + ArUco station discovery (~9 min)
ros2 launch tiago_exam task2_navigation.launch.py

# Task 3 — full pick and place of cubes 63 and 582 (~12 min)
ros2 launch tiago_exam task3_pick_place.launch.py
```

Everything is staged on timers inside each launch file, so a single command brings up
Gazebo, the topic relays, Nav2, the ArUco detectors and the task node in dependency
order. No second terminal is needed.

**Task 2 start pose.** The node teleports the robot to a pose different from the mapping
start in order to demonstrate global localization. Adjust or disable it with the
`test_teleport`, `test_teleport_x`, `test_teleport_y` and `test_teleport_yaw` node
parameters in `launch/task2_navigation.launch.py`.

**If Gazebo will not restart.** A `Ctrl-C` sometimes leaves `gzserver` alive, which breaks
the next launch:

```bash
ps -ef | grep ros
kill -9 <pid>
```

---

## Design highlights

**Stations and cubes are discovered, not hardcoded.** No map coordinate appears in the
source. Both station poses are recovered from their ArUco markers — a PyKDL 0.6 m offset
along the detected marker's outward normal gives the navigation goal — and the grasp
pose is mapped from the cube's position in `base_footprint`. The one exception is the
*release* motion at the place station: once the robot has navigated to the
marker-derived standoff pose, it runs a fixed joint configuration plus a 120° base
rotation to deposit the cube, rather than solving for the drop point. See
[Known limitations](docs/ARCHITECTURE.md#7-known-limitations).

**Convergence-gated localization.** Rather than waiting a fixed time for AMCL, the node
gates on covariance (`cov_xy < 0.07`, `cov_yaw < 0.15`), spins for at least 2.5 rotations
to feed the particle filter varied laser geometry, and applies a short translation nudge
if convergence stalls — which is what breaks the symmetric-corridor ambiguity a pure
in-place spin cannot resolve.

**Map-aware search instead of waypoints.** Patrol viewpoints are rejection-sampled from
the live `/map` occupancy grid with 0.8 m wall clearance and 2 m spacing, so the search
generalises to any world rather than being tuned to `group26`.

**Two ArUco detectors, correctly calibrated.** Station markers are 25 cm and cube markers
are 7 cm; ArUco pose error scales with the mismatch between configured and true marker
size, so Task 3 runs a second `marker_publisher` at `marker_size:=0.07` remapped to its
own topic.

**Detections are filtered, not trusted.** A marker is only promoted to a target after
repeated consistent observations inside range and height gates — 3 detections within
0.5 m for stations, 2 within 5 cm for cubes.

**Reactive safety on top of Nav2.** An independent `/scan_raw` monitor (32° cone, 0.40 m,
3-frame debounce) cancels the goal and runs a back-up-and-escape manoeuvre that picks the
freest of 12 angular sectors, covering the cases Nav2's own recovery behaviours leave
open.

**Standard ROS mechanisms only.** Publishers/subscribers, action clients
(`NavigateToPose`, `FollowJointTrajectory`) and service clients (`AttachLink`,
`DetachLink`, `/reinitialize_global_localization`) throughout — no ROS topics or services
driven through shell subprocesses inside a node. (The optional Task 2 test teleport calls
Gazebo's `gz model` command, which is not a ROS interface.)

---

## Documentation

| Document | Contents |
|---|---|
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | System diagram, launch sequencing, state machines, tuned parameters, full ROS interface tables, known limitations |
| [`docs/RESULTS.md`](docs/RESULTS.md) | Annotated screenshots per task, measured convergence trace, requirement checklist, runtimes |
| [`docs/LESSONS.md`](docs/LESSONS.md) | What went wrong during development and what we changed in response |
| [`NOTICE`](NOTICE) | Which files are original work and which come from PAL Robotics or the course |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) | How to build, run and check a change, and what fits this project |
| [`CHANGELOG.md`](CHANGELOG.md) | What changed in each release |
| [`CODE_OF_CONDUCT.md`](CODE_OF_CONDUCT.md) | Expected behaviour and how to report a problem |
| [`SECURITY.md`](SECURITY.md) | How to report a vulnerability privately |

---

## Challenges

The problems worth reading about, with the full write-up in
[`docs/LESSONS.md`](docs/LESSONS.md):

**Most early failures were plumbing, not algorithms.** Nav2 subscribes to `/odom`; TIAGo
publishes on `/mobile_base_controller/odom`. Nothing crashed — the robot simply never
localised. Verifying the TF tree and topic graph before touching a single algorithm
parameter would have saved days.

**Perceptual aliasing has no filtering solution.** In symmetric corridors the laser scan
looks the same from several poses, so the information needed to disambiguate is not
there. The only cure is motion, which is why `LOCALIZE` drives and rotates rather than
waiting.

**Perception accuracy is task-relative.** The same ArUco pipeline that comfortably handles
a 25 cm station marker is marginal for a 7 cm cube marker at grasping tolerance — which
is what forced the second, separately calibrated detector.

**Planner aborts are normal.** Nav2 intermittently fails to plan and cancels goals.
Designing retries around that, instead of treating it as fatal, is why the runs finish.

**Simulation throughput is a design constraint.** At a real-time factor near 0.65,
iteration speed rather than ideas became the limiting factor on the manipulation work.

---

## Academic integrity

This repository is a record of completed coursework, published after the exam as a
portfolio piece. It is not a solution set for anyone currently taking the course — if
that is you, work the problem yourself; the interesting parts of this project are exactly
the ones you would lose by copying.

The course assignment specification, the lecture slides and the group-specific Gazebo
world are the instructor's material and are **not** redistributed here. The
[Setup](#setup) section points at the public upstream repositories instead. Anyone
reproducing this work needs their own copy of the course material.

## Authors and license

**Group 26** — M.Sc. Automation Engineering, University of Bologna:

- Syed Waleed Ahmed
- Habiba Rehman
- Osama Khan

Course: Autonomous and Mobile Robotics — Prof. Gianluca Palli and
Prof. Alessio Caporali (DEI–LAR).

Original work in this repository is released under the **Apache License 2.0**, matching
the upstream PAL Robotics TIAGo packages it builds on. Some files in `tiago_exam/` are
PAL Robotics or course-supplied code redistributed under the same licence —
[`NOTICE`](NOTICE) lists exactly which. See [`LICENSE`](LICENSE) for the full terms.
