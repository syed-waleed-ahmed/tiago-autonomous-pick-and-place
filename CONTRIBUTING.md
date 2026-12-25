# Contributing

This repository is a record of completed coursework (Autonomous and Mobile Robotics,
M.Sc. Automation Engineering, University of Bologna), published after the exam. It is
maintained on a best-effort basis, so the most useful contributions help others
reproduce the work or keep the three tasks working as the README describes.

By participating, you agree to abide by our [Code of Conduct](CODE_OF_CONDUCT.md).

## What is welcome

- Reports of problems reproducing the work: a failing build, a launch file that does
  not start, a task that stops part-way.
- Fixes to the documentation (README, `docs/`).
- Small fixes to the task nodes or launch files that keep the behaviour described in
  the README.

Please do not add the course assignment, lecture material or the `group26` world
file: they belong to the course instructor and are not redistributed here (see
[Academic integrity](README.md#academic-integrity)).

## Development setup

Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic. Create the workspace as the
README's [Setup](README.md#setup) section describes, then build:

```bash
cd ~/tiago_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Run the task your change affects; each is a single launch file:

```bash
ros2 launch tiago_exam task1_mapping.launch.py      # Task 1: mapping
ros2 launch tiago_exam task2_navigation.launch.py   # Task 2: localization and station discovery
ros2 launch tiago_exam task3_pick_place.launch.py   # Task 3: pick and place
```

Tasks 2 and 3 load the map from `~/tiago_ws`. Task 2 writes the station poses it
discovers to `~/tiago_ws/found_markers.yaml`, and Task 3 reads them from there;
see [Map and station poses](README.md#map-and-station-poses).

## Checks

CI runs static checks and a few tests; nothing is simulated in Gazebo. Before opening a
pull request, run the same checks from the repository root:

```bash
python -m pip install pytest numpy pyyaml
python -m compileall -q tiago_exam/scripts tiago_exam/launch
python -m pytest tests
```

The tests need no ROS installation. They run the search of Task 2 with a simulated clock
and small stand-ins for the ROS packages ([`tests/ros_stand_ins.py`](tests/ros_stand_ins.py)),
and check that `package.xml` declares every ROS package that the code uses.

CI also loads every YAML file under `tiago_exam/config/` and `maps/` with PyYAML and
checks that `maps/map.yaml` points to an existing image; both scripts are in
[`.github/workflows/ci.yml`](.github/workflows/ci.yml).

A change to a node or a launch file should also be run end to end in simulation.
Say in the pull request which task you ran, in which world, and how it ended.

## Conventions

- No map coordinates in the source: stations and cubes are found from their ArUco
  markers.
- Standard ROS mechanisms only (topics, actions and services); no ROS topics or
  services driven through shell subprocesses inside a node.
- Each task stays a single launch file.
- A file taken from another project keeps its licence and gets an entry in
  [`NOTICE`](NOTICE).
- Contributions are accepted under the Apache License 2.0, like the rest of the
  original work (see [`LICENSE`](LICENSE)).

## Pull requests

1. Create a branch from `main`.
2. Keep the change focused, and update the documentation if behaviour changes.
3. Run the checks above, and the affected task in simulation.
4. Open a pull request describing the motivation and the change.

## Reporting issues

Use the issue templates. For a bug, include the launch command, the terminal output
of the failing node, the state the task stopped in, and your ROS 2 and Gazebo
versions.

Do not report security vulnerabilities as public issues. Follow the
[security policy](SECURITY.md) instead.
