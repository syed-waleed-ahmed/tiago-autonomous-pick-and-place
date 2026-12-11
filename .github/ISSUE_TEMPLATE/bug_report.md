---
name: Bug report
about: Report a build failure or a task that does not behave as the README describes
title: "[Bug] "
labels: bug
assignees: ""
---

## Description

A clear and concise description of the bug.

## Where it happens

- [ ] Workspace setup or `colcon build`
- [ ] Task 1: mapping (`task1_mapping.launch.py`)
- [ ] Task 2: localization and station discovery (`task2_navigation.launch.py`)
- [ ] Task 3: pick and place (`task3_pick_place.launch.py`)
- [ ] Documentation
- [ ] CI

## Steps to reproduce

1. Command run (for example: `ros2 launch tiago_exam task2_navigation.launch.py`)
2. ...

If a launch fails straight away after an earlier run, check for a leftover
`gzserver` first (see "If Gazebo will not restart" in the README).

## Expected behavior

What you expected to happen.

## Actual behavior

What actually happened. Please include:

- The state the task stopped in, if it got that far (for example `LOCALIZE`,
  `DISCOVER_PICK` or `GRASP`).
- The relevant terminal output of the failing node.
- A screenshot of Gazebo or RViz, if it helps.

## Environment

- OS (the project targets Ubuntu 22.04):
- ROS 2 distribution (`echo $ROS_DISTRO`):
- Gazebo version (`gazebo --version`):
- World (`group26`, `example` or your own):
- Map and station poses (the recorded ones in `maps/`, or your own Task 1 and Task 2 runs):

## Additional context

Anything else that might help.
