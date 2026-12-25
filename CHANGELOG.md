# Changelog

All notable changes to this project are documented here. The format is based on
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [1.0.4] - 2026-12-25

Task 3 says when it did not finish, and both nodes are easier to read. The robot moves as before. Not run in Gazebo.

### Fixed

- Task 3 logged `TASK 3 COMPLETE.` even when it had given up. It now logs, for example, `TASK 3 ABORTED: 1 of 2 cubes placed.`
- Task 3 reported a cube as attached or detached whenever the Link Attacher answered. It now reads the answer, and logs the reason if the plugin refused.
- `Ctrl-C` in Task 3 ended with an error message, because ROS was shut down twice.
- Task 2 logged that the head turns by 45° and 90° at a viewpoint. It turns by 23° and 46°.
- The scripts are executable. With `colcon build --symlink-install`, as the README builds, ROS did not find the nodes of a fresh clone.
- `package.xml` declares `action_msgs` and the four description packages of the robot that the simulation looks up.
- `docs/ARCHITECTURE.md` and `docs/RESULTS.md` match the code and the recorded log: among others the pose in front of a station, the reaction to obstacles, the failures of Task 3 and the times in the table of covariances. Two limitations are new: Task 3 times its turns with the clock of the computer, and it does not check the grasp.

### Changed

- Tasks 2 and 3 share `navigation.launch.py`, which starts Gazebo, the topic relays and Nav2. The commands to start a task are the same.
- Both nodes have one method for each state and one way to move the joints. With stand-ins for ROS, the old and the new nodes send the same commands at the same times.
- The checks of the recorded map and station poses are tests, and new tests cover Task 3.

### Removed

- `tiago_exam/config/`: nothing read its two ArUco parameter files and two RViz layouts.

## [1.0.3] - 2026-12-25

Task 2 no longer stops when it sees the place marker first, and the setup can be followed without the course's own workspace. Neither was run in Gazebo.

### Fixed

- In Task 2, seeing any station marker ended the search. If the robot saw the place marker (238) while it was looking for the pick marker (26), it stood still for good. The search now ends only when the marker that the current state waits for is locked (#14).
- `package.xml` declares `tiago_exam_worlds`, `play_motion2_msgs` and `ament_index_python`, which the launch files and nodes use (#14).
- The README's setup says how to make the world package, which only the course issues, from the public `pal_gazebo_worlds`, and how to set the Nav2 map path that the public workspace ignores (#14).

### Added

- Tests that need no ROS installation and run in CI: the search of Task 2 with a simulated clock and stand-ins for the ROS packages, and a check that `package.xml` declares every package in use (#14).

## [1.0.2] - 2026-12-24

The architecture document describes the cube search as the robot does it. The robot's behaviour does not change.

### Fixed

- `docs/ARCHITECTURE.md` said that the robot sweeps left and right while it searches for a cube. The base turns in one direction, about 400° within the 20 s of the search, and passes every position of the cube. The code for the other direction could never run and is removed: with a simulated clock, the old and the new search send the same speed commands (#10). Not run in Gazebo.
- `CONTRIBUTING.md` says which task writes and which task reads `~/tiago_ws/found_markers.yaml` (#4).
- `package.xml` names the release version; it still said 1.0.0 (#11).

### Changed

- The repository has a code of conduct, contributing guide, security policy and issue templates (#3).
- CI has read-only access, pins its actions to commit SHAs, does not keep the checkout token and has a time limit (#4, #7, #8). Dependabot keeps the actions current (#5, #6, #9).

## [1.0.1] - 2026-12-10

A fix to the Task 2 → Task 3 hand-off, and setup instructions that match the code.

### Fixed

- Task 2 wrote `found_markers.yaml` to a hardcoded `/home/osama/tiago_ws/` path, so on any other machine the write failed and Task 3, which reads `~/tiago_ws/found_markers.yaml`, found no station poses. Task 2 now writes `~/tiago_ws/found_markers.yaml`.
- The README's setup section lists which task writes and reads which file under `~/tiago_ws`, adds the copy step Task 3 needs when Task 2 is skipped, and shows how to use the map your own Task 1 run saved.
- The README says the Task 1 map is saved by `map_saver_cli` on a fixed 475 s timer, as `docs/ARCHITECTURE.md` already did, and that `aruco_params_*.yaml` are reference files: the launch files set the detector parameters inline.

## [1.0.0] - 2026-11-26

First release: the Autonomous and Mobile Robotics final project (M.Sc. Automation Engineering, University of Bologna, Group 26).

A PAL Robotics TIAGo maps an unknown indoor environment with frontier exploration, localizes from an unknown start pose with AMCL, finds the pick and place stations by their ArUco markers, and moves two cubes between them, with no teleoperation and no map coordinates in the source. Global localization converged from an unknown pose in every run.

Stack: ROS 2 Humble, Gazebo Classic, Nav2, SLAM Toolbox, explore_lite, aruco_ros, Python (rclpy). The course's Gazebo world is not redistributed; the README explains setup and running.

[Unreleased]: https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/compare/v1.0.4...HEAD
[1.0.4]: https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/compare/v1.0.3...v1.0.4
[1.0.3]: https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/compare/v1.0.2...v1.0.3
[1.0.2]: https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/compare/v1.0.1...v1.0.2
[1.0.1]: https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/compare/v1.0.0...v1.0.1
[1.0.0]: https://github.com/syed-waleed-ahmed/tiago-autonomous-pick-and-place/releases/tag/v1.0.0
