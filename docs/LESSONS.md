# Challenges and lessons learned

What went wrong during the development, and what we changed.

- [Task 1: map generation](#task-1-map-generation)
- [Task 2: localization and station discovery](#task-2-localization-and-station-discovery)
- [Task 3: pick and place](#task-3-pick-and-place)
- [What we take from it](#what-we-take-from-it)

## Task 1: map generation

### Two names for the same topic

**Problem.** Nav2 listens to `/odom`, but TIAGo publishes its odometry on
`/mobile_base_controller/odom`. Nothing crashed and no error appeared: the robot just never
localized. The laser scan and the velocity commands have the same mismatch.

**Solution.** The launch files start `topic_tools relay` processes for the three topics. A
change in the packages themselves would have worked too, but it would have made them hard to
update.

### Drift and noise in the map

**Problem.** Drift of the odometry smears the walls and can draw one wall as two parallel ones.

**Solution.** We relied on the loop closure of SLAM Toolbox instead of tuning the drift away,
and made sure that the robot came back to places it had already seen. The loop closures made the
map clean, not the parameters.

### Standing still in doorways

**Problem.** In narrow passages the inflated costmap sometimes left no path for the controller,
and the robot stopped instead of driving around.

**Solution.** We fitted the inflation radius to the size of the robot and let the recovery of
Nav2 clear the costmap and plan again, without a special case of our own.

### The arm in the map

**Problem.** In its default pose the arm stands in the view of the base laser. It painted
obstacles into the map that do not exist, and the choice of frontiers jumped back and forth.

**Solution.** The launch file folds the arm at 20 s, before the exploration begins.

## Task 2: localization and station discovery

### Localization from an unknown pose

**Problem.** AMCL starts without any idea of the pose. In a symmetric corridor the scan looks
the same from several places, and no filter can tell them apart from a single one: the
information is not there.

**Solution.** The robot turns during `LOCALIZE` and drives a little after every full turn. The
state ends when the covariances fall below a limit and not after a time. Particles that look
like one tight group can still be wrong, so a number decides.

### Plans that fail

**Problem.** The global planner sometimes found no plan
(`GridBased: failed to create plan with tolerance 0.50`), and goals were aborted on the way.

**Solution.** An aborted goal is a normal event. Nav2 clears the costmap and plans again, and
the state machine sends the goal once more. Where the robot seems to hesitate in the recordings,
this is what happens.

### Markers beside the path

**Problem.** A robot that only looks ahead does not see a marker on a side surface, even when it
drives past at one metre.

**Solution.** At each viewpoint the robot turns once and then moves its head to the left and to
the right. This costs time but finds far more markers. Where the robot looks matters as much as
where it drives.

## Task 3: pick and place

### The height of the table

**Problem.** At the height of the pick table the arm has few valid positions. With a small error
in the pose a target was not just awkward but out of reach.

**Solution.** The torso lifts the arm to a better height before it reaches out: 0.20 m for the
grasp, 0.10 m for driving.

### Markers of 7 cm

**Problem.** The markers on the cubes are less than a third of the size of those at the
stations, so their poses get worse quickly with distance and angle. With the detector set to
25 cm the poses were good enough to drive to, but not to grasp with.

**Solution.** Task 3 starts its own detector, set to 7 cm and with its own topic. The robot
searches from close by, and the head looks down by 0.55 rad so that the marker fills more of the
picture.

### Slow simulation

**Problem.** Gazebo ran at 0.4 to 0.8 of real time. Each full run took several minutes, and
tuning the grasp needs many runs.

**Solution.** We tested single states while the rest kept running, instead of starting the
whole task again after each change.

### An honest grasp

**Problem.** The Link Attacher can join a cube to the gripper from any distance. That would
satisfy the simulator, but it is not a grasp.

**Solution.** The sequence is always the same: open, reach, go down, close, and only then
attach. The node does not check how well the cube sits between the fingers, though, see
[Known limitations](ARCHITECTURE.md#known-limitations).

## What we take from it

**Connections before algorithms.** Most early failures were transform trees, topic names and
frames, and not SLAM, AMCL or the arm. Checking the TF tree and the topics first would have
saved us days.

**Measure instead of waiting.** Steps that ended after a time were unreliable, steps that ended
on a measured value were repeatable. The covariance limit of AMCL is the best example.

**Failures belong to the plan.** The recordings run to the end because aborted goals, new plans
and retries are part of the design.

**Files between the tasks pay off.** Each task leaves a file for the next one, first a map and
then the station poses, so Task 3 started from parts that were already tested. See
[the chain of results](ARCHITECTURE.md#the-chain-of-results).

**An explorer that stops by itself says more than a map that looks full.** `explore_lite` ends
when no reachable frontier is left. A timer cannot tell that.

**Say what is not solved.** The grasp follows what the robot sees, the release does not. It
helps more to say exactly where that line runs than to call the whole task adaptive.
