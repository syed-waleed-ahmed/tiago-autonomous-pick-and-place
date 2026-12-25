#!/usr/bin/env python3
"""Task 3: carry two cubes from the pick station to the place station.

The states run INIT -> LOCALIZE -> GOTO_PICK -> DISCOVER_CUBE -> GRASP -> GOTO_PLACE
-> PLACE and start again at GOTO_PICK for the next cube. DONE follows the last cube,
or the first step that fails. The station poses are the ones that Task 2 saved.
"""

import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from aruco_msgs.msg import MarkerArray
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from linkattacher_msgs.srv import AttachLink, DetachLink
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def clamp(value, lowest, highest):
    return max(lowest, min(highest, value))


@dataclass(frozen=True)
class JointGroup:
    """The joints that one controller moves. All times are in seconds.

    ``timeout`` holds for each answer of the controller. Without ``must_arrive``, a motion
    that ends short of its goal is good enough.
    """

    name: str
    client: ActionClient
    joints: list
    duration: int
    timeout: float
    server_timeout: float
    must_arrive: bool = True


class TaskThreePickPlace(Node):

    PICK_ID = 26
    PLACE_ID = 238
    CUBE_SEQUENCE = [63, 582]

    # Joint positions in radians.
    ARM_FOLD = [2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]
    BASE_REACH = [1.44, 0.50, -0.40, 1.20, 0.60, -0.30, 2.00]
    # The third joint lowers the gripper onto the cube and onto the place surface.
    GRASP_LOWER = -0.05
    PLACE_LOWER = -0.10

    HEAD_PITCH_NAV = -0.35
    HEAD_PITCH_CUBE = -0.55

    # Joint positions in metres.
    TORSO_NAV_HEIGHT = 0.10
    TORSO_PICK_HEIGHT = 0.20
    TORSO_PLACE_HEIGHT = 0.30
    GRIPPER_OPEN = [0.044, 0.044]
    GRIPPER_CLOSED = [0.030, 0.030]

    # Localization
    AMCL_COV_XY = 0.07
    AMCL_COV_YAW = 0.15
    LOCALIZE_SPIN_SPEED = 0.4
    LOCALIZE_MAX_DURATION = 150.0

    # Cube search
    CUBE_SEARCH_SPEED = 0.35
    CUBE_SEARCH_TIMEOUT = 20.0
    CUBE_MARKER_MIN_RANGE = 0.15
    CUBE_MARKER_MAX_RANGE = 2.0
    CUBE_CONSISTENCY_COUNT = 2
    CUBE_CONSISTENCY_RADIUS = 0.05

    # The turn that brings the cube over the place surface
    PLACE_TURN_ANGLE = math.radians(120)
    PLACE_TURN_SPEED = 0.6

    MAX_ATTEMPTS = 3

    def __init__(self):
        super().__init__('task3_pick_place')

        self.lock = threading.Lock()
        self.state = 'INIT'
        self._steps = {
            'INIT': self._prepare,
            'LOCALIZE': self._localize,
            'GOTO_PICK': self._go_to_pick_station,
            'DISCOVER_CUBE': self._discover_cube,
            'GRASP': self._grasp,
            'GOTO_PLACE': self._go_to_place_station,
            'PLACE': self._place,
        }

        self.station_poses = {}
        self.amcl_converged = False
        self.head_pitch = None
        self.cube_index = 0
        self.cube_position = None
        self.cube_detections = deque(maxlen=self.CUBE_CONSISTENCY_COUNT)

        # The callbacks run while run() waits for a motion to end.
        callback_group = ReentrantCallbackGroup()

        self.cmd_vel_pub = self.create_publisher(
            Twist, '/mobile_base_controller/cmd_vel_unstamped', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10,
                                 callback_group=callback_group)
        self.create_subscription(MarkerArray, '/aruco_cubes/markers', self._on_cube_markers, 10,
                                 callback_group=callback_group)

        def controller(name):
            return ActionClient(self, FollowJointTrajectory,
                                f'{name}/follow_joint_trajectory', callback_group=callback_group)

        self.arm = JointGroup(
            'Arm', controller('arm_controller'),
            ['arm_1_joint', 'arm_2_joint', 'arm_3_joint', 'arm_4_joint',
             'arm_5_joint', 'arm_6_joint', 'arm_7_joint'],
            duration=3, timeout=10.0, server_timeout=2.0)
        self.torso = JointGroup(
            'Torso', controller('torso_controller'), ['torso_lift_joint'],
            duration=3, timeout=10.0, server_timeout=2.0)
        # The fingers stop at the cube, before they reach the closed position.
        self.gripper = JointGroup(
            'Gripper', controller('gripper_controller'),
            ['gripper_left_finger_joint', 'gripper_right_finger_joint'],
            duration=1, timeout=3.0, server_timeout=1.0, must_arrive=False)
        self.head = JointGroup(
            'Head', controller('head_controller'), ['head_1_joint', 'head_2_joint'],
            duration=2, timeout=3.0, server_timeout=1.0, must_arrive=False)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                       callback_group=callback_group)
        self.relocalize_client = self.create_client(
            Empty, '/reinitialize_global_localization', callback_group=callback_group)
        self.attach_client = self.create_client(
            AttachLink, '/ATTACHLINK', callback_group=callback_group)
        self.detach_client = self.create_client(
            DetachLink, '/DETACHLINK', callback_group=callback_group)

        self.get_logger().info('Task 3 pick-and-place node constructed.')

    # State machine

    def run(self):
        """Run the states one after the other. Each step returns the state that follows."""
        self.get_logger().info('=== Task 3: Pick and Place - starting state machine ===')
        while rclpy.ok():
            self.get_logger().info(f'--- STATE: {self.state} ---')
            if self.state == 'DONE':
                self._report()
                return
            self.state = self._steps[self.state]()

    def _prepare(self) -> str:
        if not self._move(self.arm, self.ARM_FOLD, 'Fold to safe position'):
            return self._abort('The arm is not folded')
        self._tilt_head(self.HEAD_PITCH_NAV)
        if not self._load_station_poses():
            return self._abort('The station poses are not loaded')
        return 'LOCALIZE'

    def _localize(self) -> str:
        """Turn on the spot until AMCL has converged, or for LOCALIZE_MAX_DURATION at most."""
        if self.relocalize_client.wait_for_service(timeout_sec=3.0):
            self.relocalize_client.call_async(Empty.Request())
            self.get_logger().info('AMCL global localization triggered.')
        else:
            self.get_logger().warn('Global localization service not available.')

        self.get_logger().info('=== LOCALIZING: Spinning to converge ===')
        start = time.time()
        while not self.amcl_converged and time.time() - start < self.LOCALIZE_MAX_DURATION:
            self._turn(self.LOCALIZE_SPIN_SPEED)
            time.sleep(0.1)
        self._stop()
        if self.amcl_converged:
            self.get_logger().info('Localization complete!')
        else:
            self.get_logger().warn('AMCL did not converge within timeout - proceeding anyway.')
        return 'GOTO_PICK'

    def _go_to_pick_station(self) -> str:
        return self._go_to_station(self.PICK_ID, 'pick station', 'DISCOVER_CUBE')

    def _discover_cube(self) -> str:
        """Turn on the spot until the callback has the position of the target cube."""
        target_id = self.CUBE_SEQUENCE[self.cube_index]
        with self.lock:
            self.cube_position = None
            self.cube_detections.clear()

        self.get_logger().info(f'=== SEARCHING FOR CUBE {target_id} ===')
        if not self._tilt_head(self.HEAD_PITCH_CUBE):
            self.get_logger().warn('Could not tilt head for cube search')

        # Turn in one direction: within the timeout that is a little more than a full
        # circle, so the cube passes the camera wherever it is.
        start = time.time()
        while time.time() - start < self.CUBE_SEARCH_TIMEOUT:
            if self.cube_position is not None:
                self._stop()
                return 'GRASP'
            self._turn(self.CUBE_SEARCH_SPEED)
            time.sleep(0.1)
        self._stop()
        return self._abort(f'Cube {target_id} not found within {self.CUBE_SEARCH_TIMEOUT:.0f} s')

    def _grasp(self) -> str:
        cube_id = self.CUBE_SEQUENCE[self.cube_index]
        self.get_logger().info(f'--- Picking cube {cube_id} ---')
        reach = self._calculate_arm_position_from_cube()
        grasp = reach.copy()
        grasp[2] += self.GRASP_LOWER

        self._move_torso(self.TORSO_PICK_HEIGHT, 'Raising torso')
        if not (self._move(self.gripper, self.GRIPPER_OPEN, 'Opening gripper')
                and self._move(self.arm, reach, 'Adaptive Reach')
                and self._move(self.arm, grasp, 'Descend to grasp')
                and self._move(self.gripper, self.GRIPPER_CLOSED, 'Closing gripper')):
            return self._abort('Pick sequence failed')
        self._call_link_attacher(self.attach_client, AttachLink.Request(), cube_id, 'attached')
        if not self._move(self.arm, self.ARM_FOLD, 'Folding arm'):
            return self._abort('Pick sequence failed')
        self._move_torso(self.TORSO_NAV_HEIGHT, 'Lowering torso')
        return 'GOTO_PLACE'

    def _go_to_place_station(self) -> str:
        return self._go_to_station(self.PLACE_ID, 'place station', 'PLACE')

    def _go_to_station(self, marker_id: int, name: str, next_state: str) -> str:
        self._tilt_head(self.HEAD_PITCH_NAV)
        if not self._retry(f'Navigation to the {name}',
                           lambda: self._navigate_to(self.station_poses[marker_id])):
            return self._abort(f'The {name} was not reached')
        return next_state

    def _place(self) -> str:
        """Put the cube down with a fixed sequence of motions, then choose the next cube."""
        cube_id = self.CUBE_SEQUENCE[self.cube_index]
        self.get_logger().info(f'--- Placing cube {cube_id} ---')
        lowered = self.BASE_REACH.copy()
        lowered[2] += self.PLACE_LOWER

        self._move_torso(self.TORSO_PICK_HEIGHT, 'Raising torso for place')
        if not (self._move(self.arm, self.BASE_REACH, 'Place Reach')
                and self._move(self.arm, lowered, 'Descend to place')):
            return self._abort('Place sequence failed')
        self._move_torso(self.TORSO_PLACE_HEIGHT, 'Raising torso over the surface')
        self._turn_to_place_surface()
        if not self._move(self.gripper, self.GRIPPER_OPEN, 'Opening gripper'):
            return self._abort('Place sequence failed')
        self._call_link_attacher(self.detach_client, DetachLink.Request(), cube_id, 'detached')
        if not (self._move(self.arm, self.BASE_REACH, 'Lifting arm')
                and self._move(self.arm, self.ARM_FOLD, 'Folding arm')):
            return self._abort('Place sequence failed')
        self._move_torso(self.TORSO_NAV_HEIGHT, 'Lowering torso')

        self.cube_index += 1
        if self.cube_index == len(self.CUBE_SEQUENCE):
            self.get_logger().info('All cubes placed successfully!')
            return 'DONE'
        self.get_logger().info(
            f'--- Moving to next cube: {self.CUBE_SEQUENCE[self.cube_index]} ---')
        return 'GOTO_PICK'

    def _abort(self, reason: str) -> str:
        self.get_logger().error(f'{reason} - aborting task.')
        return 'DONE'

    def _report(self):
        self.get_logger().info('========================================')
        if self.cube_index == len(self.CUBE_SEQUENCE):
            self.get_logger().info('TASK 3 COMPLETE.')
        else:
            self.get_logger().error(
                f'TASK 3 ABORTED: {self.cube_index} of {len(self.CUBE_SEQUENCE)} cubes placed.')
        self.get_logger().info('========================================')

    # Perception

    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        if self.amcl_converged:
            return
        cov_x, cov_y, cov_yaw = (msg.pose.covariance[i] for i in (0, 7, 35))
        self.get_logger().info(
            f'AMCL cov x={cov_x:.4f} y={cov_y:.4f} yaw={cov_yaw:.4f}  '
            f'(threshold: {self.AMCL_COV_XY:.2f}, {self.AMCL_COV_YAW:.2f})',
            throttle_duration_sec=0.5)
        if (cov_x < self.AMCL_COV_XY and cov_y < self.AMCL_COV_XY
                and cov_yaw < self.AMCL_COV_YAW):
            self.amcl_converged = True
            self.get_logger().info(
                f'AMCL converged! cov=({cov_x:.4f}, {cov_y:.4f}, {cov_yaw:.4f})')

    def _on_cube_markers(self, msg: MarkerArray):
        """Take the position of the target cube from detections that agree with each other."""
        if self.state != 'DISCOVER_CUBE':
            return
        target_id = self.CUBE_SEQUENCE[self.cube_index]
        with self.lock:
            for marker in msg.markers:
                position = marker.pose.pose.position
                distance = math.hypot(position.x, position.y)
                if marker.id != target_id or not (
                        self.CUBE_MARKER_MIN_RANGE < distance < self.CUBE_MARKER_MAX_RANGE):
                    continue

                self.cube_detections.append((position.x, position.y, position.z))
                if len(self.cube_detections) < self.CUBE_CONSISTENCY_COUNT:
                    continue
                mean_x, mean_y, mean_z = (
                    sum(values) / len(values) for values in zip(*self.cube_detections))
                if any(math.hypot(x - mean_x, y - mean_y) > self.CUBE_CONSISTENCY_RADIUS
                       for x, y, _ in self.cube_detections):
                    self.cube_detections.clear()
                    continue

                self.cube_position = (mean_x, mean_y, mean_z)
                self.get_logger().info(f'Target cube {marker.id} detected at: '
                                       f'({mean_x:.2f}, {mean_y:.2f}, {mean_z:.2f})')

    # Navigation

    def _load_station_poses(self) -> bool:
        path = os.path.expanduser('~/tiago_ws/found_markers.yaml')
        try:
            with open(path) as file:
                saved = yaml.safe_load(file) or {}
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error(f'Failed to load {path}: {error}')
            return False

        for marker_id, name in ((self.PICK_ID, 'pick'), (self.PLACE_ID, 'place')):
            if f'marker_{marker_id}' not in saved:
                self.get_logger().error(f'Marker {marker_id} not found in saved file')
                continue
            entry = saved[f'marker_{marker_id}']
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(entry['x'])
            pose.pose.position.y = float(entry['y'])
            pose.pose.orientation.z = float(entry['qz'])
            pose.pose.orientation.w = float(entry['qw'])
            self.station_poses[marker_id] = pose
            self.get_logger().info(
                f'Loaded {name} station marker {marker_id} at '
                f'({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})')
        return len(self.station_poses) == 2

    def _navigate_to(self, pose: PoseStamped, timeout=90.0) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('NavigateToPose action server not available')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'Navigating to ({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})...')
        response = self.nav_client.send_goal_async(goal)
        if not self._wait_future(response, 5.0):
            self.get_logger().error('Nav goal send timed out')
            return False
        goal_handle = response.result()
        if not goal_handle.accepted:
            self.get_logger().error('Nav goal rejected')
            return False

        result = goal_handle.get_result_async()
        if not self._wait_future(result, timeout):
            self.get_logger().error('Navigation timed out - cancelling')
            goal_handle.cancel_goal_async()
            return False
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'Navigation ended with status={status}.')
            return False
        self.get_logger().info('Navigation succeeded.')
        return True

    # Motion of the base

    def _turn(self, speed: float):
        command = Twist()
        command.angular.z = speed
        self.cmd_vel_pub.publish(command)

    def _stop(self):
        self.cmd_vel_pub.publish(Twist())

    def _turn_to_place_surface(self):
        self.get_logger().info('Rotating 120 degrees left...')
        start = time.time()
        while time.time() - start < self.PLACE_TURN_ANGLE / self.PLACE_TURN_SPEED:
            self._turn(self.PLACE_TURN_SPEED)
            time.sleep(0.05)
        self._stop()
        time.sleep(0.3)

    # Motion of the joints

    def _calculate_arm_position_from_cube(self) -> list:
        """Joint positions that bring the gripper over the detected cube.

        A linear fit that was found by trial on this arm, not inverse kinematics. The limits
        keep the arm in the range that was tried.
        """
        x, y, z = self.cube_position
        positions = self.BASE_REACH.copy()
        positions[0] = clamp(1.0 + (x - 0.3) * 1.2, 0.8, 2.0)
        positions[1] = clamp(0.3 + y * 1.2, -0.5, 0.9)
        positions[2] = clamp(-0.4 + z * 0.3, -0.6, -0.1)
        positions[4] = clamp(0.5 + z * 0.2, 0.3, 0.7)
        return positions

    def _tilt_head(self, pitch: float) -> bool:
        if self.head_pitch == pitch:
            return True
        if not self._try_move(self.head, [0.0, pitch], f'Tilting to {pitch} rad'):
            return False
        self.head_pitch = pitch
        return True

    def _move_torso(self, height: float, motion: str):
        """Move the torso. The sequences go on without it, since the arm does the work."""
        if not self._move(self.torso, [height], motion):
            self.get_logger().warn(f'{motion} failed - continuing anyway.')

    def _move(self, group: JointGroup, positions, motion: str) -> bool:
        return self._retry(motion, lambda: self._try_move(group, positions, motion))

    def _try_move(self, group: JointGroup, positions, motion: str) -> bool:
        """Send one trajectory point to the controller of the group and wait for the result."""
        if not group.client.wait_for_server(timeout_sec=group.server_timeout):
            self.get_logger().error(f'{group.name} action server not available')
            return False

        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start.sec = group.duration
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = group.joints
        goal.trajectory.points.append(point)

        self.get_logger().info(f'{group.name}: {motion}...')
        response = group.client.send_goal_async(goal)
        if not self._wait_future(response, group.timeout):
            self.get_logger().error(f'{group.name} goal send timed out ({motion})')
            return False
        goal_handle = response.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'{group.name} goal rejected ({motion})')
            return False

        result = goal_handle.get_result_async()
        if not self._wait_future(result, group.timeout):
            self.get_logger().error(f'{group.name} execution timed out ({motion})')
            return False
        error_code = result.result().result.error_code
        if group.must_arrive and error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f'{group.name} execution failed with error code {error_code} ({motion})')
            return False
        self.get_logger().info(f'{group.name}: {motion} complete.')
        return True

    def _call_link_attacher(self, client, request, cube_id: int, outcome: str):
        """Have Gazebo join the cube to the gripper, or release it.

        The sequence goes on if that fails: the closed gripper may hold the cube by friction.
        """
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(f'Cube {cube_id} not {outcome}: service not available.')
            return
        request.model1_name = 'tiago'
        request.link1_name = 'gripper_left_finger_link'
        request.model2_name = f'aruco_cube_exam_id{cube_id}'
        request.link2_name = 'link'
        response = client.call_async(request)
        if not self._wait_future(response, 5.0):
            self.get_logger().warn(f'Cube {cube_id} not {outcome}: no answer.')
        elif not response.result().success:
            self.get_logger().warn(f'Cube {cube_id} not {outcome}: {response.result().message}')
        else:
            self.get_logger().info(f'Cube {cube_id} {outcome}.')

    # Helpers

    def _wait_future(self, future, timeout: float) -> bool:
        """Wait while the executor's threads work. False when the time is up."""
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                return False
            time.sleep(0.02)
        return True

    def _retry(self, name: str, action) -> bool:
        for attempt in range(1, self.MAX_ATTEMPTS + 1):
            if action():
                return True
            self.get_logger().warn(f'{name} failed (attempt {attempt}/{self.MAX_ATTEMPTS})')
            time.sleep(0.5)
        self.get_logger().error(f'{name} failed after {self.MAX_ATTEMPTS} attempts.')
        return False


def main():
    rclpy.init()
    node = TaskThreePickPlace()

    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    time.sleep(1.0)

    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()  # Ctrl-C has shut the context down already


if __name__ == '__main__':
    main()
