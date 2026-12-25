#!/usr/bin/env python3
"""Task 2: find the pick station and the place station and drive to both.

The robot starts at an unknown pose. It localizes itself with AMCL, searches the map for
the ArUco markers of the stations (ID 26 for pick, ID 238 for place) and drives to a pose
in front of each one. Task 3 reads the two poses from ~/tiago_ws/found_markers.yaml.
"""

import math
import os
import random
import subprocess
import time
from collections import deque

import numpy as np
import PyKDL as kdl
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from action_msgs.msg import GoalStatus
from aruco_msgs.msg import MarkerArray
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def kdl_from_msg(translation, rotation) -> kdl.Frame:
    return kdl.Frame(
        kdl.Rotation.Quaternion(rotation.x, rotation.y, rotation.z, rotation.w),
        kdl.Vector(translation.x, translation.y, translation.z))


def kdl_to_map_pose(frame: kdl.Frame) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = frame.p.x()
    pose.pose.position.y = frame.p.y()
    pose.pose.position.z = frame.p.z()
    qx, qy, qz, qw = frame.M.GetQuaternion()
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def grow(cells: np.ndarray, distance: int) -> np.ndarray:
    """Mark every cell that is within ``distance`` rows and columns of a marked one.

    Everything outside the grid counts as marked.
    """
    grown = np.pad(cells, distance, mode='constant', constant_values=True)
    for axis in (0, 1):
        grown = np.logical_or.reduce(
            [np.roll(grown, shift, axis) for shift in range(-distance, distance + 1)])
    return grown[distance:-distance, distance:-distance]


def is_clear_of(point, others, distance: float) -> bool:
    return all(math.hypot(point[0] - x, point[1] - y) >= distance for x, y in others)


class ArucoNavigator(Node):

    PICK_ID = 26
    PLACE_ID = 238
    # The marker that each state is about, and the state that follows.
    TARGET_ID = {'DISCOVER_PICK': PICK_ID, 'GOTO_PICK': PICK_ID,
                 'DISCOVER_PLACE': PLACE_ID, 'GOTO_PLACE': PLACE_ID}
    NEXT_STATE = {'DISCOVER_PICK': 'GOTO_PICK', 'GOTO_PICK': 'DISCOVER_PLACE',
                  'DISCOVER_PLACE': 'GOTO_PLACE', 'GOTO_PLACE': 'DONE'}
    STATION_NAME = {PICK_ID: 'pick', PLACE_ID: 'place'}

    # Which detections count, and how close to a marker the robot stops
    MARKER_MIN_RANGE = 0.3
    MARKER_MAX_RANGE = 6.0
    MARKER_MIN_HEIGHT = 0.0
    MARKER_MAX_HEIGHT = 2.2
    CONSISTENCY_RADIUS = 0.5
    CONSISTENCY_COUNT = 3
    APPROACH_DIST = 0.6
    CLOSE_ENOUGH_DIST = 1.20

    # Search
    SEARCH_SPEED = 0.25
    DISCOVER_SPIN = (2 * math.pi / SEARCH_SPEED) * 1.15
    SCAN_PAN = {'left': 0.4, 'right': -0.8}
    SCAN_HOLD = 1.5
    PATROL_COUNT = 8
    PATROL_MIN_SPACING = 2.0
    PATROL_REVISIT_SPACING = 1.5
    PATROL_MAX_ATTEMPTS = 400
    WALL_CLEARANCE_M = 0.8
    MAP_MARGIN_M = 0.8

    # Localization
    AMCL_COV_XY = 0.07
    AMCL_COV_YAW = 0.15
    LOCALIZE_SPIN_SPEED = 0.4
    LOCALIZE_NUDGE_SPEED = 0.15
    LOCALIZE_NUDGE_DURATION = 1.5
    LOCALIZE_MAX_DURATION = 150.0
    # AMCL starts again from everywhere if, from one check to the next, the sum of the
    # covariances has not fallen below this share of its value.
    LOCALIZE_IMPROVEMENT = 0.7
    LOCALIZE_CHECK_EVERY = 40.0
    LOCALIZE_CHECK_AFTER_ROTATIONS = 2.5

    # Joint positions
    ARM_JOINTS = ['arm_1_joint', 'arm_2_joint', 'arm_3_joint', 'arm_4_joint',
                  'arm_5_joint', 'arm_6_joint', 'arm_7_joint']
    ARM_FOLD = [2.6, -1.5, 0.6, 2.0, 1.2, -1.39, 2.0]
    HEAD_JOINTS = ['head_1_joint', 'head_2_joint']
    HEAD_PITCH_NAV = -0.35
    HEAD_PITCH_SEARCH = -0.05

    # Reaction to obstacles
    SCAN_MAX_RANGE = 10.0
    SAFE_DIST = 0.40
    FRONT_CONE_DEG = 32.0
    REAR_CONE_DEG = 40.0
    EMERGENCY_DEBOUNCE = 3
    MAX_CONSECUTIVE_EMERGENCIES = 3
    BACKUP_SPEED = 0.15
    BACKUP_DURATION = 1.2
    RECOVERY_ROTATE_SPEED = 0.5
    RECOVERY_ROTATE_DURATION = 3.0
    ESCAPE_CLEAR_MIN = 0.50
    ESCAPE_SECTOR_COUNT = 12
    ESCAPE_ROTATE_SPEED = 0.6
    ESCAPE_MAX_ROTATE_DURATION = 4.0
    ESCAPE_FORWARD_SPEED = 0.15
    ESCAPE_FORWARD_DURATION = 1.0
    DANGER_ZONE_CLEARANCE = 1.5
    DANGER_ZONE_COUNT = 20

    def __init__(self):
        super().__init__('aruco_navigator')

        self.state = 'INIT'
        self._steps = {
            'INIT': self._prepare,
            'LOCALIZE': self._localize,
            'DISCOVER_PICK': self._discover,
            'GOTO_PICK': self._go_to_station,
            'DISCOVER_PLACE': self._discover,
            'GOTO_PLACE': self._go_to_station,
            'DONE': self._finish,
        }

        # Stations
        self.approach_poses = {}
        self.marker_frames = {}
        self.sightings = {marker_id: deque(maxlen=self.CONSISTENCY_COUNT)
                          for marker_id in self.STATION_NAME}

        # Search. The robot turns on the spot unless a scan of the head is under way.
        self.latest_map = None
        self.patrol_targets = []
        self.patrol_index = 0
        self.spin_started_at = None
        self._visited_patrol_points = []
        self._danger_zones = []
        self._scan_side = None
        self._scan_started_at = None

        # Localization
        self.amcl_cov = None
        self.amcl_converged = False
        self._last_amcl_xy = None
        self._localize_started_at = None
        self._last_localize_tick = None
        self._last_check_at = 0.0
        self._cov_at_last_check = None
        self._rotation_accumulated = 0.0
        self._rotations_done = 0
        self._nudge_until = None
        self._nudge_direction = 1

        # Goals and motions under way
        self.busy = False
        self.current_goal_id = None
        self._current_goal_handle = None
        self._motion_pending = False
        self.arm_folded = False
        self.head_mode = None

        # Obstacles
        self.emergency = False
        self._obstacle_hits = 0
        self._consecutive_emergencies = 0
        self._last_scan = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_vel_pub = self.create_publisher(
            Twist, '/mobile_base_controller/cmd_vel_unstamped', 10)

        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(MarkerArray, '/aruco_station/markers', self._on_markers, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self.create_subscription(LaserScan, '/scan_raw', self._on_scan, 10)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.head_client = ActionClient(
            self, FollowJointTrajectory, 'head_controller/follow_joint_trajectory')
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
        self.relocalize_client = self.create_client(Empty, '/reinitialize_global_localization')

        self.declare_parameter('head_pitch_nav', self.HEAD_PITCH_NAV)
        self.declare_parameter('head_pitch_search', self.HEAD_PITCH_SEARCH)
        self.declare_parameter('test_teleport', False)
        self.declare_parameter('test_teleport_x', 0.0)
        self.declare_parameter('test_teleport_y', 0.0)
        self.declare_parameter('test_teleport_yaw', 0.0)
        self.declare_parameter('test_teleport_model', 'tiago')
        self._did_test_teleport = False

        self._main_timer = self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f'ArUco navigator ready. Seeking pick={self.PICK_ID}, place={self.PLACE_ID}.')

    # State machine

    def _tick(self):
        """Do one step of the current state, unless something else comes first."""
        if self.emergency:
            self._handle_emergency()
            return

        target_id = self.TARGET_ID.get(self.state)
        if (self.busy and self.current_goal_id == 'patrol'
                and target_id in self.approach_poses):
            self._cancel_goal()
            return
        if self.state in ('GOTO_PICK', 'GOTO_PLACE') and self._stop_if_close_to(target_id):
            return
        if self.busy or self._motion_pending:
            return

        self._steps[self.state]()

    def _prepare(self):
        self._maybe_test_teleport()
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            return
        if not self.arm_folded:
            self._start_motion(self.arm_client, self.ARM_JOINTS, self.ARM_FOLD, 5,
                               self._on_arm_folded)
            return
        if not self._bring_head_to('nav'):
            return

        self._trigger_localization()
        self._enter('LOCALIZE')
        self._localize_started_at = self.get_clock().now()
        self._last_localize_tick = time.time()
        self.get_logger().info('State: LOCALIZE')

    def _localize(self):
        """Turn on the spot until AMCL has converged, or for LOCALIZE_MAX_DURATION at most."""
        elapsed = self._seconds_since(self.spin_started_at)
        timed_out = (self._seconds_since(self._localize_started_at)
                     >= self.LOCALIZE_MAX_DURATION)
        if self.amcl_converged or timed_out:
            self._stop()
            if not self.amcl_converged:
                self.get_logger().warn(
                    f'AMCL not converged after {self.LOCALIZE_MAX_DURATION:.0f}s, '
                    f'proceeding anyway.')
            self._enter('DISCOVER_PICK')
            self._build_patrol()
            self._announce(f'State: DISCOVER_PICK (marker {self.PICK_ID})')
            return

        if (self._rotation_accumulated >= self.LOCALIZE_CHECK_AFTER_ROTATIONS * 2 * math.pi
                and elapsed - self._last_check_at >= self.LOCALIZE_CHECK_EVERY):
            self._last_check_at = elapsed
            self._retrigger_localization_if_stagnant()
        self._turn_and_nudge()

    def _discover(self):
        """Search for the station of this state until its marker is confirmed."""
        if self.TARGET_ID[self.state] not in self.approach_poses:
            self._search_step()
            return
        self._stop()
        self._scan_side = None
        next_state = self.NEXT_STATE[self.state]
        self._announce(f'State: {self.state} -> {next_state}')
        self._enter(next_state)

    def _go_to_station(self):
        if self._bring_head_to('search'):
            target_id = self.TARGET_ID[self.state]
            self._send_goal(self.STATION_NAME[target_id], self.approach_poses[target_id])

    def _finish(self):
        self._announce('TASK 2 COMPLETE: Both stations found.')
        self._save_station_poses()
        self._main_timer.cancel()

    def _stop_if_close_to(self, marker_id: int) -> bool:
        """End the drive to a station early, once the robot is close enough to its marker."""
        if self._last_amcl_xy is None:
            return False
        marker = self.marker_frames[marker_id].p
        distance = math.hypot(self._last_amcl_xy[0] - marker.x(),
                              self._last_amcl_xy[1] - marker.y())
        if distance > self.CLOSE_ENOUGH_DIST:
            return False

        next_state = self.NEXT_STATE[self.state]
        self._announce(f'STATION REACHED: {self.STATION_NAME[marker_id]}',
                       f'Distance: {distance:.2f}m from marker {marker_id}',
                       f'State -> {next_state}')
        if self.busy:
            self._cancel_goal()
            self.busy = False
            self.current_goal_id = None
        self._enter(next_state)
        return True

    def _enter(self, state: str):
        """Change to a state; a search in it starts with a turn on the spot and a new patrol."""
        self.state = state
        self.spin_started_at = self.get_clock().now()
        self.patrol_index = 0
        self.patrol_targets = []

    # Subscriptions

    def _on_map(self, msg: OccupancyGrid):
        self.latest_map = msg

    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        position = msg.pose.pose.position
        self._last_amcl_xy = (position.x, position.y)
        self.amcl_cov = tuple(msg.pose.covariance[i] for i in (0, 7, 35))
        if self.amcl_converged:
            return
        cov_x, cov_y, cov_yaw = self.amcl_cov
        self.get_logger().info(
            f'AMCL cov x={cov_x:.4f} y={cov_y:.4f} yaw={cov_yaw:.4f}',
            throttle_duration_sec=2.0)
        if (cov_x < self.AMCL_COV_XY and cov_y < self.AMCL_COV_XY
                and cov_yaw < self.AMCL_COV_YAW):
            self.amcl_converged = True
            self.get_logger().info(
                f'AMCL converged. cov=({cov_x:.4f}, {cov_y:.4f}, {cov_yaw:.4f})')

    def _on_scan(self, msg: LaserScan):
        self._last_scan = msg
        if not msg.ranges:
            return
        blocked = self._sector_min_range(0.0, self.FRONT_CONE_DEG) < self.SAFE_DIST
        self._obstacle_hits = self._obstacle_hits + 1 if blocked else 0
        if self._obstacle_hits >= self.EMERGENCY_DEBOUNCE:
            self.emergency = True

    def _on_markers(self, msg: MarkerArray):
        if not msg.markers:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', msg.header.frame_id, Time(), timeout=Duration(seconds=0.5)).transform
        except TransformException:
            return
        source_in_map = kdl_from_msg(transform.translation, transform.rotation)

        for marker in msg.markers:
            if marker.id not in self.STATION_NAME or marker.id in self.approach_poses:
                continue
            pose = marker.pose.pose
            distance = math.hypot(pose.position.x, pose.position.y)
            if (self.MARKER_MIN_RANGE < distance < self.MARKER_MAX_RANGE
                    and self.MARKER_MIN_HEIGHT < pose.position.z < self.MARKER_MAX_HEIGHT):
                self._add_sighting(
                    marker.id, source_in_map * kdl_from_msg(pose.position, pose.orientation))

    def _add_sighting(self, marker_id: int, marker_in_map: kdl.Frame):
        """Confirm a station once the last few sightings of its marker agree."""
        x, y = marker_in_map.p.x(), marker_in_map.p.y()
        sightings = self.sightings[marker_id]
        sightings.append((x, y))
        if len(sightings) < self.CONSISTENCY_COUNT:
            return
        mean_x, mean_y = (sum(values) / len(values) for values in zip(*sightings))
        if any(math.hypot(seen_x - mean_x, seen_y - mean_y) > self.CONSISTENCY_RADIUS
               for seen_x, seen_y in sightings):
            sightings.clear()
            return

        self.marker_frames[marker_id] = marker_in_map
        self.approach_poses[marker_id] = self._compute_approach(marker_in_map)
        self.get_logger().info(f'Locked marker {marker_id} at ({x:.2f},{y:.2f})')

    def _compute_approach(self, marker: kdl.Frame) -> PoseStamped:
        """The pose APPROACH_DIST away from the marker on the side of the robot, facing it.

        The normal of the marker gives the direction only while the robot's position is unknown.
        """
        if self._last_amcl_xy is not None:
            dx = self._last_amcl_xy[0] - marker.p.x()
            dy = self._last_amcl_xy[1] - marker.p.y()
        else:
            normal = marker.M * kdl.Vector(0.0, 0.0, 1.0)
            dx, dy = normal.x(), normal.y()
        length = math.hypot(dx, dy)
        dx, dy = (dx / length, dy / length) if length >= 1e-6 else (1.0, 0.0)
        return kdl_to_map_pose(kdl.Frame(
            kdl.Rotation.RotZ(math.atan2(-dy, -dx)),
            kdl.Vector(marker.p.x() + dx * self.APPROACH_DIST,
                       marker.p.y() + dy * self.APPROACH_DIST, 0.0)))

    # Localization

    def _trigger_localization(self):
        if self.relocalize_client.wait_for_service(timeout_sec=3.0):
            self.relocalize_client.call_async(Empty.Request())
            self.get_logger().info('AMCL global localization triggered.')
        else:
            self.get_logger().warn('Global localization service not available.')

    def _retrigger_localization_if_stagnant(self):
        covariance = sum(self.amcl_cov) if self.amcl_cov is not None else float('inf')
        previous = self._cov_at_last_check
        self._cov_at_last_check = covariance
        if previous is not None and not covariance < previous * self.LOCALIZE_IMPROVEMENT:
            self.get_logger().warn('Covariance stagnant. Retriggering localization.')
            self._trigger_localization()

    def _turn_and_nudge(self):
        """Turn, and after every full turn drive a little, forwards and backwards by turns.

        The nudges tell poses apart that look the same while the robot turns on the spot.
        """
        now = time.time()
        turned = self.LOCALIZE_SPIN_SPEED * (now - self._last_localize_tick)
        self._last_localize_tick = now

        if self._nudge_until is not None:
            if now < self._nudge_until:
                self._publish_velocity(
                    linear=self._nudge_direction * self.LOCALIZE_NUDGE_SPEED)
            else:
                self._nudge_until = None
                self._stop()
            return

        self._rotation_accumulated += turned
        rotations = int(self._rotation_accumulated // (2 * math.pi))
        if rotations > self._rotations_done:
            self._rotations_done = rotations
            self._nudge_direction = 1 if rotations % 2 == 1 else -1
            self._nudge_until = now + self.LOCALIZE_NUDGE_DURATION
            self._stop()
            return
        self._publish_velocity(angular=self.LOCALIZE_SPIN_SPEED)

    # Search

    def _search_step(self):
        """Turn on the spot, scan with the head to the left and right, drive to a viewpoint."""
        if self._scan_side is not None:
            if self._seconds_since(self._scan_started_at) < self.SCAN_HOLD:
                return
            if self._scan_side == 'left':
                self._scan('right')
            else:
                self._scan_side = None
                self._go_to_next_viewpoint()
            return

        if self._seconds_since(self.spin_started_at) < self.DISCOVER_SPIN:
            if self._bring_head_to('search'):
                self._publish_velocity(angular=self.SEARCH_SPEED)
            return
        self._stop()
        if not self._bring_head_to('nav'):
            return
        if not self.patrol_targets:
            self._build_patrol()
        if not self.patrol_targets:
            self.get_logger().warn('No patrol targets. Spinning more.')
            self.spin_started_at = self.get_clock().now()
            return
        self._scan('left')

    def _scan(self, side: str):
        pan = self.SCAN_PAN[side]
        self._scan_side = side
        self._scan_started_at = self.get_clock().now()
        self.get_logger().info(f'Scanning: {abs(math.degrees(pan)):.0f} degrees {side}')
        if self.head_client.wait_for_server(timeout_sec=1.0):
            sent = self.head_client.send_goal_async(self._trajectory_goal(
                self.HEAD_JOINTS, [pan, self._head_pitch('search')], 1))
            rclpy.spin_until_future_complete(self, sent, timeout_sec=2.0)

    def _go_to_next_viewpoint(self):
        self.get_logger().info('Scan complete, moving to the next viewpoint')
        x, y = self.patrol_targets[self.patrol_index]
        self.patrol_index = (self.patrol_index + 1) % len(self.patrol_targets)
        if self.patrol_index == 0:
            self._build_patrol()
        self._send_goal('patrol', kdl_to_map_pose(
            kdl.Frame(kdl.Rotation.Identity(), kdl.Vector(x, y, 0.0))))

    def _build_patrol(self):
        """Draw the next viewpoints at random from the free cells of the map.

        They keep a distance from each other, from the viewpoints of earlier patrols and from
        the places where the robot got stuck. If too few cells meet that, the older half of
        the earlier viewpoints no longer counts, and in the end any free cell will do.
        """
        self.patrol_targets = []
        cells = self._viewpoint_candidates()
        if len(cells) == 0:
            return
        rng = random.Random()
        chosen = []
        visited = self._visited_patrol_points
        self._draw_viewpoints(rng, cells, chosen, visited)
        if len(visited) > self.PATROL_COUNT:
            visited = visited[len(visited) // 2:]
        self._draw_viewpoints(rng, cells, chosen, visited)
        while len(chosen) < self.PATROL_COUNT:
            chosen.append(cells[rng.randrange(len(cells))])

        self.patrol_targets = [(float(x), float(y)) for x, y in chosen]
        self._visited_patrol_points.extend(self.patrol_targets)

    def _draw_viewpoints(self, rng, cells, chosen, visited):
        """Fill ``chosen`` up to PATROL_COUNT, as far as PATROL_MAX_ATTEMPTS draws allow."""
        for _ in range(self.PATROL_MAX_ATTEMPTS):
            if len(chosen) == self.PATROL_COUNT:
                return
            cell = cells[rng.randrange(len(cells))]
            if (is_clear_of(cell, chosen, self.PATROL_MIN_SPACING)
                    and is_clear_of(cell, visited, self.PATROL_REVISIT_SPACING)
                    and is_clear_of(cell, self._danger_zones, self.DANGER_ZONE_CLEARANCE)):
                chosen.append(cell)

    def _viewpoint_candidates(self) -> np.ndarray:
        """Map coordinates (x, y) of the free cells, if possible of those clear of walls."""
        if self.latest_map is None:
            return np.empty((0, 2))
        info = self.latest_map.info
        grid = np.array(self.latest_map.data, dtype=np.int8).reshape((info.height, info.width))
        free = grid == 0
        if not free.any():
            return np.empty((0, 2))

        origin = np.array([info.origin.position.x, info.origin.position.y])

        def centres(cells):
            return origin + (cells[:, ::-1] + 0.5) * info.resolution

        free_cells = np.argwhere(free)
        clearance = max(1, math.ceil(self.WALL_CLEARANCE_M / info.resolution))
        clear_cells = np.argwhere(free & ~grow(~free, clearance))
        points = centres(clear_cells if len(clear_cells) else free_cells)

        lowest = origin + free_cells.min(axis=0)[::-1] * info.resolution + self.MAP_MARGIN_M
        highest = origin + free_cells.max(axis=0)[::-1] * info.resolution - self.MAP_MARGIN_M
        inside = np.all((lowest < points) & (points < highest), axis=1)
        return points[inside] if inside.any() else centres(free_cells)

    # Nav2 goals

    def _send_goal(self, goal_id: str, pose: PoseStamped):
        pose.header.stamp = self.get_clock().now().to_msg()
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.busy = True
        self.current_goal_id = goal_id
        self.get_logger().info(
            f'Nav2 goal ({goal_id}): '
            f'({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})')
        self.nav_client.send_goal_async(goal).add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.busy = False
            self.spin_started_at = self.get_clock().now()
            return
        self._current_goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        status = future.result().status
        goal_id = self.current_goal_id
        self.busy = False
        self.current_goal_id = None
        self.spin_started_at = self.get_clock().now()

        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'Goal "{goal_id}" ended status={status}. Retrying.')
        elif goal_id == 'place':
            self.get_logger().info('Place station reached via Nav2.')
            self._enter('DONE')
        else:
            self._consecutive_emergencies = 0
            if goal_id == 'pick':
                self.get_logger().info('Pick station reached via Nav2.')
                self._enter('DISCOVER_PLACE')

    def _cancel_goal(self):
        if self._current_goal_handle:
            self._current_goal_handle.cancel_goal_async()

    # Obstacles

    def _handle_emergency(self):
        """Stop at an obstacle and make room. The state then goes on from there."""
        self.emergency = False
        self._obstacle_hits = 0
        self._consecutive_emergencies += 1
        if self.busy:
            self.get_logger().warn('Obstacle detected. Cancelling goal.')
            self._cancel_goal()
        else:
            self.get_logger().warn('Obstacle detected. Recovering.')
        self._stop()

        escalated = self._consecutive_emergencies >= self.MAX_CONSECUTIVE_EMERGENCIES
        if escalated:
            self._consecutive_emergencies = 0
        if self._sector_min_range(180.0, self.REAR_CONE_DEG) >= self.ESCAPE_CLEAR_MIN:
            self._back_up(escalated)
        else:
            self._escape_forwards(escalated)

        self.busy = False
        self.current_goal_id = None
        self.spin_started_at = self.get_clock().now()

    def _back_up(self, escalated: bool):
        self._rotate(0.0, self.BACKUP_DURATION)  # stand still first
        self._drive(-self.BACKUP_SPEED, self.BACKUP_DURATION)
        if escalated:
            self._rotate(random.choice([1, -1]) * self.RECOVERY_ROTATE_SPEED,
                         self.RECOVERY_ROTATE_DURATION)

    def _escape_forwards(self, escalated: bool):
        """Turn towards the sector with the most room and drive a little."""
        self.get_logger().warn('Wedged. Scanning for clearest heading.')
        if self._last_amcl_xy is not None:
            self._danger_zones.append(self._last_amcl_xy)
            self._danger_zones = self._danger_zones[-self.DANGER_ZONE_COUNT:]

        heading = self._clearest_heading()
        duration = min(abs(math.radians(heading)) / self.ESCAPE_ROTATE_SPEED,
                       self.ESCAPE_MAX_ROTATE_DURATION)
        if escalated:
            duration *= 1.5
        self._rotate(math.copysign(self.ESCAPE_ROTATE_SPEED, heading), duration)

        front = self._sector_min_range(0.0, self.FRONT_CONE_DEG)
        if front >= self.ESCAPE_CLEAR_MIN and self.state != 'LOCALIZE':
            self._drive(self.ESCAPE_FORWARD_SPEED, self.ESCAPE_FORWARD_DURATION)

    def _clearest_heading(self) -> float:
        """Middle of the sector with the farthest nearest obstacle, in degrees."""
        width = 360.0 / self.ESCAPE_SECTOR_COUNT
        headings = [-180.0 + k * width for k in range(self.ESCAPE_SECTOR_COUNT)]
        return max(headings, key=lambda heading: self._sector_min_range(heading, width / 2.0))

    def _sector_min_range(self, center_deg: float, half_width_deg: float) -> float:
        """Distance to the nearest obstacle in a sector of the last laser scan."""
        nearest = float('inf')
        scan = self._last_scan
        center = math.radians(center_deg)
        half_width = math.radians(half_width_deg)
        for i, distance in enumerate(scan.ranges):
            if not scan.range_min < distance < self.SCAN_MAX_RANGE:
                continue
            offset = scan.angle_min + i * scan.angle_increment - center
            if abs(math.atan2(math.sin(offset), math.cos(offset))) <= half_width:
                nearest = min(nearest, distance)
        return nearest

    # Motion of the base

    def _publish_velocity(self, linear=0.0, angular=0.0):
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self.cmd_vel_pub.publish(command)

    def _stop(self):
        self._publish_velocity()

    def _drive(self, speed: float, duration: float):
        for _ in range(int(duration * 10)):
            self._publish_velocity(linear=speed)
            time.sleep(0.1)
        self._stop()

    def _rotate(self, speed: float, duration: float):
        """Turn for the given time, with a ramp at the beginning and at the end."""
        ramp = min(0.3, duration / 2.0)
        start = time.time()
        end = start + duration
        while (now := time.time()) < end:
            scale = min(1.0, (now - start) / ramp, (end - now) / ramp)
            self._publish_velocity(angular=speed * scale)
            time.sleep(0.1)
        self._stop()

    # Motion of the joints

    def _head_pitch(self, mode: str) -> float:
        return float(self.get_parameter(f'head_pitch_{mode}').value)

    def _bring_head_to(self, mode: str) -> bool:
        """True once the head is in the mode 'nav' or 'search'. Until then it moves there."""
        if self.head_mode == mode:
            return True
        self._start_motion(self.head_client, self.HEAD_JOINTS, [0.0, self._head_pitch(mode)], 2,
                           lambda: self._on_head_tilted(mode))
        return False

    def _on_head_tilted(self, mode: str):
        self.head_mode = mode

    def _on_arm_folded(self):
        self.arm_folded = True

    def _start_motion(self, client, joints, positions, duration: int, on_end):
        """Start a motion of some joints. The states wait until ``on_end`` has been called."""
        if not client.wait_for_server(timeout_sec=1.0):
            return
        self._motion_pending = True

        def on_response(future):
            goal_handle = future.result()
            if goal_handle.accepted:
                goal_handle.get_result_async().add_done_callback(on_result)
            else:
                self._motion_pending = False

        def on_result(_):
            self._motion_pending = False
            on_end()

        goal = self._trajectory_goal(joints, positions, duration)
        client.send_goal_async(goal).add_done_callback(on_response)

    @staticmethod
    def _trajectory_goal(joints, positions, duration: int) -> FollowJointTrajectory.Goal:
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = duration
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = joints
        goal.trajectory.points.append(point)
        return goal

    # Helpers

    def _maybe_test_teleport(self):
        """Move the robot in Gazebo once, so that a test starts away from the mapping start."""
        if self._did_test_teleport:
            return
        self._did_test_teleport = True
        if not self.get_parameter('test_teleport').value:
            return
        x = float(self.get_parameter('test_teleport_x').value)
        y = float(self.get_parameter('test_teleport_y').value)
        yaw = float(self.get_parameter('test_teleport_yaw').value)
        model = self.get_parameter('test_teleport_model').value
        command = ['gz', 'model', '-m', model,
                   '-x', str(x), '-y', str(y), '-z', '0.0', '-Y', str(yaw)]
        try:
            subprocess.run(command, timeout=5.0, check=True, capture_output=True, text=True)
        except (OSError, subprocess.SubprocessError) as error:
            self.get_logger().error(f'Teleport failed: {error}')

    def _seconds_since(self, start) -> float:
        return (self.get_clock().now() - start).nanoseconds * 1e-9

    def _announce(self, *lines: str):
        rule = '=' * 50
        for line in (rule, *lines, rule):
            self.get_logger().info(line)

    def _save_station_poses(self):
        saved = {}
        for marker_id, approach in self.approach_poses.items():
            position, orientation = approach.pose.position, approach.pose.orientation
            saved[f'marker_{marker_id}'] = {
                'x': float(position.x), 'y': float(position.y), 'z': float(position.z),
                'qx': float(orientation.x), 'qy': float(orientation.y),
                'qz': float(orientation.z), 'qw': float(orientation.w),
            }
        path = os.path.expanduser('~/tiago_ws/found_markers.yaml')
        with open(path, 'w') as file:
            yaml.dump(saved, file, default_flow_style=False)
        self.get_logger().info(f'Saved: {path}')


def main():
    rclpy.init()
    node = ArucoNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
