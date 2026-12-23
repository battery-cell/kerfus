#!/usr/bin/env python3
"""Autonomous area traversal / patrol node for Kerfus traversal mode.

Drives Kerfus continuously (or once) through either a custom YAML waypoint
list, an auto-generated obstacle-cleared coverage tour of ``/map``, or a
named polygon zone selected at runtime.

How this script works:
  1. Inputs: subscribes to ``/map`` (OccupancyGrid, ``TRANSIENT_LOCAL`` QoS),
     ``/goal_pose`` (PoseStamped, pauses patrol when a user sends a manual RViz
     goal), ``/kerfus/patrol_control`` (String commands: ``pause``/``stop``,
     ``resume``, ``patrol_zone:<id_or_name>``), and TF2 (``map -> base_footprint``).
     Optionally loads waypoints from ``waypoints_file`` and named zones from
     ``zones_file`` (or derived from ``map_file``).
  2. Core loop: runs every 1.0 s (``_tick``). On first run without custom
     waypoints, builds a coverage tour via BFS reachability flood-fill,
     obstacle-cleared grid sampling, optional polygon filtering, nearest-neighbor
     ordering, and 2-opt tour shortening. Dispatches waypoints sequentially to
     Nav2's ``navigate_to_pose`` action, handling pauses, timeouts, manual
     overrides, and optional looping.
  3. Outputs: sends ``NavigateToPose`` goals to Nav2 and publishes the tour
     path and waypoint cylinders on ``/kerfus/waypoints`` (MarkerArray).
"""

from collections import deque
import math
import os
import time
import yaml

from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from kerfus_nav.map_zones import (
    default_zones_path_for_map,
    load_zones,
    point_in_polygon,
)


# --- ROS 2 Node ---


class AreaTraverser(Node):
    """Autonomous waypoint and full-area coverage patrol node using Nav2."""

    def __init__(self):
        """Declare patrol parameters, set up ROS interfaces, and start the patrol timer."""
        super().__init__('area_traverser')

        # --- Parameters ---
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('zones_file', '')
        self.declare_parameter('map_file', '')
        self.declare_parameter('waypoint_spacing_m', 1.6)
        self.declare_parameter('clearance_m', 0.42)
        self.declare_parameter('loop_patrol', True)
        self.declare_parameter('pause_at_waypoint_sec', 1.0)
        self.declare_parameter('goal_timeout_sec', 60.0)
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('map_frame', 'map')

        self.waypoints_file = str(self.get_parameter('waypoints_file').value)
        zones_param = str(self.get_parameter('zones_file').value).strip()
        map_param = str(self.get_parameter('map_file').value).strip()
        # Resolve zones file explicitly, or fall back to the sibling zones file for map_file.
        if zones_param:
            self.zones_file = os.path.abspath(os.path.expanduser(zones_param))
        elif map_param:
            self.zones_file = default_zones_path_for_map(
                os.path.abspath(os.path.expanduser(map_param))
            )
        else:
            self.zones_file = ''
        self.waypoint_spacing = float(self.get_parameter('waypoint_spacing_m').value)
        self.clearance_m = float(self.get_parameter('clearance_m').value)
        self.loop_patrol = bool(self.get_parameter('loop_patrol').value)
        self.pause_sec = float(self.get_parameter('pause_at_waypoint_sec').value)
        self.goal_timeout = float(self.get_parameter('goal_timeout_sec').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)

        # --- ROS Subscriptions, Publishers, TF & Nav2 Action Client ---
        # TRANSIENT_LOCAL ensures we receive the latched map immediately from map_server.
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.manual_goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self._manual_goal_cb, 10
        )
        self.patrol_ctrl_sub = self.create_subscription(
            String, '/kerfus/patrol_control', self._patrol_control_cb, 10
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/kerfus/waypoints', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # --- Patrol State ---
        self.latest_map = None
        self.waypoints = []
        self.current_idx = 0
        self.active_goal_handle = None
        self.goal_start_wall = 0.0
        self.next_dispatch_wall = 0.0
        self.finished = False
        self.paused = False
        self._self_canceled = False
        self.active_zone_polygon = None
        self.active_zone_fallback_goal = None

        if self.waypoints_file:
            self._load_waypoints_file(self.waypoints_file)

        self.timer = self.create_timer(1.0, self._tick)
        self.get_logger().info('AreaTraverser initialized — waiting for map, localization & Nav2...')

    # --- Topic Callbacks & Patrol Controls ---

    def _map_cb(self, msg: OccupancyGrid):
        """Cache the latest OccupancyGrid published on ``/map``."""
        self.latest_map = msg

    def _manual_goal_cb(self, _msg: PoseStamped):
        """Temporarily yield patrol for 25 seconds when a manual RViz goal is sent."""
        self.get_logger().info(
            'Manual RViz goal detected — pausing autonomous patrol for 25 seconds.'
        )
        self.next_dispatch_wall = time.monotonic() + 25.0
        self.active_goal_handle = None

    def _patrol_control_cb(self, msg: String):
        """Handle runtime patrol commands: ``pause``/``stop``, ``resume``, or ``patrol_zone:<id>``."""
        cmd = (msg.data or '').strip()
        low = cmd.lower()
        if low in ('pause', 'stop'):
            self.paused = True
            if self.active_goal_handle is not None:
                try:
                    self._self_canceled = True
                    self.active_goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self.active_goal_handle = None
            self.get_logger().info(f'Patrol paused via /kerfus/patrol_control ({cmd}).')
        elif low == 'resume':
            self.paused = False
            self.finished = False
            # Leaving a zone patrol clears its polygon and triggers fresh full-map generation.
            if self.active_zone_polygon is not None:
                self.active_zone_polygon = None
                self.active_zone_fallback_goal = None
                self.waypoints = []
                self.current_idx = 0
            self.next_dispatch_wall = 0.0
            self.get_logger().info('Resuming full-map autonomous patrol.')
        elif low.startswith('patrol_zone:'):
            zone_id = cmd.split(':', 1)[1].strip()
            self._start_zone_patrol(zone_id)

    def _start_zone_patrol(self, zone_id: str):
        """Restrict coverage patrol to a named polygon zone loaded from ``zones_file``."""
        if not self.zones_file or not os.path.isfile(self.zones_file):
            self.get_logger().warn(f'Cannot patrol zone "{zone_id}": no zones file available.')
            return
        zones = load_zones(self.zones_file)
        target = next(
            (z for z in zones if z.id == zone_id or z.name.lower() == zone_id.lower()),
            None,
        )
        if target is None:
            self.get_logger().warn(f'Zone "{zone_id}" not found in {self.zones_file}.')
            return
        if self.active_goal_handle is not None:
            try:
                self._self_canceled = True
                self.active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.active_goal_handle = None
        self.active_zone_polygon = target.polygon if len(target.polygon) >= 3 else None
        self.active_zone_fallback_goal = (target.goal_x, target.goal_y, target.goal_yaw)
        self.waypoints = []
        self.current_idx = 0
        self.finished = False
        self.paused = False
        self.next_dispatch_wall = 0.0
        self.get_logger().info(f'Switching patrol to named area "{target.name}".')

    # --- Waypoint Loading & TF Helpers ---

    def _load_waypoints_file(self, path: str):
        """Load custom ``(x, y, yaw)`` patrol waypoints from a YAML file."""
        try:
            with open(path, 'r', encoding='utf-8') as f:
                raw = yaml.safe_load(f) or {}
            pts = raw.get('waypoints', [])
            self.waypoints = [
                (float(p['x']), float(p['y']), float(p.get('yaw', 0.0))) for p in pts
            ]
            self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints from {path}')
        except Exception as exc:
            self.get_logger().error(f'Failed to load waypoints file {path}: {exc}')

    def _get_robot_pose(self):
        """Look up the robot's current ``(x, y)`` position in ``map_frame`` via TF2.

        Returns ``None`` if localization is not publishing the transform yet.
        """
        try:
            # Time() (zero timestamp) fetches the latest available transform in the buffer.
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, rclpy.time.Time()
            )
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    # --- Coverage Tour Generation ---

    def _generate_coverage_waypoints(self, grid: OccupancyGrid, rx: float, ry: float):
        """Generate an ordered list of obstacle-cleared ``(x, y, yaw)`` coverage waypoints.

        Pipeline:
          1. BFS flood-fill from the robot's cell to find reachable free space.
          2. Sample a regular grid at ``waypoint_spacing`` keeping only cells clear
             of obstacles/unknown space (and inside ``active_zone_polygon`` if set).
          3. Order waypoints with a greedy nearest-neighbor tour from the robot.
          4. Shorten the closed tour via 2-opt edge swaps and aim each waypoint's
             heading toward the next one.
        """
        width = grid.info.width
        height = grid.info.height
        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y
        data = grid.data

        if width == 0 or height == 0:
            return []

        clearance_cells = max(1, int(math.ceil(self.clearance_m / res)))
        step_cells = max(4, int(round(self.waypoint_spacing / res)))

        def is_safe(cx: int, cy: int) -> bool:
            """Return True if every cell within ``clearance_cells`` of ``(cx, cy)`` is free (0)."""
            if cx < clearance_cells or cx >= width - clearance_cells:
                return False
            if cy < clearance_cells or cy >= height - clearance_cells:
                return False
            if data[cy * width + cx] != 0:
                return False
            for yy in range(cy - clearance_cells, cy + clearance_cells + 1):
                row = yy * width
                for xx in range(cx - clearance_cells, cx + clearance_cells + 1):
                    val = data[row + xx]
                    if val != 0:  # reject occupied (>0) or unknown (-1)
                        return False
            return True

        # Step 1: 4-connected BFS flood-fill of traversable cells (0 <= val < 50) from the
        # robot's current cell so disconnected rooms or pockets are never selected.
        start_x = int(round((rx - ox) / res))
        start_y = int(round((ry - oy) / res))
        start_x = max(0, min(width - 1, start_x))
        start_y = max(0, min(height - 1, start_y))

        reachable = set()
        q = deque([(start_x, start_y)])
        reachable.add((start_x, start_y))
        while q:
            cx, cy = q.popleft()
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < width and 0 <= ny < height and (nx, ny) not in reachable:
                    if 0 <= data[ny * width + nx] < 50:
                        reachable.add((nx, ny))
                        q.append((nx, ny))

        # Step 2: Sample candidate waypoints on a uniform grid, offset by half a step.
        raw_points = []
        offset = step_cells // 2
        for cy in range(offset, height - offset, step_cells):
            for cx in range(offset, width - offset, step_cells):
                if (cx, cy) in reachable and is_safe(cx, cy):
                    # Convert cell indices to world meters (+0.5 aims at cell center).
                    wx = ox + (cx + 0.5) * res
                    wy = oy + (cy + 0.5) * res
                    if self.active_zone_polygon is not None and not point_in_polygon(
                        wx, wy, self.active_zone_polygon
                    ):
                        continue
                    raw_points.append((wx, wy))

        if not raw_points:
            # Small zones may contain no grid sample; fall back to the zone's anchor goal.
            if self.active_zone_fallback_goal is not None:
                return [self.active_zone_fallback_goal]
            return []

        # Step 3: Build an initial tour greedily by always visiting the closest remaining point.
        remaining = list(raw_points)
        ordered = []
        cur_x, cur_y = rx, ry
        while remaining:
            best_i = min(
                range(len(remaining)),
                key=lambda i: math.hypot(remaining[i][0] - cur_x, remaining[i][1] - cur_y),
            )
            nxt = remaining.pop(best_i)
            ordered.append(nxt)
            cur_x, cur_y = nxt

        # Step 4: 2-opt local optimization — uncross pairs of edges (a->b, c->d) by reversing
        # the segment between them whenever replacing them with (a->c, b->d) shortens the tour.
        n = len(ordered)
        if n >= 4:
            improved = True
            iters = 0
            while improved and iters < 50:
                improved = False
                iters += 1
                for i in range(n - 2):
                    for j in range(i + 2, n):
                        a, b = ordered[i], ordered[i + 1]
                        c, d = ordered[j], ordered[(j + 1) % n]
                        old_d = math.hypot(a[0] - b[0], a[1] - b[1]) + math.hypot(
                            c[0] - d[0], c[1] - d[1]
                        )
                        new_d = math.hypot(a[0] - c[0], a[1] - c[1]) + math.hypot(
                            b[0] - d[0], b[1] - d[1]
                        )
                        if new_d + 1e-4 < old_d:
                            ordered[i + 1 : j + 1] = reversed(ordered[i + 1 : j + 1])
                            improved = True

        # Assign each waypoint a heading pointing smoothly toward the following waypoint.
        waypoints = []
        for i, (wx, wy) in enumerate(ordered):
            nx, ny = ordered[(i + 1) % n]
            yaw = math.atan2(ny - wy, nx - wx) if n > 1 else 0.0
            waypoints.append((wx, wy, yaw))

        return waypoints

    # --- RViz Visualization ---

    def _publish_markers(self):
        """Publish the planned patrol path (LINE_STRIP) and waypoint cylinders to RViz."""
        if not self.waypoints:
            return
        ma = MarkerArray()
        # Prepend DELETEALL so previous waypoint sets are removed cleanly on replan/zone switch.
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        now = self.get_clock().now().to_msg()
        line = Marker()
        line.header.frame_id = self.map_frame
        line.header.stamp = now
        line.ns = 'tour_path'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.04
        line.color.r, line.color.g, line.color.b, line.color.a = 0.1, 0.85, 0.95, 0.75

        for idx, (wx, wy, _) in enumerate(self.waypoints):
            p = Point(x=wx, y=wy, z=0.06)
            line.points.append(p)

            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now
            m.ns = 'waypoints'
            m.id = idx + 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = wx
            m.pose.position.y = wy
            m.pose.position.z = 0.08
            is_cur = idx == self.current_idx
            m.scale.x = 0.22 if is_cur else 0.14
            m.scale.y = 0.22 if is_cur else 0.14
            m.scale.z = 0.16 if is_cur else 0.08
            if is_cur:
                # Highlight the active target waypoint in green; others in cyan.
                m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.3, 0.95
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.7, 0.95, 0.75
            ma.markers.append(m)

        if self.loop_patrol and len(self.waypoints) > 2:
            wx, wy, _ = self.waypoints[0]
            line.points.append(Point(x=wx, y=wy, z=0.06))

        ma.markers.append(line)
        self.marker_pub.publish(ma)

    # --- Patrol Loop & Nav2 Action Flow ---

    def _tick(self):
        """Generate waypoints if needed, enforce timeouts/pauses, and send the next goal."""
        if self.finished or self.paused:
            return
        if not self.nav_client.server_is_ready():
            return

        if not self.waypoints:
            if self.latest_map is None:
                return
            pose = self._get_robot_pose()
            if pose is None:
                return
            self.waypoints = self._generate_coverage_waypoints(self.latest_map, pose[0], pose[1])
            if not self.waypoints:
                self.get_logger().warn('No navigable waypoints found on /map yet — retrying...')
                return
            self.get_logger().info(
                f'Generated autonomous traversal tour with {len(self.waypoints)} waypoints.'
            )
            self._publish_markers()

        if self.active_goal_handle is not None:
            if time.monotonic() - self.goal_start_wall > self.goal_timeout:
                self.get_logger().warn(
                    f'Waypoint {self.current_idx + 1}/{len(self.waypoints)} timed out — skipping.'
                )
                self._self_canceled = True
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
                self._advance_waypoint()
            return

        if time.monotonic() < self.next_dispatch_wall:
            return

        self._send_current_waypoint()

    def _send_current_waypoint(self):
        """Send ``self.waypoints[self.current_idx]`` to Nav2's ``NavigateToPose`` action."""
        wx, wy, yaw = self.waypoints[self.current_idx]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = wx
        goal.pose.pose.position.y = wy
        # Planar Z-axis quaternion: q = (0, 0, sin(yaw/2), cos(yaw/2)).
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._self_canceled = False
        self.goal_start_wall = time.monotonic()
        self._publish_markers()
        self.get_logger().info(
            f'Traversing to waypoint {self.current_idx + 1}/{len(self.waypoints)}: '
            f'({wx:.2f}, {wy:.2f}, yaw={math.degrees(yaw):.0f} deg)'
        )
        # Nav2 action flow step 1: submit goal and await acceptance in _goal_response_cb.
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        """Handle Nav2 goal acceptance or rejection and attach the result callback."""
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to send waypoint: {exc}')
            self.active_goal_handle = None
            return

        if not handle.accepted:
            self.get_logger().warn('Waypoint rejected by Nav2 — skipping to next.')
            self.active_goal_handle = None
            self._advance_waypoint()
            return

        # Nav2 action flow step 2: goal accepted; await completion in _goal_result_cb.
        self.active_goal_handle = handle
        handle.get_result_async().add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        """Handle terminal Nav2 result status (succeeded, canceled, or aborted)."""
        try:
            status = future.result().status
        except Exception:
            status = -1

        # action_msgs/GoalStatus: 4 == SUCCEEDED, 5 == CANCELED.
        if status == 4:
            self.get_logger().info(
                f'Reached waypoint {self.current_idx + 1}/{len(self.waypoints)}.'
            )
            self.active_goal_handle = None
            self.next_dispatch_wall = max(self.next_dispatch_wall, time.monotonic() + self.pause_sec)
            self._advance_waypoint()
        elif status == 5:
            if self._self_canceled:
                # We initiated the cancel (timeout, pause, or zone switch) — do not stall patrol.
                self._self_canceled = False
                return
            # Do not advance on external cancel: yield 25 s for the operator, then retry this waypoint.
            self.get_logger().info(
                'Waypoint preempted/canceled (manual override) — pausing patrol for 25 seconds.'
            )
            self.active_goal_handle = None
            self.next_dispatch_wall = max(self.next_dispatch_wall, time.monotonic() + 25.0)
        else:
            self.get_logger().warn(
                f'Waypoint {self.current_idx + 1} ended with status {status} — continuing tour.'
            )
            self.active_goal_handle = None
            self.next_dispatch_wall = max(self.next_dispatch_wall, time.monotonic() + self.pause_sec)
            self._advance_waypoint()

    def _advance_waypoint(self):
        """Advance to the next waypoint, wrapping around if ``loop_patrol`` is enabled."""
        self.current_idx += 1
        if self.current_idx >= len(self.waypoints):
            if self.loop_patrol:
                self.current_idx = 0
                self.get_logger().info('Completed full area traversal — restarting patrol loop.')
            else:
                self.finished = True
                self.get_logger().info('Completed full area traversal tour!')


# --- Entry Point ---


def main(args=None):
    """Initialize ROS 2 and spin the AreaTraverser node until interrupted."""
    rclpy.init(args=args)
    node = AreaTraverser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
