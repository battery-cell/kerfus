#!/usr/bin/env python3
"""Autonomous frontier exploration node for Kerfus mapping mode.

Finds boundaries between explored free space and unexplored unknown space
("frontiers") on ``/map``, scores candidate clusters by size and distance, and
drives Kerfus to each one via Nav2 until all reachable areas are mapped.

How this script works:
  1. Inputs: subscribes to ``/map`` (OccupancyGrid, ``TRANSIENT_LOCAL`` QoS)
     and looks up the robot's current pose in ``map`` frame via TF2.
  2. Core loop: runs every 1.5 s (``_tick``). While idle, detects frontier
     cells, groups them into 8-connected clusters via BFS, selects an
     obstacle-cleared point near each cluster's centroid, ranks reachable
     clusters, and sends the best goal to Nav2's ``navigate_to_pose`` action.
     Timed-out, rejected, or failed goals are blacklisted. Once 3 consecutive
     ticks find no remaining frontiers, exploration ends and optionally saves
     the map via ``save_map``.
  3. Outputs: dispatches ``NavigateToPose`` goals to Nav2 and publishes RViz
     frontier markers on ``/kerfus/frontiers`` (MarkerArray).
"""

from collections import deque
import math
import subprocess
import time

from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


# --- ROS 2 Node ---


class FrontierExplorer(Node):
    """Autonomous SLAM exploration node driven by free-to-unknown frontiers."""

    def __init__(self):
        """Declare exploration parameters, wire ROS interfaces, and start the timer."""
        super().__init__('frontier_explorer')

        # --- Parameters ---
        self.declare_parameter('min_frontier_size', 6)
        self.declare_parameter('clearance_m', 0.30)
        self.declare_parameter('min_goal_distance_m', 0.40)
        self.declare_parameter('blacklist_radius_m', 0.55)
        self.declare_parameter('goal_timeout_sec', 45.0)
        self.declare_parameter('gain_weight', 0.15)
        self.declare_parameter('distance_weight', 1.0)
        self.declare_parameter('auto_save_map_path', '')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('initial_spin_speed', 0.0)
        self.declare_parameter('initial_spin_duration_sec', 21.0)

        self.min_frontier_size = int(self.get_parameter('min_frontier_size').value)
        self.clearance_m = float(self.get_parameter('clearance_m').value)
        self.min_goal_dist = float(self.get_parameter('min_goal_distance_m').value)
        self.blacklist_radius = float(self.get_parameter('blacklist_radius_m').value)
        self.goal_timeout = float(self.get_parameter('goal_timeout_sec').value)
        self.gain_weight = float(self.get_parameter('gain_weight').value)
        self.distance_weight = float(self.get_parameter('distance_weight').value)
        self.auto_save_map_path = str(self.get_parameter('auto_save_map_path').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.initial_spin_speed = float(self.get_parameter('initial_spin_speed').value)
        self.initial_spin_duration = float(self.get_parameter('initial_spin_duration_sec').value)

        # --- ROS Subscriptions, Publishers, TF & Nav2 Action Client ---
        # TRANSIENT_LOCAL ensures we immediately receive the latest latched SLAM map.
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        scan_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)
        self.marker_pub = self.create_publisher(MarkerArray, '/kerfus/frontiers', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # --- Exploration State ---
        self.latest_map = None
        self.front_clearance_m = 0.0
        self.active_goal_handle = None
        self.active_target = None
        self.goal_start_wall = 0.0
        self.blacklist = []
        self.done = False
        self.no_frontier_streak = 0
        self.initial_spin_done = abs(self.initial_spin_speed) < 1e-3 or self.initial_spin_duration <= 0.0
        self.initial_spin_start_sec = None

        self.spin_timer = (
            self.create_timer(0.1, self._initial_spin_tick)
            if not self.initial_spin_done
            else None
        )
        self.timer = self.create_timer(1.5, self._tick)
        self.get_logger().info('FrontierExplorer initialized — waiting for /map and Nav2...')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _scan_cb(self, msg: LaserScan):
        """Track minimum valid front obstacle distance for safe startup nudging."""
        valid = [
            r for r in msg.ranges
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max
        ]
        self.front_clearance_m = min(valid) if valid else msg.range_max

    def _initial_spin_tick(self):
        """Perform a gentle safety-checked startup nudge + 360° scan for narrow-FOV sensors.

        With a forward-only 58° Kinect, the robot spawns just behind the left edge of the
        initial /map wedge. Creeping 25 cm forward into confirmed-free space (if clear)
        and completing a gentle 360° scan puts the robot cleanly inside global_costmap
        before Nav2 begins planning frontier goals.
        """
        if self.initial_spin_done:
            return
        if self.latest_map is None:
            return

        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return

        if self.initial_spin_start_sec is None:
            self.initial_spin_start_sec = now_sec
            self.get_logger().info(
                f'Performing initial narrow-FOV startup scan ({self.initial_spin_duration:.1f} s '
                f'@ {self.initial_spin_speed:.2f} rad/s)...'
            )

        elapsed = now_sec - self.initial_spin_start_sec
        cmd = Twist()
        if elapsed < 2.2:
            # Phase 1: move ~0.25 m forward into confirmed-free space so robot enters /map bounds
            if self.front_clearance_m >= 0.80:
                cmd.linear.x = 0.12
            else:
                cmd.angular.z = self.initial_spin_speed
            self.cmd_vel_pub.publish(cmd)
        elif elapsed < self.initial_spin_duration:
            # Phase 2: gentle 360° scan with slight arc when clear so slam_toolbox updates smoothly
            cmd.angular.z = self.initial_spin_speed
            if self.front_clearance_m >= 0.90:
                cmd.linear.x = 0.03
            self.cmd_vel_pub.publish(cmd)
        else:
            self.cmd_vel_pub.publish(cmd)  # Stop cleanly
            self.initial_spin_done = True
            if self.spin_timer is not None:
                self.spin_timer.cancel()
            self.get_logger().info('Initial 360° scan complete — starting autonomous frontier exploration.')

    # --- Map & TF Helpers ---

    def _map_cb(self, msg: OccupancyGrid):
        """Cache the newest OccupancyGrid received from SLAM."""
        self.latest_map = msg

    def _get_robot_pose(self):
        """Look up the robot's current ``(x, y)`` position in ``map_frame`` via TF2.

        Returns ``None`` if the transform is not yet available.
        """
        try:
            # Time() (zero timestamp) requests the latest available transform in the TF buffer.
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, rclpy.time.Time()
            )
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    def _is_blacklisted(self, x: float, y: float) -> bool:
        """Return True if ``(x, y)`` falls within ``blacklist_radius`` of a failed target."""
        for bx, by in self.blacklist:
            if math.hypot(x - bx, y - by) < self.blacklist_radius:
                return True
        return False

    # --- Frontier Detection & Clustering ---

    def _find_frontiers(self, grid: OccupancyGrid):
        """Detect, cluster, and obstacle-filter frontiers in an OccupancyGrid.

        Returns a list of ``(world_x, world_y, cluster_size)`` tuples for every
        cluster that meets ``min_frontier_size`` and contains at least one cell
        clear of obstacles.
        """
        width = grid.info.width
        height = grid.info.height
        res = grid.info.resolution
        ox = grid.info.origin.position.x
        oy = grid.info.origin.position.y
        data = grid.data

        if width == 0 or height == 0 or len(data) != width * height:
            return []

        clearance_cells = max(1, int(math.ceil(self.clearance_m / res)))

        def is_clear_of_obstacles(cx: int, cy: int) -> bool:
            """Return True if no occupied cell (>= 50) lies within ``clearance_cells``."""
            x0 = max(0, cx - clearance_cells)
            x1 = min(width - 1, cx + clearance_cells)
            y0 = max(0, cy - clearance_cells)
            y1 = min(height - 1, cy + clearance_cells)
            for yy in range(y0, y1 + 1):
                row = yy * width
                for xx in range(x0, x1 + 1):
                    if data[row + xx] >= 50:
                        return False
            return True

        # Step 1: Collect frontier cells — known free (0) cells with at least one
        # 4-connected unknown (-1) neighbor. Skip the 1-cell border to avoid bounds checks.
        frontier_cells = set()
        for y in range(1, height - 1):
            row = y * width
            for x in range(1, width - 1):
                if data[row + x] != 0:
                    continue
                if (
                    data[row + x - 1] == -1
                    or data[row + x + 1] == -1
                    or data[(y - 1) * width + x] == -1
                    or data[(y + 1) * width + x] == -1
                ):
                    frontier_cells.add((x, y))

        # Step 2: Group adjacent frontier cells into 8-connected clusters using BFS
        # so diagonal segments along an angled scan edge stay merged into one frontier.
        visited = set()
        clusters = []
        for cell in frontier_cells:
            if cell in visited:
                continue
            cluster = []
            q = deque([cell])
            visited.add(cell)
            while q:
                cx, cy = q.popleft()
                cluster.append((cx, cy))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue
                        nb = (cx + dx, cy + dy)
                        if nb in frontier_cells and nb not in visited:
                            visited.add(nb)
                            q.append(nb)

            if len(cluster) < self.min_frontier_size:
                continue

            # Step 3: Pick a representative target cell inside the cluster that is
            # closest to the cluster centroid while still meeting obstacle clearance.
            mx = sum(c[0] for c in cluster) / len(cluster)
            my = sum(c[1] for c in cluster) / len(cluster)
            cluster.sort(key=lambda c: (c[0] - mx) ** 2 + (c[1] - my) ** 2)

            chosen = None
            for cx, cy in cluster:
                if is_clear_of_obstacles(cx, cy):
                    chosen = (cx, cy)
                    break

            if chosen is None:
                continue

            # Convert grid indices to world meters (+0.5 aims at the center of the cell).
            wx = ox + (chosen[0] + 0.5) * res
            wy = oy + (chosen[1] + 0.5) * res
            clusters.append((wx, wy, len(cluster)))

        return clusters

    # --- RViz Visualization ---

    def _publish_markers(self, clusters, chosen=None):
        """Publish RViz spheres for all frontier clusters, highlighting the active target."""
        ma = MarkerArray()
        # Prepend DELETEALL so stale markers from previous ticks disappear cleanly.
        clear_marker = Marker()
        clear_marker.action = Marker.DELETEALL
        ma.markers.append(clear_marker)

        now = self.get_clock().now().to_msg()
        for idx, (wx, wy, size) in enumerate(clusters):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now
            m.ns = 'frontiers'
            m.id = idx + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = wx
            m.pose.position.y = wy
            m.pose.position.z = 0.12
            is_chosen = chosen is not None and math.hypot(wx - chosen[0], wy - chosen[1]) < 1e-3
            scale = 0.24 if is_chosen else 0.14
            m.scale.x = scale
            m.scale.y = scale
            m.scale.z = scale
            if is_chosen:
                # Bright green for the chosen goal; orange for remaining candidates.
                m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.2, 0.95
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.65, 0.0, 0.8
            ma.markers.append(m)

        self.marker_pub.publish(ma)

    # --- Map Saving ---

    def _save_map(self):
        """Invoke ``save_map`` automatically on completion if ``auto_save_map_path`` is set."""
        if not self.auto_save_map_path:
            return
        self.get_logger().info(f'Auto-saving explored map to {self.auto_save_map_path} ...')
        try:
            res = subprocess.run(
                ['ros2', 'run', 'kerfus_nav', 'save_map', self.auto_save_map_path],
                capture_output=True,
                text=True,
                timeout=20,
            )
            if res.returncode == 0:
                self.get_logger().info(f'Map saved successfully to {self.auto_save_map_path}.yaml')
            else:
                self.get_logger().error(f'Map save failed: {res.stderr.strip()}')
        except Exception as exc:
            self.get_logger().error(f'Error saving map: {exc}')

    # --- Exploration Loop & Nav2 Action Flow ---

    def _tick(self):
        """Monitor active goal timeouts or select and dispatch the next best frontier."""
        if self.done or not self.initial_spin_done:
            return

        if self.latest_map is None:
            return

        if not self.nav_client.server_is_ready():
            return

        # Monitor active goal timeout; cancel and blacklist stalled goals so exploration continues.
        if self.active_goal_handle is not None:
            if time.monotonic() - self.goal_start_wall > self.goal_timeout:
                self.get_logger().warn('Frontier goal timed out — blacklisting and picking next.')
                if self.active_target is not None:
                    self.blacklist.append(self.active_target)
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
                self.active_target = None
            return

        pose = self._get_robot_pose()
        if pose is None:
            return
        rx, ry = pose

        clusters = self._find_frontiers(self.latest_map)
        candidates = []
        for wx, wy, size in clusters:
            dist = math.hypot(wx - rx, wy - ry)
            if dist < self.min_goal_dist or self._is_blacklisted(wx, wy):
                continue
            # Utility score favors larger unexplored frontiers while penalizing travel distance.
            score = self.gain_weight * size - self.distance_weight * dist
            candidates.append((score, wx, wy, size, dist))

        if not candidates:
            # Require 3 consecutive empty ticks before declaring done to ride out brief SLAM updates.
            self.no_frontier_streak += 1
            self._publish_markers(clusters, None)
            if self.no_frontier_streak >= 3:
                self.done = True
                self.get_logger().info(
                    'Mapping complete! No reachable frontiers remain. '
                    'Save your map with: ros2 run kerfus_nav save_map ~/freecadprojects/kerfus/maps/my_area'
                )
                self._save_map()
            return

        self.no_frontier_streak = 0
        candidates.sort(key=lambda item: item[0], reverse=True)
        _, gx, gy, gsize, gdist = candidates[0]
        self._publish_markers(clusters, (gx, gy))
        self._send_goal(rx, ry, gx, gy, gsize, gdist)

    def _send_goal(self, rx: float, ry: float, gx: float, gy: float, size: int, dist: float):
        """Send an asynchronous Nav2 ``NavigateToPose`` goal facing toward the frontier."""
        # Orient the robot along the vector from its current pose to the frontier target.
        yaw = math.atan2(gy - ry, gx - rx)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        # Planar Z-axis quaternion: q = (0, 0, sin(yaw/2), cos(yaw/2)).
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.active_target = (gx, gy)
        self.goal_start_wall = time.monotonic()
        self.get_logger().info(
            f'Exploring frontier ({gx:.2f}, {gy:.2f}) | size={size} cells | dist={dist:.2f} m'
        )
        # Nav2 action flow step 1: submit goal and await acceptance in _goal_response_cb.
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        """Handle Nav2 goal acceptance or rejection, then subscribe to the final result."""
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to send goal: {exc}')
            self.active_goal_handle = None
            return

        if not goal_handle.accepted:
            self.get_logger().warn('Frontier goal rejected by Nav2 — blacklisting.')
            if self.active_target is not None:
                self.blacklist.append(self.active_target)
            self.active_goal_handle = None
            self.active_target = None
            return

        # Nav2 action flow step 2: goal accepted; wait asynchronously for navigation result.
        self.active_goal_handle = goal_handle
        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        """Process the terminal Nav2 result, blacklisting targets that did not succeed."""
        try:
            status = future.result().status
        except Exception:
            status = -1

        # action_msgs/GoalStatus: SUCCEEDED == 4
        if status == 4:
            self.get_logger().info('Reached frontier — searching for next area...')
        else:
            self.get_logger().warn(f'Frontier goal ended with status {status} — blacklisting.')
            if self.active_target is not None:
                self.blacklist.append(self.active_target)

        self.active_goal_handle = None
        self.active_target = None


# --- Entry Point ---


def main(args=None):
    """Initialize ROS 2 and spin the FrontierExplorer node until interrupted."""
    rclpy.init(args=args)
    node = FrontierExplorer()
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
