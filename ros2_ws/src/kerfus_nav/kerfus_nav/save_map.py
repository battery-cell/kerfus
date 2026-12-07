#!/usr/bin/env python3
"""Reliable ROS 2 map saver for Kerfus (works seamlessly in sim and on RPi4).

Captures a single occupancy grid from ``/map`` and writes a standard Nav2
``map_server``-compatible ``.pgm`` image and ``.yaml`` metadata pair.

How this script works:
  1. Inputs: reads an output path prefix from the command line and subscribes
     to ``/map`` (OccupancyGrid) with ``RELIABLE`` + ``TRANSIENT_LOCAL`` QoS so
     it receives the latest latched map immediately.
  2. Core loop: polls ``rclpy.spin_once`` in short 0.2 s steps until the first
     map message arrives and is saved, exiting with an error after 10 seconds
     if no map is published.
  3. Outputs: writes ``<prefix>.pgm`` (binary P5 grayscale image) and
     ``<prefix>.yaml`` (resolution, world origin, and trinary thresholds).

Usage:
  ros2 run kerfus_nav save_map /path/to/map_prefix
"""

import os
import sys

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


# --- ROS 2 Node ---


class MapSaver(Node):
    """One-shot subscriber node that exports ``/map`` to PGM + YAML files."""

    def __init__(self, prefix: str):
        """Subscribe to ``/map`` and configure the target output file prefix."""
        super().__init__('kerfus_map_saver')
        self.prefix = os.path.abspath(os.path.expanduser(prefix))
        self.saved = False

        # TRANSIENT_LOCAL durability matches latched map publishers (e.g. slam_toolbox,
        # map_server) so a late-joining subscriber immediately receives the current map.
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub = self.create_subscription(OccupancyGrid, '/map', self._cb, qos)
        self.get_logger().info(f'Waiting for /map to save to {self.prefix}.yaml ...')

    # --- Map Callback & File Export ---

    def _cb(self, msg: OccupancyGrid):
        """Convert the incoming OccupancyGrid to a trinary PGM image and YAML metadata."""
        if self.saved:
            return
        self.saved = True

        w = msg.info.width
        h = msg.info.height
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)

        os.makedirs(os.path.dirname(self.prefix) or '.', exist_ok=True)
        pgm_path = f'{self.prefix}.pgm'
        yaml_path = f'{self.prefix}.yaml'

        # Convert OccupancyGrid (-1 unknown, 0..100 occupancy probability) to Nav2's
        # standard trinary grayscale encoding matching the YAML thresholds below:
        #   -1 (unknown)  -> 205 (mid-gray)
        #   >= 65         ->   0 (black, occupied_thresh = 0.65)
        #   <= 25         -> 254 (white, free_thresh = 0.25)
        #   26..64        -> linear grayscale gradient
        #
        # PGM images store rows top-to-bottom (Y down), whereas ROS OccupancyGrid stores
        # rows bottom-to-top (Y up), so each output row flips the Y index.
        pixels = bytearray(w * h)
        data = msg.data
        for row in range(h):
            src_row = (h - 1 - row) * w
            dst_row = row * w
            for col in range(w):
                val = data[src_row + col]
                if val < 0:
                    pixels[dst_row + col] = 205
                elif val >= 65:
                    pixels[dst_row + col] = 0
                elif val <= 25:
                    pixels[dst_row + col] = 254
                else:
                    pixels[dst_row + col] = int(round((100 - val) * 254 / 100))

        # Write binary Portable GrayMap (magic "P5", dimensions, max pixel value 255).
        with open(pgm_path, 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode('ascii'))
            f.write(pixels)

        yaml_text = (
            f'image: {os.path.basename(pgm_path)}\n'
            f'mode: trinary\n'
            f'resolution: {res:.6f}\n'
            f'origin: [{ox:.6f}, {oy:.6f}, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n'
        )
        with open(yaml_path, 'w', encoding='utf-8') as f:
            f.write(yaml_text)

        self.get_logger().info(f'Saved map ({w}x{h} @ {res:.3f} m/px) to {yaml_path}')


# --- Entry Point ---


def main(args=None):
    """Parse the output path prefix, wait up to 10 seconds for ``/map``, and save it."""
    rclpy.init(args=args)
    # Strip ROS-specific CLI flags (e.g. --ros-args) before reading the positional prefix.
    non_ros_args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if not non_ros_args:
        print('Usage: ros2 run kerfus_nav save_map <output_path_prefix>', file=sys.stderr)
        rclpy.shutdown()
        sys.exit(2)

    node = MapSaver(non_ros_args[0])
    start = node.get_clock().now()
    while rclpy.ok() and not node.saved:
        rclpy.spin_once(node, timeout_sec=0.2)
        elapsed = (node.get_clock().now() - start).nanoseconds / 1e9
        if elapsed > 10.0:
            node.get_logger().error('Timed out waiting for /map message.')
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
