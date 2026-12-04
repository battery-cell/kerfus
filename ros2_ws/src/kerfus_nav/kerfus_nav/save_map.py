#!/usr/bin/env python3
"""Reliable ROS 2 map saver for Kerfus (works seamlessly in sim and on RPi4).

Subscribes to /map with TRANSIENT_LOCAL QoS and writes a standard Nav2
map_server-compatible .pgm + .yaml pair.

Usage:
  ros2 run kerfus_nav save_map /path/to/map_prefix
"""

import os
import sys

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapSaver(Node):
    def __init__(self, prefix: str):
        super().__init__('kerfus_map_saver')
        self.prefix = os.path.abspath(os.path.expanduser(prefix))
        self.saved = False

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub = self.create_subscription(OccupancyGrid, '/map', self._cb, qos)
        self.get_logger().info(f'Waiting for /map to save to {self.prefix}.yaml ...')

    def _cb(self, msg: OccupancyGrid):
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

        # Convert OccupancyGrid (-1 unknown, 0..100 occupancy) to standard trinary PGM
        # PGM rows are stored top-to-bottom (flipped Y relative to OccupancyGrid)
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


def main(args=None):
    rclpy.init(args=args)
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
