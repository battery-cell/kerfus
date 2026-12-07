#!/usr/bin/env python3
"""Real-hardware differential-drive bridge for Kerfus (Raspberry Pi 4).

Bridges ROS 2 velocity commands and wheel odometry with a microcontroller
(ESP32/Arduino/Pico) over USB serial, with an automatic open-loop fallback when
running in ``dry_run`` mode or when no MCU is connected.

How this script works:
  1. Inputs: subscribes to ``/cmd_vel`` (Twist) for desired linear and angular
     velocities, and optionally reads cumulative wheel encoder angles over
     serial from the motor controller.
  2. Core loop: runs at ``publish_rate_hz`` (default 50 Hz). Applies a safety
     watchdog that stops the robot if ``/cmd_vel`` goes stale, converts body
     velocity ``(v, w)`` into left/right wheel angular speeds via differential-
     drive inverse kinematics, sends them over serial, and updates the 2D pose
     ``(x, y, yaw)`` from encoder deltas (or open-loop commands).
  3. Outputs: always publishes ``/joint_states`` (JointState), and optionally
     publishes ``/odom`` (Odometry) plus the ``odom -> base_footprint`` TF
     transform. Set ``publish_odom:=false`` and ``publish_tf:=false`` when using
     an external odometry source such as ``rf2o_laser_odometry``.

Serial protocol (115200 baud, newline-terminated ASCII):
  TX (Pi -> MCU):  V <left_rad_s> <right_rad_s>\n
  RX (MCU -> Pi):  E <left_rad> <right_rad>\n   (cumulative wheel angles in rad)
"""

import math
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:
    serial = None


# --- ROS 2 Node ---


class SerialDiffDrive(Node):
    """Differential-drive hardware interface and odometry publisher node."""

    def __init__(self):
        """Declare parameters, open the serial port if enabled, and start the loop."""
        super().__init__('serial_diff_drive')

        # --- Parameters ---
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_radius', 0.022)
        self.declare_parameter('wheel_separation', 0.300)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('dry_run', False)
        self.declare_parameter('publish_odom', True)
        self.declare_parameter('publish_tf', True)

        self.port = str(self.get_parameter('serial_port').value)
        self.baud = int(self.get_parameter('baud_rate').value)
        self.r = float(self.get_parameter('wheel_radius').value)
        self.L = float(self.get_parameter('wheel_separation').value)
        self.cmd_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self.rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.publish_odom = bool(self.get_parameter('publish_odom').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        # --- Serial Connection ---
        self.ser = None
        if not self.dry_run and serial is not None:
            try:
                # Short read timeout keeps _read_encoders() non-blocking for the 50 Hz loop.
                self.ser = serial.Serial(self.port, self.baud, timeout=0.01)
                self.get_logger().info(f'Connected to motor controller on {self.port} @ {self.baud}')
            except Exception as exc:
                self.get_logger().warn(
                    f'Could not open {self.port} ({exc}); falling back to open-loop dead reckoning.'
                )
        elif not self.dry_run:
            self.get_logger().warn(
                'pyserial not installed (pip/apt install python3-serial); running open-loop fallback.'
            )

        # --- ROS Publishers, Subscribers & TF ---
        self.odom_pub = self.create_publisher(Odometry, 'odom', 20) if self.publish_odom else None
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 20)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self._cmd_cb, 10)

        # --- Internal Odometry & Watchdog State ---
        self.target_v = 0.0
        self.target_w = 0.0
        # Use monotonic clock for watchdog & dt so system wall-clock jumps never corrupt motion.
        self.last_cmd_time = time.monotonic()

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.prev_enc = None
        self.last_step_time = time.monotonic()

        self.timer = self.create_timer(1.0 / self.rate_hz, self._step)

    # --- Callbacks & Serial I/O ---

    def _cmd_cb(self, msg: Twist):
        """Store the latest commanded linear/angular velocity and reset the watchdog."""
        self.target_v = float(msg.linear.x)
        self.target_w = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def _read_encoders(self):
        """Drain buffered serial lines and return the latest ``(left_rad, right_rad)`` tuple.

        Returns ``None`` if no serial device is open or no valid ``E`` frame arrived.
        """
        if self.ser is None:
            return None
        latest = None
        try:
            # Drain all queued lines so we always use the freshest reading without falling behind.
            while self.ser.in_waiting > 0:
                line = self.ser.readline().decode('ascii', errors='ignore').strip()
                if line.startswith('E '):
                    parts = line.split()
                    if len(parts) == 3:
                        latest = (float(parts[1]), float(parts[2]))
        except Exception as exc:
            self.get_logger().warn(f'Serial read error: {exc}', throttle_duration_sec=5.0)
        return latest

    # --- Main Control & Odometry Loop ---

    def _step(self):
        """Send wheel velocity commands, integrate odometry, and publish ROS state."""
        now_mono = time.monotonic()
        dt = max(1e-4, now_mono - self.last_step_time)
        self.last_step_time = now_mono

        # Safety watchdog: zero wheel targets if no /cmd_vel arrived within cmd_timeout.
        if now_mono - self.last_cmd_time > self.cmd_timeout:
            v_cmd, w_cmd = 0.0, 0.0
        else:
            v_cmd, w_cmd = self.target_v, self.target_w

        # Differential-drive inverse kinematics: convert body (v, w) to wheel angular speeds (rad/s).
        #   v_left  = v - (w * L) / 2,   wl = v_left  / r
        #   v_right = v + (w * L) / 2,   wr = v_right / r
        wl_cmd = (v_cmd - 0.5 * w_cmd * self.L) / self.r
        wr_cmd = (v_cmd + 0.5 * w_cmd * self.L) / self.r

        if self.ser is not None:
            try:
                self.ser.write(f'V {wl_cmd:.3f} {wr_cmd:.3f}\n'.encode('ascii'))
            except Exception as exc:
                self.get_logger().warn(f'Serial write error: {exc}', throttle_duration_sec=5.0)

        enc = self._read_encoders()
        if enc is not None:
            left_rad, right_rad = enc
            if self.prev_enc is None:
                # First encoder reading establishes the baseline without causing a pose jump.
                d_left, d_right = 0.0, 0.0
            else:
                d_left = left_rad - self.prev_enc[0]
                d_right = right_rad - self.prev_enc[1]
            self.prev_enc = enc
            self.left_pos = left_rad
            self.right_pos = right_rad
            # Differential-drive forward kinematics from incremental wheel angles:
            #   ds     = r * (d_left + d_right) / 2  (forward arc length)
            #   dtheta = r * (d_right - d_left) / L  (heading change)
            ds = 0.5 * self.r * (d_left + d_right)
            dtheta = self.r * (d_right - d_left) / self.L
            v_meas = ds / dt
            w_meas = dtheta / dt
        else:
            # Open-loop integration fallback when encoders/MCU are absent.
            ds = v_cmd * dt
            dtheta = w_cmd * dt
            self.left_pos += wl_cmd * dt
            self.right_pos += wr_cmd * dt
            v_meas = v_cmd
            w_meas = w_cmd

        # Midpoint (RK2) pose integration is more accurate along curved arcs than plain Euler.
        mid_yaw = self.yaw + 0.5 * dtheta
        self.x += ds * math.cos(mid_yaw)
        self.y += ds * math.sin(mid_yaw)
        # Wrap yaw cleanly into [-pi, pi] using atan2(sin, cos).
        self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

        stamp = self.get_clock().now().to_msg()
        # Planar rotation about Z as a unit quaternion: q = (0, 0, sin(yaw/2), cos(yaw/2)).
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # Broadcast odom -> base_footprint TF.
        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        # Publish Odometry message.
        if self.odom_pub is not None:
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = v_meas
            odom.twist.twist.angular.z = w_meas
            self.odom_pub.publish(odom)

        # Publish JointStates so robot_state_publisher/RViz animate the wheels.
        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left_pos, self.right_pos]
        js.velocity = [wl_cmd, wr_cmd]
        self.joint_pub.publish(js)

    # --- Lifecycle ---

    def destroy_node(self):
        """Send an emergency zero-velocity stop command and close the serial port."""
        if self.ser is not None:
            try:
                self.ser.write(b'V 0.000 0.000\n')
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


# --- Entry Point ---


def main(args=None):
    """Initialize ROS 2 and spin the SerialDiffDrive node until interrupted."""
    rclpy.init(args=args)
    node = SerialDiffDrive()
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
