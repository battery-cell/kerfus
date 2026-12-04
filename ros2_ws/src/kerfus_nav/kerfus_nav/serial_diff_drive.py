#!/usr/bin/env python3
"""Real-hardware differential-drive bridge for Kerfus (Raspberry Pi 4).

Subscribes to /cmd_vel, sends wheel angular velocity commands over serial to a
motor controller MCU (ESP32/Arduino/Pico), reads wheel encoder angles (or falls
back to open-loop integration if dry_run / no MCU is connected), and publishes
/odom, odom->base_footprint TF, and /joint_states.

Set publish_odom:=false and publish_tf:=false when using an external odometry
source such as rf2o_laser_odometry so only motor commands and /joint_states
are handled by this node.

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


class SerialDiffDrive(Node):
    def __init__(self):
        super().__init__('serial_diff_drive')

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

        self.ser = None
        if not self.dry_run and serial is not None:
            try:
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

        self.odom_pub = self.create_publisher(Odometry, 'odom', 20) if self.publish_odom else None
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 20)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self._cmd_cb, 10)

        self.target_v = 0.0
        self.target_w = 0.0
        self.last_cmd_time = time.monotonic()

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.prev_enc = None
        self.last_step_time = time.monotonic()

        self.timer = self.create_timer(1.0 / self.rate_hz, self._step)

    def _cmd_cb(self, msg: Twist):
        self.target_v = float(msg.linear.x)
        self.target_w = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def _read_encoders(self):
        if self.ser is None:
            return None
        latest = None
        try:
            while self.ser.in_waiting > 0:
                line = self.ser.readline().decode('ascii', errors='ignore').strip()
                if line.startswith('E '):
                    parts = line.split()
                    if len(parts) == 3:
                        latest = (float(parts[1]), float(parts[2]))
        except Exception as exc:
            self.get_logger().warn(f'Serial read error: {exc}', throttle_duration_sec=5.0)
        return latest

    def _step(self):
        now_mono = time.monotonic()
        dt = max(1e-4, now_mono - self.last_step_time)
        self.last_step_time = now_mono

        # Safety watchdog
        if now_mono - self.last_cmd_time > self.cmd_timeout:
            v_cmd, w_cmd = 0.0, 0.0
        else:
            v_cmd, w_cmd = self.target_v, self.target_w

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
                d_left, d_right = 0.0, 0.0
            else:
                d_left = left_rad - self.prev_enc[0]
                d_right = right_rad - self.prev_enc[1]
            self.prev_enc = enc
            self.left_pos = left_rad
            self.right_pos = right_rad
            ds = 0.5 * self.r * (d_left + d_right)
            dtheta = self.r * (d_right - d_left) / self.L
            v_meas = ds / dt
            w_meas = dtheta / dt
        else:
            # Open-loop integration fallback when encoders/MCU are absent
            ds = v_cmd * dt
            dtheta = w_cmd * dt
            self.left_pos += wl_cmd * dt
            self.right_pos += wr_cmd * dt
            v_meas = v_cmd
            w_meas = w_cmd

        mid_yaw = self.yaw + 0.5 * dtheta
        self.x += ds * math.cos(mid_yaw)
        self.y += ds * math.sin(mid_yaw)
        self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # Broadcast odom -> base_footprint TF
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

        # Publish Odometry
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

        # Publish JointStates
        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left_pos, self.right_pos]
        js.velocity = [wl_cmd, wr_cmd]
        self.joint_pub.publish(js)

    def destroy_node(self):
        if self.ser is not None:
            try:
                self.ser.write(b'V 0.000 0.000\n')
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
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
