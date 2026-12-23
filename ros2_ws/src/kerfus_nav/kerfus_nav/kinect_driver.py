#!/usr/bin/env python3
"""ROS 2 Humble driver for the Microsoft Xbox 360 Kinect v1 (Model 1414 / 1473).

Provides a lightweight, pure-Python interface to ``libfreenect_sync`` (or the
``freenect`` Python module) so Kerfus runs on Raspberry Pi 4 without needing to
compile legacy C++ ROS 1/2 OpenNI or freenect wrappers.

Published topics (matching Gazebo's simulated Kinect plugin):
  - ``/camera/depth/image_raw``    (``sensor_msgs/Image``, ``16UC1`` depth in mm)
  - ``/camera/depth/camera_info``  (``sensor_msgs/CameraInfo``)
  - ``/camera/image_raw``          (``sensor_msgs/Image``, ``rgb8``, optional)
  - ``/camera/camera_info``        (``sensor_msgs/CameraInfo``, optional)
  - ``/scan``                      (``sensor_msgs/LaserScan``, optional built-in
    fallback when ``publish_scan:=true``; normally ``depthimage_to_laserscan``
    subscribes to ``/camera/depth/image_raw`` and publishes ``/scan``).

System prerequisite on Raspberry Pi 4 (Ubuntu 22.04):
  sudo apt install libfreenect0.5 libfreenect-dev ros-humble-depthimage-to-laserscan
  sudo cp firmware/kerfus_motor_esp32/99-kerfus-usb.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
"""

import ctypes
from ctypes import POINTER, c_int, c_uint16, c_uint32, c_uint8, c_void_p
import ctypes.util
import math
import time
from typing import Optional, Tuple

import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
except ImportError:  # Allows offline unit tests of pure-NumPy helpers without ROS sourced
    rclpy = None
    Node = object
    CameraInfo = None
    Image = None
    LaserScan = None


# --- libfreenect Format Constants (freenect_depth_format / freenect_video_format) ---

FREENECT_DEPTH_11BIT = 0
FREENECT_DEPTH_10BIT = 1
FREENECT_DEPTH_11BIT_PACKED = 2
FREENECT_DEPTH_10BIT_PACKED = 3
FREENECT_DEPTH_REGISTERED = 4  # 640x480 uint16 depth in mm, aligned to RGB frame
FREENECT_DEPTH_MM = 5          # 640x480 uint16 depth in mm, native IR depth frame

FREENECT_VIDEO_RGB = 0         # 640x480x3 uint8 RGB

KINECT_WIDTH = 640
KINECT_HEIGHT = 480

# Standard Xbox 360 Kinect v1 (PrimeSense) 640x480 calibration defaults
DEFAULT_DEPTH_FX = 585.0
DEFAULT_DEPTH_FY = 585.0
DEFAULT_DEPTH_CX = 319.5
DEFAULT_DEPTH_CY = 239.5

DEFAULT_RGB_FX = 525.0
DEFAULT_RGB_FY = 525.0
DEFAULT_RGB_CX = 319.5
DEFAULT_RGB_CY = 239.5


# --- Pure-NumPy Geometry & CameraInfo Helpers ---


def flip_image_180(image: np.ndarray) -> np.ndarray:
    """Rotate a 2D (depth) or 3D (RGB) image 180 degrees for upside-down Kinect mounting."""
    if image.ndim not in (2, 3):
        raise ValueError(f'Expected 2D or 3D image array, got shape {image.shape}')
    return np.ascontiguousarray(image[::-1, ::-1])


def make_pinhole_camera_info_dict(
    width: int,
    height: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> dict:
    """Return standard pinhole intrinsic matrices (D, K, R, P) for CameraInfo."""
    return {
        'width': int(width),
        'height': int(height),
        'distortion_model': 'plumb_bob',
        'd': [0.0, 0.0, 0.0, 0.0, 0.0],
        'k': [
            float(fx), 0.0, float(cx),
            0.0, float(fy), float(cy),
            0.0, 0.0, 1.0,
        ],
        'r': [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ],
        'p': [
            float(fx), 0.0, float(cx), 0.0,
            0.0, float(fy), float(cy), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ],
    }


def depth_mm_to_laserscan_arrays(
    depth_mm: np.ndarray,
    fx: float = DEFAULT_DEPTH_FX,
    cx: float = DEFAULT_DEPTH_CX,
    scan_height: int = 20,
    range_min: float = 0.45,
    range_max: float = 4.5,
) -> Tuple[float, float, float, np.ndarray]:
    """Project the horizontal center band of a ``16UC1`` depth image (mm) to 2D LaserScan.

    Follows the exact pinhole projection convention of ROS ``depthimage_to_laserscan``:
    columns are mapped from right-to-left so angles increase counter-clockwise
    from ``angle_min`` (right, negative) to ``angle_max`` (left, positive) in the
    sensor's REP-103 frame (+X forward, +Y left, +Z up).

    Returns ``(angle_min, angle_max, angle_increment, ranges_float32)``.
    """
    if depth_mm.ndim != 2:
        raise ValueError(f'Expected 2D depth image, got shape {depth_mm.shape}')

    h, w = depth_mm.shape
    band_h = max(1, min(int(scan_height), h))
    r0 = (h - band_h) // 2
    r1 = r0 + band_h
    band = depth_mm[r0:r1, :].astype(np.float32) * 0.001  # mm -> meters

    # Pixel column u -> horizontal optical coordinate x = (u - cx) / fx.
    # In REP-103 (+X forward, +Y left), left pixel (u=0) has positive yaw (+angle_max)
    # and right pixel (u=w-1) has negative yaw (angle_min).
    u = np.arange(w, dtype=np.float32)
    thetas_col = -np.arctan2(u - float(cx), float(fx))
    angle_min = float(thetas_col[-1])
    angle_max = float(thetas_col[0])
    angle_increment = (angle_max - angle_min) / max(1, w - 1)

    # Convert planar Z-depth to radial Euclidean range in the horizontal scan plane:
    # r = z / cos(theta) = z * sqrt(1 + ((u - cx)/fx)^2).
    sec_theta = np.sqrt(1.0 + ((u - float(cx)) / float(fx)) ** 2).astype(np.float32)
    radial = band * sec_theta[np.newaxis, :]

    valid = (band > 0.0) & np.isfinite(radial) & (radial >= range_min) & (radial <= range_max)
    masked = np.where(valid, radial, np.inf)
    col_min = np.min(masked, axis=0)

    # Reverse column order so index 0 corresponds to angle_min (rightmost beam)
    # and index w-1 corresponds to angle_max (leftmost beam), matching LaserScan.
    ranges_ordered = col_min[::-1].astype(np.float32)
    return angle_min, angle_max, angle_increment, ranges_ordered


# --- Hardware Capture Backends ---


def _load_freenect_sync_library():
    """Locate and load ``libfreenect_sync`` shared library across Ubuntu/Debian versions."""
    candidates = []
    found = ctypes.util.find_library('freenect_sync')
    if found:
        candidates.append(found)
    candidates.extend([
        'libfreenect_sync.so',
        'libfreenect_sync.so.0.5',
        'libfreenect_sync.so.0.6',
        'libfreenect_sync.so.0.7',
        'libfreenect_sync.so.0',
        '/usr/lib/x86_64-linux-gnu/libfreenect_sync.so.0.5',
        '/usr/lib/aarch64-linux-gnu/libfreenect_sync.so.0.5',
        '/usr/lib/x86_64-linux-gnu/libfreenect_sync.so',
        '/usr/lib/aarch64-linux-gnu/libfreenect_sync.so',
    ])
    for name in candidates:
        try:
            return ctypes.CDLL(name)
        except OSError:
            continue
    return None


class FreenectSyncBackend:
    """Zero-build-dependency ctypes wrapper around ``libfreenect_sync.so``."""

    def __init__(self, device_index: int = 0, registered: bool = False):
        lib = _load_freenect_sync_library()
        if lib is None:
            raise RuntimeError(
                'libfreenect_sync shared library not found. Install it with: '
                'sudo apt install libfreenect0.5 libfreenect-dev'
            )
        self._lib = lib
        self.device_index = int(device_index)
        self.depth_fmt = FREENECT_DEPTH_REGISTERED if registered else FREENECT_DEPTH_MM

        self._get_depth = lib.freenect_sync_get_depth
        self._get_depth.argtypes = [POINTER(c_void_p), POINTER(c_uint32), c_int, c_int]
        self._get_depth.restype = c_int

        self._get_video = lib.freenect_sync_get_video
        self._get_video.argtypes = [POINTER(c_void_p), POINTER(c_uint32), c_int, c_int]
        self._get_video.restype = c_int

        self._stop = lib.freenect_sync_stop
        self._stop.argtypes = []
        self._stop.restype = None

    def get_depth_mm(self) -> Optional[np.ndarray]:
        ptr = c_void_p()
        ts = c_uint32()
        rc = self._get_depth(ctypes.byref(ptr), ctypes.byref(ts), self.device_index, self.depth_fmt)
        if rc != 0 or not ptr.value:
            return None
        buf = (c_uint16 * (KINECT_WIDTH * KINECT_HEIGHT)).from_address(ptr.value)
        return np.ctypeslib.as_array(buf).reshape((KINECT_HEIGHT, KINECT_WIDTH)).copy()

    def get_rgb(self) -> Optional[np.ndarray]:
        ptr = c_void_p()
        ts = c_uint32()
        rc = self._get_video(ctypes.byref(ptr), ctypes.byref(ts), self.device_index, FREENECT_VIDEO_RGB)
        if rc != 0 or not ptr.value:
            return None
        buf = (c_uint8 * (KINECT_WIDTH * KINECT_HEIGHT * 3)).from_address(ptr.value)
        return np.ctypeslib.as_array(buf).reshape((KINECT_HEIGHT, KINECT_WIDTH, 3)).copy()

    def close(self):
        try:
            self._stop()
        except Exception:
            pass


class PythonFreenectBackend:
    """Fallback wrapper using the ``python3-freenect`` package if installed."""

    def __init__(self, device_index: int = 0, registered: bool = False):
        import freenect  # type: ignore

        self._freenect = freenect
        self.device_index = int(device_index)
        self.depth_fmt = (
            getattr(freenect, 'DEPTH_REGISTERED', FREENECT_DEPTH_REGISTERED)
            if registered
            else getattr(freenect, 'DEPTH_MM', FREENECT_DEPTH_MM)
        )
        self.video_fmt = getattr(freenect, 'VIDEO_RGB', FREENECT_VIDEO_RGB)

    def get_depth_mm(self) -> Optional[np.ndarray]:
        res = self._freenect.sync_get_depth(index=self.device_index, format=self.depth_fmt)
        if res is None:
            return None
        return np.asarray(res[0], dtype=np.uint16).copy()

    def get_rgb(self) -> Optional[np.ndarray]:
        res = self._freenect.sync_get_video(index=self.device_index, format=self.video_fmt)
        if res is None:
            return None
        return np.asarray(res[0], dtype=np.uint8).copy()

    def close(self):
        try:
            self._freenect.sync_stop()
        except Exception:
            pass


def create_kinect_backend(
    backend: str = 'auto',
    device_index: int = 0,
    registered: bool = False,
):
    """Instantiate the requested Xbox 360 Kinect capture backend."""
    choice = (backend or 'auto').strip().lower()
    errors = []

    if choice in ('auto', 'freenect_sync', 'libfreenect'):
        try:
            return FreenectSyncBackend(device_index=device_index, registered=registered)
        except Exception as exc:
            errors.append(f'libfreenect_sync: {exc}')
            if choice != 'auto':
                raise

    if choice in ('auto', 'python_freenect', 'freenect'):
        try:
            return PythonFreenectBackend(device_index=device_index, registered=registered)
        except Exception as exc:
            errors.append(f'python-freenect: {exc}')
            if choice != 'auto':
                raise

    raise RuntimeError(
        'No working Xbox 360 Kinect backend available ('
        + '; '.join(errors)
        + '). On Raspberry Pi 4 / Ubuntu 22.04, run: '
        'sudo apt install libfreenect0.5 libfreenect-dev'
    )


# --- ROS 2 Node ---


class Kinect360Driver(Node):
    """ROS 2 Humble driver publishing RGB, depth, CameraInfo, and optional LaserScan."""

    def __init__(self):
        super().__init__('kinect_driver')

        # --- Parameters ---
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('device_index', 0)
        self.declare_parameter('frame_rate_hz', 15.0)
        self.declare_parameter('depth_registered', False)
        self.declare_parameter('flip_180', True)
        self.declare_parameter('publish_rgb', True)
        self.declare_parameter('publish_scan', False)
        self.declare_parameter('depth_frame_id', 'camera_depth_optical_frame')
        self.declare_parameter('rgb_frame_id', 'camera_rgb_optical_frame')
        self.declare_parameter('scan_frame_id', 'camera_depth_frame')
        self.declare_parameter('depth_fx', DEFAULT_DEPTH_FX)
        self.declare_parameter('depth_fy', DEFAULT_DEPTH_FY)
        self.declare_parameter('depth_cx', DEFAULT_DEPTH_CX)
        self.declare_parameter('depth_cy', DEFAULT_DEPTH_CY)
        self.declare_parameter('rgb_fx', DEFAULT_RGB_FX)
        self.declare_parameter('rgb_fy', DEFAULT_RGB_FY)
        self.declare_parameter('rgb_cx', DEFAULT_RGB_CX)
        self.declare_parameter('rgb_cy', DEFAULT_RGB_CY)
        self.declare_parameter('scan_height', 20)
        self.declare_parameter('range_min', 0.45)
        self.declare_parameter('range_max', 4.5)

        backend_name = str(self.get_parameter('backend').value)
        device_index = int(self.get_parameter('device_index').value)
        self.frame_rate_hz = max(1.0, float(self.get_parameter('frame_rate_hz').value))
        registered = bool(self.get_parameter('depth_registered').value)
        self.flip_180 = bool(self.get_parameter('flip_180').value)
        self.publish_rgb = bool(self.get_parameter('publish_rgb').value)
        self.publish_scan = bool(self.get_parameter('publish_scan').value)

        self.depth_frame_id = str(self.get_parameter('depth_frame_id').value)
        self.rgb_frame_id = str(self.get_parameter('rgb_frame_id').value)
        self.scan_frame_id = str(self.get_parameter('scan_frame_id').value)

        self.depth_fx = float(self.get_parameter('depth_fx').value)
        self.depth_fy = float(self.get_parameter('depth_fy').value)
        raw_depth_cx = float(self.get_parameter('depth_cx').value)
        raw_depth_cy = float(self.get_parameter('depth_cy').value)
        self.rgb_fx = float(self.get_parameter('rgb_fx').value)
        self.rgb_fy = float(self.get_parameter('rgb_fy').value)
        raw_rgb_cx = float(self.get_parameter('rgb_cx').value)
        raw_rgb_cy = float(self.get_parameter('rgb_cy').value)

        # Mirror principal point across image center when rotating frames 180 degrees
        self.depth_cx = (KINECT_WIDTH - 1) - raw_depth_cx if self.flip_180 else raw_depth_cx
        self.depth_cy = (KINECT_HEIGHT - 1) - raw_depth_cy if self.flip_180 else raw_depth_cy
        self.rgb_cx = (KINECT_WIDTH - 1) - raw_rgb_cx if self.flip_180 else raw_rgb_cx
        self.rgb_cy = (KINECT_HEIGHT - 1) - raw_rgb_cy if self.flip_180 else raw_rgb_cy

        self.scan_height = int(self.get_parameter('scan_height').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)

        # --- Publishers ---
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_raw', 10)
        self.depth_info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info', 10)
        self.rgb_pub = (
            self.create_publisher(Image, '/camera/image_raw', 10) if self.publish_rgb else None
        )
        self.rgb_info_pub = (
            self.create_publisher(CameraInfo, '/camera/camera_info', 10) if self.publish_rgb else None
        )
        self.scan_pub = (
            self.create_publisher(LaserScan, '/scan', 10) if self.publish_scan else None
        )

        # --- Pre-built CameraInfo Templates ---
        self._depth_info_dict = make_pinhole_camera_info_dict(
            KINECT_WIDTH, KINECT_HEIGHT, self.depth_fx, self.depth_fy, self.depth_cx, self.depth_cy
        )
        self._rgb_info_dict = make_pinhole_camera_info_dict(
            KINECT_WIDTH, KINECT_HEIGHT, self.rgb_fx, self.rgb_fy, self.rgb_cx, self.rgb_cy
        )

        # --- Hardware Backend ---
        self.backend = None
        try:
            self.backend = create_kinect_backend(
                backend=backend_name,
                device_index=device_index,
                registered=registered,
            )
            self.get_logger().info(
                f'Xbox 360 Kinect driver initialized ({type(self.backend).__name__}, '
                f'{self.frame_rate_hz:.1f} Hz, flip_180={self.flip_180}, '
                f'rgb={self.publish_rgb}, builtin_scan={self.publish_scan})'
            )
        except Exception as exc:
            self.get_logger().error(str(exc))

        self._last_warn_wall = 0.0
        self.timer = self.create_timer(1.0 / self.frame_rate_hz, self._capture_tick)

    def _build_camera_info(self, stamp, frame_id: str, params: dict):
        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.width = params['width']
        msg.height = params['height']
        msg.distortion_model = params['distortion_model']
        msg.d = list(params['d'])
        msg.k = list(params['k'])
        msg.r = list(params['r'])
        msg.p = list(params['p'])
        return msg

    def _warn_throttled(self, text: str, interval_sec: float = 5.0):
        now = time.monotonic()
        if now - self._last_warn_wall >= interval_sec:
            self._last_warn_wall = now
            self.get_logger().warn(text)

    def _capture_tick(self):
        if self.backend is None:
            self._warn_throttled(
                'Kinect backend inactive — install libfreenect0.5 and verify 12V + USB connection.'
            )
            return

        stamp = self.get_clock().now().to_msg()

        # 1. Depth frame (640x480 uint16 millimeters)
        depth_mm = self.backend.get_depth_mm()
        if depth_mm is None:
            self._warn_throttled(
                'No depth frame from Xbox 360 Kinect — check 12V power from WAGO bus, USB cable, '
                'and udev permissions (99-kerfus-usb.rules).'
            )
            return

        if self.flip_180:
            depth_mm = flip_image_180(depth_mm)

        depth_msg = Image()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = self.depth_frame_id
        depth_msg.height, depth_msg.width = depth_mm.shape
        depth_msg.encoding = '16UC1'
        depth_msg.is_bigendian = 0
        depth_msg.step = depth_msg.width * 2
        depth_msg.data = depth_mm.tobytes()

        self.depth_pub.publish(depth_msg)
        self.depth_info_pub.publish(
            self._build_camera_info(stamp, self.depth_frame_id, self._depth_info_dict)
        )

        # 2. Optional built-in LaserScan fallback
        if self.scan_pub is not None:
            a_min, a_max, a_inc, ranges = depth_mm_to_laserscan_arrays(
                depth_mm,
                fx=self.depth_fx,
                cx=self.depth_cx,
                scan_height=self.scan_height,
                range_min=self.range_min,
                range_max=self.range_max,
            )
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = self.scan_frame_id
            scan.angle_min = a_min
            scan.angle_max = a_max
            scan.angle_increment = a_inc
            scan.scan_time = 1.0 / self.frame_rate_hz
            scan.range_min = self.range_min
            scan.range_max = self.range_max
            scan.ranges = ranges.tolist()
            self.scan_pub.publish(scan)

        # 3. Optional RGB frame (640x480x3 uint8)
        if self.rgb_pub is not None:
            rgb = self.backend.get_rgb()
            if rgb is not None:
                if self.flip_180:
                    rgb = flip_image_180(rgb)
                rgb_msg = Image()
                rgb_msg.header.stamp = stamp
                rgb_msg.header.frame_id = self.rgb_frame_id
                rgb_msg.height, rgb_msg.width = rgb.shape[:2]
                rgb_msg.encoding = 'rgb8'
                rgb_msg.is_bigendian = 0
                rgb_msg.step = rgb_msg.width * 3
                rgb_msg.data = rgb.tobytes()
                self.rgb_pub.publish(rgb_msg)
                self.rgb_info_pub.publish(
                    self._build_camera_info(stamp, self.rgb_frame_id, self._rgb_info_dict)
                )

    def destroy_node(self):
        if self.backend is not None:
            self.backend.close()
        super().destroy_node()


def main(args=None):
    if rclpy is None:
        raise RuntimeError('rclpy is not available; source /opt/ros/humble/setup.bash first.')
    rclpy.init(args=args)
    node = Kinect360Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
