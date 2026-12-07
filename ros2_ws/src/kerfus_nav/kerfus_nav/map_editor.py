#!/usr/bin/env python3
"""Interactive PyQt5 Semantic Map Editor for Kerfus.

How this script works
---------------------
This desktop application lets you open any ROS 2 occupancy map (`.yaml` +
`.pgm`/`.png`), draw and refine named semantic areas (polygons, rectangles, or
point spots with Nav2 goal poses and headings), clean up occupancy grid pixels
with a brush, and test or send voice/text navigation commands live to Kerfus.

Main components & data flow
---------------------------
- **`OptionalRosBridge`** — Lazily imports `rclpy` / `tf2_ros` and runs a daemon
  thread that polls the `map -> base_footprint` TF transform for the live robot
  overlay and publishes `/kerfus/voice_command`, `/kerfus/patrol_control`, and
  `/goal_pose`. Automatically falls back to offline mode when ROS 2 is absent or
  `--no-ros` is passed.
- **`PushToTalkWorker` (`QThread`)** — Records microphone audio and runs speech
  transcription off the Qt UI thread, emitting `finished_text` or `failed`.
- **`MapCanvas` (`QWidget`)** — Zoomable, pannable `QPainter` viewport showing
  the colorized occupancy grid, 1 m metric grid, translucent zones, draggable
  vertices/goals/heading arrows, and live robot pose. Reports user interactions
  back to the window via PyQt5 signals (`zone_selected`, `zones_changed`,
  `zone_created`, `map_pixels_changed`, `cursor_moved`).
- **`MapEditorWindow` (`QMainWindow`)** — Owns the authoritative `map_data` and
  `zones` list, manages undo/redo snapshots, synchronizes the sidebar list,
  property inspector, and voice/text tester, and polls `OptionalRosBridge` at
  10 Hz via a `QTimer`.

Usage:
  ros2 run kerfus_nav map_editor [/path/to/map.yaml]
  # or standalone without ROS 2 sourced:
  python3 map_editor.py [/path/to/map.yaml]
"""

import argparse
import copy
import math
import os
import sys
import threading
from typing import List, Optional, Tuple

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QKeySequence,
    QPainter,
    QPainterPath,
    QPen,
    QPolygonF,
)
from PyQt5.QtWidgets import (
    QAction,
    QActionGroup,
    QApplication,
    QColorDialog,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QShortcut,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QTextEdit,
    QToolBar,
    QVBoxLayout,
    QWidget,
)

try:
    from kerfus_nav.map_zones import (
        DEFAULT_ZONE_COLORS,
        MapZone,
        OccupancyMapData,
        default_zones_path_for_map,
        find_safe_goal_in_polygon,
        find_zone_containing_point,
        load_ros_map,
        load_zones,
        parse_voice_command,
        point_in_polygon,
        polygon_area,
        save_zones,
        slugify,
    )
    from kerfus_nav.speech_engine import (
        SpeechRecognizer,
        detect_available_backends,
        install_instructions,
    )
except ImportError:
    # Support running directly as `python3 map_editor.py` outside a ROS workspace
    _HERE = os.path.dirname(os.path.abspath(__file__))
    if _HERE not in sys.path:
        sys.path.insert(0, _HERE)
    from map_zones import (  # type: ignore
        DEFAULT_ZONE_COLORS,
        MapZone,
        OccupancyMapData,
        default_zones_path_for_map,
        find_safe_goal_in_polygon,
        find_zone_containing_point,
        load_ros_map,
        load_zones,
        parse_voice_command,
        point_in_polygon,
        polygon_area,
        save_zones,
        slugify,
    )
    from speech_engine import (  # type: ignore
        SpeechRecognizer,
        detect_available_backends,
        install_instructions,
    )


# --- Dark Theme Stylesheet ---

DARK_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #1e222a;
    color: #e2e8f0;
    font-family: "Inter", "Ubuntu", "DejaVu Sans", sans-serif;
    font-size: 13px;
}
QToolBar {
    background-color: #262b36;
    border-bottom: 1px solid #353c4a;
    spacing: 6px;
    padding: 4px;
}
QToolButton {
    background-color: transparent;
    color: #e2e8f0;
    padding: 5px 10px;
    border-radius: 5px;
    border: 1px solid transparent;
}
QToolButton:hover {
    background-color: #323947;
}
QToolButton:checked {
    background-color: #0284c7;
    border: 1px solid #38bdf8;
    color: #ffffff;
    font-weight: bold;
}
QGroupBox {
    border: 1px solid #353c4a;
    border-radius: 6px;
    margin-top: 10px;
    padding-top: 10px;
    font-weight: bold;
    color: #93c5fd;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
}
QLineEdit, QTextEdit, QDoubleSpinBox, QSpinBox, QComboBox, QListWidget {
    background-color: #14171d;
    border: 1px solid #3b4252;
    border-radius: 4px;
    padding: 4px 6px;
    color: #f1f5f9;
}
QLineEdit:focus, QTextEdit:focus, QDoubleSpinBox:focus {
    border: 1px solid #38bdf8;
}
QListWidget::item {
    padding: 6px 8px;
    border-radius: 4px;
}
QListWidget::item:selected {
    background-color: #0369a1;
    color: #ffffff;
}
QPushButton {
    background-color: #2e3543;
    border: 1px solid #434c5e;
    border-radius: 5px;
    padding: 6px 10px;
    color: #f1f5f9;
}
QPushButton:hover {
    background-color: #3b4456;
}
QPushButton:pressed {
    background-color: #0284c7;
}
QPushButton#primaryBtn {
    background-color: #0284c7;
    border-color: #38bdf8;
    font-weight: bold;
}
QPushButton#primaryBtn:hover {
    background-color: #0369a1;
}
QPushButton#dangerBtn {
    background-color: #991b1b;
    border-color: #f87171;
}
QPushButton#dangerBtn:hover {
    background-color: #b91c1c;
}
QPushButton#micBtn {
    background-color: #0f766e;
    border-color: #2dd4bf;
    font-weight: bold;
}
QPushButton#micBtn:hover {
    background-color: #115e59;
}
QStatusBar {
    background-color: #262b36;
    border-top: 1px solid #353c4a;
    color: #cbd5e1;
}
"""


# --- Optional Live ROS 2 Bridge ---


class OptionalRosBridge:
    """Optional live ROS 2 bridge for robot pose overlay & sending navigation goals.

    All ROS 2 imports happen lazily inside `__init__` so the editor still runs
    cleanly on machines without ROS 2 installed or sourced.
    """

    def __init__(self, enabled: bool = True):
        """Initialize ROS 2 publishers and start a background TF spin thread if available."""
        self.connected = False
        self.robot_pose: Optional[Tuple[float, float, float]] = None  # x, y, yaw
        self._node = None
        self._voice_pub = None
        self._goal_pub = None
        self._patrol_pub = None
        self._tf_buffer = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        if not enabled:
            return

        try:
            import rclpy
            from geometry_msgs.msg import PoseStamped
            from std_msgs.msg import String
            from tf2_ros import Buffer, TransformListener

            if not rclpy.ok():
                rclpy.init(args=None)
            self._rclpy = rclpy
            self._PoseStamped = PoseStamped
            self._String = String

            self._node = rclpy.create_node('kerfus_map_editor')
            self._voice_pub = self._node.create_publisher(String, '/kerfus/voice_command', 10)
            self._patrol_pub = self._node.create_publisher(String, '/kerfus/patrol_control', 10)
            self._goal_pub = self._node.create_publisher(PoseStamped, '/goal_pose', 10)
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self._node)

            self.connected = True
            self._thread = threading.Thread(target=self._spin_loop, daemon=True)
            self._thread.start()
        except Exception:
            self.connected = False

    def _spin_loop(self):
        """Background thread: pump ROS 2 callbacks and read latest `map -> base_footprint` pose."""
        while not self._stop_event.is_set() and self._rclpy.ok():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.1)
                # `Time()` (zero timestamp) requests the most recent TF transform in the buffer.
                tf = self._tf_buffer.lookup_transform(
                    'map', 'base_footprint', self._rclpy.time.Time()
                )
                t = tf.transform.translation
                q = tf.transform.rotation
                # Extract planar heading (yaw about +Z) from the 3D quaternion.
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.robot_pose = (float(t.x), float(t.y), float(yaw))
            except Exception:
                pass

    def publish_voice_command(self, text: str) -> bool:
        """Publish a natural-language command string to `/kerfus/voice_command`."""
        if not self.connected or self._voice_pub is None:
            return False
        msg = self._String()
        msg.data = text
        self._voice_pub.publish(msg)
        return True

    def publish_goal_pose(self, x: float, y: float, yaw: float) -> bool:
        """Pause autonomous patrol and publish a 2D Nav2 goal pose in the `map` frame."""
        if not self.connected or self._goal_pub is None:
            return False
        # Pause autonomous patrol first so it doesn't fight the manual goal
        if self._patrol_pub is not None:
            pmsg = self._String()
            pmsg.data = 'pause'
            self._patrol_pub.publish(pmsg)
        msg = self._PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        # Convert 2D yaw into a Z-axis rotation quaternion (x=0, y=0).
        msg.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self._goal_pub.publish(msg)
        return True

    def publish_stop(self) -> bool:
        """Stop autonomous patrol and send a `'stop'` voice command to halt the robot."""
        if not self.connected:
            return False
        if self._patrol_pub is not None:
            pmsg = self._String()
            pmsg.data = 'stop'
            self._patrol_pub.publish(pmsg)
        return self.publish_voice_command('stop')

    def shutdown(self):
        """Stop the background spin thread and destroy the ROS 2 node cleanly."""
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass


# --- Background Push-to-Talk Speech Worker ---


class PushToTalkWorker(QThread):
    """Background Qt thread for recording and transcribing a voice command."""

    finished_text = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, recognizer: SpeechRecognizer, max_seconds: float = 5.0):
        """Store the speech recognizer and maximum capture duration."""
        super().__init__()
        self.recognizer = recognizer
        self.max_seconds = max_seconds

    def run(self):
        """Record microphone PCM audio, transcribe it, and emit `finished_text` or `failed`."""
        try:
            pcm = self.recognizer.record_push_to_talk(max_seconds=self.max_seconds)
            if not pcm:
                self.failed.emit('No audio captured from microphone.')
                return
            text = self.recognizer.transcribe_pcm16(pcm)
            self.finished_text.emit(text)
        except Exception as exc:
            self.failed.emit(str(exc))


# --- Interactive Map Canvas (MapCanvas) ---


class MapCanvas(QWidget):
    """Interactive zoomable occupancy-map canvas with polygon & goal editing."""

    # Signals emitted to `MapEditorWindow` so the sidebar and status bar stay in sync.
    zone_selected = pyqtSignal(int)
    zones_changed = pyqtSignal()
    zone_created = pyqtSignal(int)
    map_pixels_changed = pyqtSignal()
    cursor_moved = pyqtSignal(float, float, int, int, str, str)

    def __init__(self, parent=None):
        """Initialize canvas tool state, viewport transform, and drag/draft buffers."""
        super().__init__(parent)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)

        self.map_data: Optional[OccupancyMapData] = None
        self._qimage: Optional[QImage] = None
        self.zones: List[MapZone] = []
        self.selected_idx: int = -1
        self.highlight_idx: int = -1

        self.tool: str = 'select'  # select | polygon | rect | goal | paint
        self.paint_value: int = 0  # 0=wall, 254=free, 205=unknown
        self.brush_radius_px: int = 2
        self.show_grid: bool = True

        # View transform: screen_px = map_image_pixel * zoom + pan
        self.zoom: float = 3.0
        self.pan_x: float = 20.0
        self.pan_y: float = 20.0

        # Live robot pose (x, y, yaw) in map frame
        self.robot_pose: Optional[Tuple[float, float, float]] = None

        # Interaction state
        self._panning = False
        self._space_held = False
        self._pan_start = QPointF()
        self._pan_origin = QPointF()

        self._draft_polygon: List[Tuple[float, float]] = []
        self._hover_world: Optional[Tuple[float, float]] = None
        self._rect_start_world: Optional[Tuple[float, float]] = None
        self._rect_cur_world: Optional[Tuple[float, float]] = None

        self._drag_mode: Optional[str] = None  # vertex | goal | heading | paint | set_goal_drag
        self._drag_zone_idx: int = -1
        self._drag_vertex_idx: int = -1
        self._drag_modified: bool = False

    def set_map(self, map_data: OccupancyMapData):
        """Bind a loaded `OccupancyMapData`, build its colorized QImage, and fit to view."""
        self.map_data = map_data
        self._rebuild_qimage()
        self.fit_to_view()
        self.update()

    def _rebuild_qimage(self):
        """Convert raw grayscale occupancy pixels into a high-contrast RGB `QImage`."""
        if self.map_data is None:
            self._qimage = None
            return
        arr = np.ascontiguousarray(self.map_data.pixels, dtype=np.uint8)
        h, w = arr.shape
        # Colorize occupancy map slightly for visual clarity (dark charcoal walls, light slate free, mid-gray unknown)
        rgb = np.empty((h, w, 3), dtype=np.uint8)
        rgb[:, :, 0] = arr
        rgb[:, :, 1] = arr
        rgb[:, :, 2] = arr
        # Unknown (~205) -> cool dark slate so white free space pops clearly
        unknown_mask = (arr >= 180) & (arr <= 220)
        rgb[unknown_mask] = [52, 58, 70]
        # Free (>220) -> soft clean off-white
        free_mask = arr > 220
        rgb[free_mask] = [232, 237, 244]
        # Occupied (<100) -> deep navy-black
        occ_mask = arr < 100
        rgb[occ_mask] = [20, 24, 31]

        # Keep `_rgb_backing` alive on `self`: QImage wraps its raw memory buffer
        # without copying, so letting the NumPy array be freed would corrupt rendering.
        self._rgb_backing = np.ascontiguousarray(rgb)
        self._qimage = QImage(
            self._rgb_backing.data, w, h, 3 * w, QImage.Format_RGB888
        )

    def set_zones(self, zones: List[MapZone], selected_idx: int = -1):
        """Replace the canvas's reference to `zones` and update the active selection index."""
        self.zones = zones
        self.selected_idx = selected_idx if 0 <= selected_idx < len(zones) else -1
        self.update()

    def set_tool(self, tool: str):
        """Switch the active tool, clear any unfinished draft shapes, and set the cursor."""
        self.tool = tool
        self._draft_polygon.clear()
        self._rect_start_world = None
        self._rect_cur_world = None
        self._drag_mode = None
        cursors = {
            'select': Qt.ArrowCursor,
            'polygon': Qt.CrossCursor,
            'rect': Qt.CrossCursor,
            'goal': Qt.CrossCursor,
            'paint': Qt.CrossCursor,
        }
        self.setCursor(cursors.get(tool, Qt.ArrowCursor))
        self.update()

    # --- Viewport & coordinate transforms ---
    # World (ROS `map` meters, +Y up) <-> Map pixel (+Y down) <-> Screen widget px.

    def fit_to_view(self):
        """Compute zoom and pan offsets so the entire occupancy map fits centered in the widget."""
        if self.map_data is None or self.width() <= 10 or self.height() <= 10:
            return
        margin = 30.0
        zx = (self.width() - 2 * margin) / max(1, self.map_data.width)
        zy = (self.height() - 2 * margin) / max(1, self.map_data.height)
        self.zoom = max(0.5, min(25.0, min(zx, zy)))
        self.pan_x = (self.width() - self.map_data.width * self.zoom) * 0.5
        self.pan_y = (self.height() - self.map_data.height * self.zoom) * 0.5
        self.update()

    def pixel_to_screen(self, px: float, py: float) -> QPointF:
        """Convert occupancy-image pixel coordinates to Qt widget screen coordinates."""
        return QPointF(px * self.zoom + self.pan_x, py * self.zoom + self.pan_y)

    def screen_to_pixel(self, sx: float, sy: float) -> Tuple[float, float]:
        """Convert Qt widget screen coordinates to occupancy-image pixel coordinates."""
        return (sx - self.pan_x) / self.zoom, (sy - self.pan_y) / self.zoom

    def world_to_screen(self, wx: float, wy: float) -> QPointF:
        """Convert ROS `map`-frame world meters to Qt widget screen coordinates."""
        assert self.map_data is not None
        px, py = self.map_data.world_to_pixel(wx, wy)
        return self.pixel_to_screen(px, py)

    def screen_to_world(self, sx: float, sy: float) -> Tuple[float, float]:
        """Convert Qt widget screen coordinates to ROS `map`-frame world meters."""
        assert self.map_data is not None
        px, py = self.screen_to_pixel(sx, sy)
        return self.map_data.pixel_to_world(px, py)

    # --- Keyboard, wheel & hit-testing ---

    def resizeEvent(self, event):
        """Auto-fit the map on first layout if the user hasn't zoomed or panned yet."""
        super().resizeEvent(event)
        if self.map_data is not None and self.zoom == 3.0 and self.pan_x == 20.0:
            self.fit_to_view()

    def keyPressEvent(self, event):
        """Handle Spacebar panning and Enter/Esc/Backspace during polygon drafting."""
        if event.key() == Qt.Key_Space:
            self._space_held = True
            self.setCursor(Qt.OpenHandCursor)
            return
        if self.tool == 'polygon' and self._draft_polygon:
            if event.key() in (Qt.Key_Return, Qt.Key_Enter):
                self._finish_draft_polygon()
                return
            if event.key() == Qt.Key_Escape:
                self._draft_polygon.clear()
                self.update()
                return
            if event.key() == Qt.Key_Backspace:
                self._draft_polygon.pop()
                self.update()
                return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        """Restore the active tool cursor when Spacebar is released."""
        if event.key() == Qt.Key_Space:
            self._space_held = False
            self.set_tool(self.tool)
            return
        super().keyReleaseEvent(event)

    def wheelEvent(self, event):
        """Zoom smoothly toward or away from the cursor position on mouse-wheel scroll."""
        if self.map_data is None:
            return
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.15 if delta > 0 else (1.0 / 1.15)
        old_zoom = self.zoom
        new_zoom = max(0.3, min(40.0, old_zoom * factor))
        # Keep the map pixel directly beneath the cursor anchored at the same screen spot.
        pos = event.pos()
        px, py = self.screen_to_pixel(pos.x(), pos.y())
        self.zoom = new_zoom
        self.pan_x = pos.x() - px * self.zoom
        self.pan_y = pos.y() - py * self.zoom
        self.update()

    def _hit_test_goal_heading(self, sx: float, sy: float) -> Optional[int]:
        """Return the index of the zone whose goal arrow tip is within 10 px of `(sx, sy)`."""
        if self.map_data is None:
            return None
        # Check the selected zone first so overlapping handles on the active zone win.
        order = ([self.selected_idx] if self.selected_idx >= 0 else []) + [
            i for i in range(len(self.zones)) if i != self.selected_idx
        ]
        for idx in order:
            z = self.zones[idx]
            origin = self.world_to_screen(z.goal_x, z.goal_y)
            arrow_len = 28.0
            # Screen Y increases downward while ROS world Y increases upward, hence `-sin(yaw)`.
            tip = QPointF(
                origin.x() + math.cos(z.goal_yaw) * arrow_len,
                origin.y() - math.sin(z.goal_yaw) * arrow_len,
            )
            if math.hypot(sx - tip.x(), sy - tip.y()) <= 10.0:
                return idx
        return None

    def _hit_test_goal_center(self, sx: float, sy: float) -> Optional[int]:
        """Return the index of the zone whose goal pin is within 11 px of `(sx, sy)`."""
        if self.map_data is None:
            return None
        order = ([self.selected_idx] if self.selected_idx >= 0 else []) + [
            i for i in range(len(self.zones)) if i != self.selected_idx
        ]
        for idx in order:
            z = self.zones[idx]
            pt = self.world_to_screen(z.goal_x, z.goal_y)
            if math.hypot(sx - pt.x(), sy - pt.y()) <= 11.0:
                return idx
        return None

    def _hit_test_vertex(self, sx: float, sy: float) -> Optional[Tuple[int, int]]:
        """Return `(zone_idx, vertex_idx)` if a polygon corner is within 9 px of `(sx, sy)`."""
        if self.map_data is None:
            return None
        order = ([self.selected_idx] if self.selected_idx >= 0 else []) + [
            i for i in range(len(self.zones)) if i != self.selected_idx
        ]
        for idx in order:
            z = self.zones[idx]
            for v_idx, (wx, wy) in enumerate(z.polygon):
                pt = self.world_to_screen(wx, wy)
                if math.hypot(sx - pt.x(), sy - pt.y()) <= 9.0:
                    return idx, v_idx
        return None

    def _hit_test_polygon_body(self, wx: float, wy: float) -> int:
        """Return the smallest polygon zone containing world point `(wx, wy)`, or -1."""
        matches = [
            (polygon_area(z.polygon), i)
            for i, z in enumerate(self.zones)
            if len(z.polygon) >= 3 and point_in_polygon(wx, wy, z.polygon)
        ]
        if not matches:
            return -1
        # Prefer the smallest containing area so nested sub-zones remain clickable.
        matches.sort(key=lambda item: item[0])
        return matches[0][1]

    def _paint_at_screen(self, sx: float, sy: float):
        """Stamp a circular occupancy brush onto `map_data.pixels` at screen position `(sx, sy)`."""
        if self.map_data is None:
            return
        px_f, py_f = self.screen_to_pixel(sx, sy)
        cx, cy = int(round(px_f)), int(round(py_f))
        r = self.brush_radius_px
        h, w = self.map_data.pixels.shape
        y0 = max(0, cy - r)
        y1 = min(h, cy + r + 1)
        x0 = max(0, cx - r)
        x1 = min(w, cx + r + 1)
        if y0 >= y1 or x0 >= x1:
            return
        yy, xx = np.ogrid[y0:y1, x0:x1]
        mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= r * r
        self.map_data.pixels[y0:y1, x0:x1][mask] = self.paint_value
        self._rebuild_qimage()
        self._drag_modified = True
        self.update()

    # --- Mouse interaction ---

    def mousePressEvent(self, event):
        """Dispatch mouse presses for panning, painting, shape drawing, or handle grabbing."""
        if self.map_data is None:
            return
        sx, sy = float(event.x()), float(event.y())

        # Panning with middle button, Space+left, or right-drag in select mode (when not on vertex)
        if event.button() == Qt.MiddleButton or (
            event.button() == Qt.LeftButton and self._space_held
        ):
            self._panning = True
            self._pan_start = QPointF(sx, sy)
            self._pan_origin = QPointF(self.pan_x, self.pan_y)
            self.setCursor(Qt.ClosedHandCursor)
            return

        if event.button() == Qt.RightButton:
            if self.tool == 'polygon' and self._draft_polygon:
                self._draft_polygon.pop()
                self.update()
                return
            if self.tool == 'select':
                vhit = self._hit_test_vertex(sx, sy)
                if vhit is not None:
                    z_idx, v_idx = vhit
                    if len(self.zones[z_idx].polygon) > 3:
                        self.zones[z_idx].polygon.pop(v_idx)
                        self.zones_changed.emit()
                        self.update()
                    return
                self._panning = True
                self._pan_start = QPointF(sx, sy)
                self._pan_origin = QPointF(self.pan_x, self.pan_y)
                self.setCursor(Qt.ClosedHandCursor)
                return

        if event.button() != Qt.LeftButton:
            return

        wx, wy = self.screen_to_world(sx, sy)

        if self.tool == 'paint':
            self._drag_mode = 'paint'
            self._drag_modified = False
            self._paint_at_screen(sx, sy)
            return

        if self.tool == 'polygon':
            # Close polygon if clicking near first point (with >= 3 points)
            if len(self._draft_polygon) >= 3:
                first_sc = self.world_to_screen(*self._draft_polygon[0])
                if math.hypot(sx - first_sc.x(), sy - first_sc.y()) <= 12.0:
                    self._finish_draft_polygon()
                    return
            self._draft_polygon.append((wx, wy))
            self.update()
            return

        if self.tool == 'rect':
            self._rect_start_world = (wx, wy)
            self._rect_cur_world = (wx, wy)
            self.update()
            return

        if self.tool == 'goal':
            if self.selected_idx < 0:
                hit = self._hit_test_polygon_body(wx, wy)
                if hit >= 0:
                    self.selected_idx = hit
                    self.zone_selected.emit(hit)
            if self.selected_idx >= 0:
                z = self.zones[self.selected_idx]
                z.goal_x = wx
                z.goal_y = wy
                self._drag_mode = 'set_goal_drag'
                self._drag_zone_idx = self.selected_idx
                self._drag_modified = True
                self.update()
            return

        # Select / edit mode hit priority: heading tip -> goal center -> vertex -> polygon body.
        head_hit = self._hit_test_goal_heading(sx, sy)
        if head_hit is not None:
            self.selected_idx = head_hit
            self.zone_selected.emit(head_hit)
            self._drag_mode = 'heading'
            self._drag_zone_idx = head_hit
            self._drag_modified = False
            self.update()
            return

        goal_hit = self._hit_test_goal_center(sx, sy)
        if goal_hit is not None:
            self.selected_idx = goal_hit
            self.zone_selected.emit(goal_hit)
            self._drag_mode = 'goal'
            self._drag_zone_idx = goal_hit
            self._drag_modified = False
            self.update()
            return

        vert_hit = self._hit_test_vertex(sx, sy)
        if vert_hit is not None:
            z_idx, v_idx = vert_hit
            self.selected_idx = z_idx
            self.zone_selected.emit(z_idx)
            self._drag_mode = 'vertex'
            self._drag_zone_idx = z_idx
            self._drag_vertex_idx = v_idx
            self._drag_modified = False
            self.update()
            return

        body_hit = self._hit_test_polygon_body(wx, wy)
        self.selected_idx = body_hit
        self.zone_selected.emit(body_hit)
        self.update()

    def mouseDoubleClickEvent(self, event):
        """Close an in-progress polygon, or insert a vertex onto a selected polygon's nearest edge."""
        if self.map_data is None or event.button() != Qt.LeftButton:
            return
        if self.tool == 'polygon':
            if len(self._draft_polygon) >= 3:
                self._finish_draft_polygon()
            return

        if self.tool == 'select' and self.selected_idx >= 0:
            # Insert a vertex on the closest polygon edge if clicked within 10 px
            sx, sy = float(event.x()), float(event.y())
            z = self.zones[self.selected_idx]
            n = len(z.polygon)
            if n >= 3:
                best_dist = 12.0
                best_insert_idx = -1
                for i in range(n):
                    p1 = self.world_to_screen(*z.polygon[i])
                    p2 = self.world_to_screen(*z.polygon[(i + 1) % n])
                    dist = self._point_to_segment_dist(sx, sy, p1.x(), p1.y(), p2.x(), p2.y())
                    if dist < best_dist:
                        best_dist = dist
                        best_insert_idx = i + 1
                if best_insert_idx >= 0:
                    wx, wy = self.screen_to_world(sx, sy)
                    z.polygon.insert(best_insert_idx, (wx, wy))
                    self.zones_changed.emit()
                    self.update()

    @staticmethod
    def _point_to_segment_dist(px, py, x1, y1, x2, y2) -> float:
        """Compute the shortest Euclidean distance from point `(px, py)` to segment `(x1, y1)-(x2, y2)`."""
        dx, dy = x2 - x1, y2 - y1
        if dx == 0 and dy == 0:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    def mouseMoveEvent(self, event):
        """Update cursor readout, pan offset, brush painting, rubber-band shapes, or active drags."""
        if self.map_data is None:
            return
        sx, sy = float(event.x()), float(event.y())

        if self._panning:
            self.pan_x = self._pan_origin.x() + (sx - self._pan_start.x())
            self.pan_y = self._pan_origin.y() + (sy - self._pan_start.y())
            self.update()
            return

        wx, wy = self.screen_to_world(sx, sy)
        px_f, py_f = self.screen_to_pixel(sx, sy)
        px, py = int(round(px_f)), int(round(py_f))
        state = self.map_data.cell_state(px, py)
        hovered = find_zone_containing_point(wx, wy, self.zones)
        self.cursor_moved.emit(wx, wy, px, py, state, hovered.name if hovered else '')
        self._hover_world = (wx, wy)

        if self._drag_mode == 'paint':
            self._paint_at_screen(sx, sy)
            return

        if self.tool == 'rect' and self._rect_start_world is not None:
            self._rect_cur_world = (wx, wy)
            self.update()
            return

        if self._drag_mode == 'vertex' and 0 <= self._drag_zone_idx < len(self.zones):
            self.zones[self._drag_zone_idx].polygon[self._drag_vertex_idx] = (wx, wy)
            self._drag_modified = True
            self.update()
            return

        if self._drag_mode == 'goal' and 0 <= self._drag_zone_idx < len(self.zones):
            z = self.zones[self._drag_zone_idx]
            z.goal_x, z.goal_y = wx, wy
            self._drag_modified = True
            self.update()
            return

        if self._drag_mode in ('heading', 'set_goal_drag') and 0 <= self._drag_zone_idx < len(self.zones):
            z = self.zones[self._drag_zone_idx]
            if math.hypot(wx - z.goal_x, wy - z.goal_y) > 0.05:
                z.goal_yaw = math.atan2(wy - z.goal_y, wx - z.goal_x)
                self._drag_modified = True
                self.update()
            return

        if self.tool == 'polygon' and self._draft_polygon:
            self.update()

    def mouseReleaseEvent(self, event):
        """Finalize panning, rectangle creation, paint strokes, or zone geometry drags."""
        if self._panning:
            self._panning = False
            self.set_tool(self.tool)
            return

        if self.tool == 'rect' and self._rect_start_world is not None and self._rect_cur_world is not None:
            x0, y0 = self._rect_start_world
            x1, y1 = self._rect_cur_world
            self._rect_start_world = None
            self._rect_cur_world = None
            if abs(x1 - x0) > 0.15 and abs(y1 - y0) > 0.15:
                poly = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                self._create_zone_from_polygon(poly)
            self.update()
            return

        if self._drag_mode == 'paint':
            self._drag_mode = None
            if self._drag_modified:
                self.map_pixels_changed.emit()
            return

        if self._drag_mode is not None:
            was_mod = self._drag_modified
            self._drag_mode = None
            self._drag_modified = False
            if was_mod:
                self.zones_changed.emit()

    def _finish_draft_polygon(self):
        """Commit the drafted polygon vertices as a new zone (if at least 3 corners exist)."""
        if len(self._draft_polygon) >= 3:
            poly = list(self._draft_polygon)
            self._draft_polygon.clear()
            self._create_zone_from_polygon(poly)
        else:
            self._draft_polygon.clear()
        self.update()

    def _create_zone_from_polygon(self, polygon: List[Tuple[float, float]]):
        """Append a newly drawn polygon zone with an auto-selected safe goal and emit `zone_created`."""
        idx = len(self.zones)
        name = f'Area {idx + 1}'
        existing_ids = {z.id for z in self.zones}
        base_id = slugify(name)
        zid = base_id
        suffix = 2
        while zid in existing_ids:
            zid = f'{base_id}_{suffix}'
            suffix += 1
        gx, gy = find_safe_goal_in_polygon(polygon, self.map_data, clearance_m=0.30)
        zone = MapZone(
            id=zid,
            name=name,
            description='',
            aliases=[],
            color=DEFAULT_ZONE_COLORS[idx % len(DEFAULT_ZONE_COLORS)],
            polygon=polygon,
            goal_x=gx,
            goal_y=gy,
            goal_yaw=0.0,
        )
        self.zones.append(zone)
        self.selected_idx = len(self.zones) - 1
        self.zone_created.emit(self.selected_idx)
        self.update()

    # --- QPainter rendering ---

    def paintEvent(self, event):
        """Render the occupancy map, metric grid, zones, active drafts, and live robot pose."""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor('#151820'))

        if self.map_data is None or self._qimage is None:
            painter.setPen(QColor('#94a3b8'))
            painter.setFont(QFont('Sans Serif', 13))
            painter.drawText(
                self.rect(),
                Qt.AlignCenter,
                'Open a ROS 2 map (.yaml) to start describing areas.\nFile → Open Map (Ctrl+O)',
            )
            return

        # 1. Draw occupancy grid crisp (nearest-neighbor pixel rendering)
        painter.save()
        painter.setRenderHint(QPainter.SmoothPixmapTransform, False)
        target_rect = QRectF(
            self.pan_x,
            self.pan_y,
            self.map_data.width * self.zoom,
            self.map_data.height * self.zoom,
        )
        painter.drawImage(target_rect, self._qimage)
        painter.restore()

        # 2. Optional 1-meter metric grid & map origin axes
        if self.show_grid:
            self._draw_metric_grid(painter)

        # 3. Draw saved zones
        for idx, z in enumerate(self.zones):
            self._draw_zone(
                painter,
                z,
                is_selected=(idx == self.selected_idx),
                is_highlighted=(idx == self.highlight_idx),
            )

        # 4. Draw in-progress polygon draft
        if self.tool == 'polygon' and self._draft_polygon:
            pts = [self.world_to_screen(wx, wy) for wx, wy in self._draft_polygon]
            pen = QPen(QColor('#38bdf8'), 2.2, Qt.DashLine)
            painter.setPen(pen)
            for i in range(len(pts) - 1):
                painter.drawLine(pts[i], pts[i + 1])
            if self._hover_world is not None:
                painter.drawLine(pts[-1], self.world_to_screen(*self._hover_world))
            # Draw vertices; highlight first vertex so closing is obvious
            for i, p in enumerate(pts):
                painter.setBrush(QBrush(QColor('#4ade80' if i == 0 else '#38bdf8')))
                painter.setPen(QPen(QColor('#0f172a'), 1.5))
                r = 6.5 if i == 0 else 4.5
                painter.drawEllipse(p, r, r)

        # 5. Draw in-progress rectangle draft
        if self.tool == 'rect' and self._rect_start_world and self._rect_cur_world:
            p0 = self.world_to_screen(*self._rect_start_world)
            p1 = self.world_to_screen(*self._rect_cur_world)
            rect = QRectF(p0, p1).normalized()
            painter.setPen(QPen(QColor('#38bdf8'), 2.0, Qt.DashLine))
            painter.setBrush(QBrush(QColor(56, 189, 248, 45)))
            painter.drawRect(rect)

        # 6. Draw live robot pose if ROS 2 TF is available
        if self.robot_pose is not None:
            rx, ry, ryaw = self.robot_pose
            rp = self.world_to_screen(rx, ry)
            painter.setPen(QPen(QColor('#ffffff'), 2.0))
            painter.setBrush(QBrush(QColor('#ef4444')))
            painter.drawEllipse(rp, 8.0, 8.0)
            tip = QPointF(rp.x() + math.cos(ryaw) * 18.0, rp.y() - math.sin(ryaw) * 18.0)
            painter.setPen(QPen(QColor('#fef08a'), 2.5))
            painter.drawLine(rp, tip)

    def _draw_metric_grid(self, painter: QPainter):
        """Draw 1-meter world grid lines and red (+X) / green (+Y) map-origin axes."""
        assert self.map_data is not None
        min_x = self.map_data.origin_x
        max_x = min_x + self.map_data.width * self.map_data.resolution
        min_y = self.map_data.origin_y
        max_y = min_y + self.map_data.height * self.map_data.resolution

        pen_grid = QPen(QColor(148, 163, 184, 55), 1.0)
        painter.setPen(pen_grid)

        x0 = math.ceil(min_x)
        x1 = math.floor(max_x)
        for gx in range(x0, x1 + 1):
            a = self.world_to_screen(float(gx), min_y)
            b = self.world_to_screen(float(gx), max_y)
            painter.drawLine(a, b)

        y0 = math.ceil(min_y)
        y1 = math.floor(max_y)
        for gy in range(y0, y1 + 1):
            a = self.world_to_screen(min_x, float(gy))
            b = self.world_to_screen(max_x, float(gy))
            painter.drawLine(a, b)

        # World origin (0, 0) X/Y axes (screen -Y corresponds to ROS +Y).
        origin = self.world_to_screen(0.0, 0.0)
        px_per_m = self.zoom / self.map_data.resolution
        axis_len = min(45.0, max(18.0, px_per_m * 0.5))
        painter.setPen(QPen(QColor('#ef4444'), 2.0))
        painter.drawLine(origin, QPointF(origin.x() + axis_len, origin.y()))
        painter.setPen(QPen(QColor('#22c55e'), 2.0))
        painter.drawLine(origin, QPointF(origin.x(), origin.y() - axis_len))

    def _draw_zone(
        self, painter: QPainter, zone: MapZone, is_selected: bool, is_highlighted: bool
    ):
        """Draw one semantic zone: translucent polygon, vertex handles, goal arrow, and label pill."""
        base_color = QColor(zone.color)
        if not base_color.isValid():
            base_color = QColor('#38bdf8')

        fill = QColor(base_color)
        fill.setAlpha(95 if (is_selected or is_highlighted) else 52)
        border = QColor('#ffffff' if is_highlighted else base_color)
        border_width = 3.2 if (is_selected or is_highlighted) else 2.0

        # Polygon body & vertices
        if len(zone.polygon) >= 3:
            qpoly = QPolygonF([self.world_to_screen(wx, wy) for wx, wy in zone.polygon])
            painter.setBrush(QBrush(fill))
            painter.setPen(QPen(border, border_width))
            painter.drawPolygon(qpoly)

            if is_selected:
                for wx, wy in zone.polygon:
                    pt = self.world_to_screen(wx, wy)
                    painter.setBrush(QBrush(QColor('#ffffff')))
                    painter.setPen(QPen(base_color, 2.0))
                    painter.drawEllipse(pt, 5.0, 5.0)

        # Goal marker & heading arrow
        gp = self.world_to_screen(zone.goal_x, zone.goal_y)
        arrow_len = 28.0
        tip = QPointF(
            gp.x() + math.cos(zone.goal_yaw) * arrow_len,
            gp.y() - math.sin(zone.goal_yaw) * arrow_len,
        )

        painter.setPen(QPen(QColor('#0f172a'), 4.0))
        painter.drawLine(gp, tip)
        painter.setPen(QPen(QColor('#ffffff' if is_selected else base_color), 2.2))
        painter.drawLine(gp, tip)

        # Arrowhead
        head_len = 8.0
        ang = math.atan2(tip.y() - gp.y(), tip.x() - gp.x())
        p_left = QPointF(
            tip.x() - head_len * math.cos(ang - 0.5),
            tip.y() - head_len * math.sin(ang - 0.5),
        )
        p_right = QPointF(
            tip.x() - head_len * math.cos(ang + 0.5),
            tip.y() - head_len * math.sin(ang + 0.5),
        )
        path = QPainterPath()
        path.moveTo(tip)
        path.lineTo(p_left)
        path.lineTo(p_right)
        path.closeSubpath()
        painter.fillPath(path, QBrush(QColor('#ffffff' if is_selected else base_color)))

        # Goal pin dot
        painter.setPen(QPen(QColor('#0f172a'), 2.0))
        painter.setBrush(QBrush(base_color))
        painter.drawEllipse(gp, 6.5 if is_selected else 5.0, 6.5 if is_selected else 5.0)

        # Floating readable label pill above goal
        font = QFont('Sans Serif', 9, QFont.Bold)
        painter.setFont(font)
        fm = painter.fontMetrics()
        label = zone.name
        tw = fm.horizontalAdvance(label) + 12
        th = fm.height() + 6
        label_rect = QRectF(gp.x() - tw * 0.5, gp.y() - th - 12, tw, th)
        painter.setPen(QPen(border if is_selected else QColor(base_color.red(), base_color.green(), base_color.blue(), 190), 1.3))
        painter.setBrush(QBrush(QColor(15, 23, 42, 215)))
        painter.drawRoundedRect(label_rect, 4.0, 4.0)
        painter.setPen(QColor('#f8fafc'))
        painter.drawText(label_rect, Qt.AlignCenter, label)


# --- Main Editor Window (MapEditorWindow) ---


class MapEditorWindow(QMainWindow):
    """Main Kerfus Semantic Map Editor window."""

    def __init__(
        self,
        initial_map_yaml: str = '',
        initial_zones_yaml: str = '',
        enable_ros: bool = True,
    ):
        """Construct the editor UI, optional ROS 2 bridge, timers, and load any initial map."""
        super().__init__()
        self.setWindowTitle('Kerfus Semantic Map Editor')
        self.resize(1380, 860)
        self.setStyleSheet(DARK_STYLESHEET)

        self.map_data: Optional[OccupancyMapData] = None
        self.zones: List[MapZone] = []
        self.zones_path: str = initial_zones_yaml
        self.map_pixels_dirty: bool = False
        self.zones_dirty: bool = False
        # Guard set while loading inspector widgets to prevent `textChanged`/`valueChanged` feedback.
        self._updating_inspector: bool = False

        # Each history entry stores `(zones_copy, optional_pixels_copy)` so pixel arrays
        # are only duplicated when occupancy painting actually occurred.
        self._undo_stack: List[Tuple[List[MapZone], Optional[np.ndarray]]] = []
        self._redo_stack: List[Tuple[List[MapZone], Optional[np.ndarray]]] = []

        self.ros_bridge = OptionalRosBridge(enabled=enable_ros)
        self.speech_recognizer: Optional[SpeechRecognizer] = None
        self._ptt_worker: Optional[PushToTalkWorker] = None

        self._build_ui()
        self._build_toolbar_and_menus()
        self._setup_shortcuts()

        # Refresh live robot pose on canvas at 10 Hz when ROS 2 is active
        self._ros_timer = QTimer(self)
        self._ros_timer.timeout.connect(self._poll_ros_pose)
        self._ros_timer.start(100)

        if initial_map_yaml and os.path.isfile(os.path.expanduser(initial_map_yaml)):
            self.open_map(initial_map_yaml, zones_override=initial_zones_yaml)
        else:
            # Auto-discover workspace default map if present
            for candidate in (
                os.path.abspath('maps/kerfus_arena.yaml'),
                os.path.expanduser('~/freecadprojects/kerfus/maps/kerfus_arena.yaml'),
            ):
                if os.path.isfile(candidate):
                    self.open_map(candidate, zones_override=initial_zones_yaml)
                    break

    # --- UI construction, toolbar & shortcuts ---

    def _build_ui(self):
        """Build the horizontal splitter: interactive map canvas on the left, sidebar on the right."""
        splitter = QSplitter(Qt.Horizontal)

        # Left: Interactive Map Canvas
        self.canvas = MapCanvas()
        self.canvas.zone_selected.connect(self._on_canvas_zone_selected)
        self.canvas.zones_changed.connect(self._on_canvas_zones_changed)
        self.canvas.zone_created.connect(self._on_canvas_zone_created)
        self.canvas.map_pixels_changed.connect(self._on_map_pixels_changed)
        self.canvas.cursor_moved.connect(self._on_cursor_moved)
        splitter.addWidget(self.canvas)

        # Right: Sidebar with Areas list, Inspector, and Voice/Command panel
        sidebar = QWidget()
        sidebar.setMinimumWidth(360)
        sidebar.setMaximumWidth(460)
        side_layout = QVBoxLayout(sidebar)
        side_layout.setContentsMargins(8, 8, 8, 8)
        side_layout.setSpacing(8)

        # --- Areas List Group ---
        list_group = QGroupBox('Described Areas')
        list_layout = QVBoxLayout(list_group)
        self.search_edit = QLineEdit()
        self.search_edit.setPlaceholderText('Filter areas by name or description...')
        self.search_edit.textChanged.connect(self._refresh_zone_list)
        list_layout.addWidget(self.search_edit)

        self.zone_list = QListWidget()
        self.zone_list.setMaximumHeight(165)
        self.zone_list.currentRowChanged.connect(self._on_list_selection_changed)
        list_layout.addWidget(self.zone_list)

        btn_row = QHBoxLayout()
        self.add_point_btn = QPushButton('+ Point Area')
        self.add_point_btn.clicked.connect(self._add_point_area)
        self.dup_btn = QPushButton('Duplicate')
        self.dup_btn.clicked.connect(self._duplicate_selected)
        self.del_btn = QPushButton('Delete')
        self.del_btn.setObjectName('dangerBtn')
        self.del_btn.clicked.connect(self._delete_selected)
        btn_row.addWidget(self.add_point_btn)
        btn_row.addWidget(self.dup_btn)
        btn_row.addWidget(self.del_btn)
        list_layout.addLayout(btn_row)
        side_layout.addWidget(list_group)

        # --- Area Properties Inspector ---
        insp_group = QGroupBox('Area Description & Goal Pose')
        insp_layout = QVBoxLayout(insp_group)
        form = QFormLayout()

        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText('e.g. Kitchen, Charging Dock, Office')
        self.name_edit.textChanged.connect(self._on_inspector_edited)
        form.addRow('Name:', self.name_edit)

        self.aliases_edit = QLineEdit()
        self.aliases_edit.setPlaceholderText('e.g. pantry, snacks, food area')
        self.aliases_edit.textChanged.connect(self._on_inspector_edited)
        form.addRow('Aliases:', self.aliases_edit)

        self.desc_edit = QTextEdit()
        self.desc_edit.setPlaceholderText(
            'Describe what is in this area (e.g. "North-west room with coffee machine and snack table"). '
            'Voice commands can match words in this description!'
        )
        self.desc_edit.setFixedHeight(78)
        self.desc_edit.textChanged.connect(self._on_inspector_edited)
        form.addRow('Description:', self.desc_edit)

        # Color picker + swatches
        color_row = QHBoxLayout()
        self.color_btn = QPushButton('Pick Color')
        self.color_btn.clicked.connect(self._pick_color)
        color_row.addWidget(self.color_btn)
        for col_hex in DEFAULT_ZONE_COLORS:
            sw = QPushButton()
            sw.setFixedSize(20, 20)
            sw.setStyleSheet(f'background-color: {col_hex}; border: 1px solid #0f172a; border-radius: 3px;')
            sw.clicked.connect(lambda _chk, c=col_hex: self._set_zone_color(c))
            color_row.addWidget(sw)
        form.addRow('Color:', color_row)

        # Goal pose spinboxes
        goal_row = QHBoxLayout()
        self.goal_x_spin = QDoubleSpinBox()
        self.goal_x_spin.setRange(-500.0, 500.0)
        self.goal_x_spin.setDecimals(2)
        self.goal_x_spin.setSingleStep(0.1)
        self.goal_x_spin.setPrefix('X: ')
        self.goal_x_spin.valueChanged.connect(self._on_inspector_edited)

        self.goal_y_spin = QDoubleSpinBox()
        self.goal_y_spin.setRange(-500.0, 500.0)
        self.goal_y_spin.setDecimals(2)
        self.goal_y_spin.setSingleStep(0.1)
        self.goal_y_spin.setPrefix('Y: ')
        self.goal_y_spin.valueChanged.connect(self._on_inspector_edited)

        self.goal_yaw_spin = QDoubleSpinBox()
        self.goal_yaw_spin.setRange(-180.0, 180.0)
        self.goal_yaw_spin.setDecimals(0)
        self.goal_yaw_spin.setSingleStep(15.0)
        self.goal_yaw_spin.setSuffix('°')
        self.goal_yaw_spin.valueChanged.connect(self._on_inspector_edited)

        goal_row.addWidget(self.goal_x_spin)
        goal_row.addWidget(self.goal_y_spin)
        goal_row.addWidget(self.goal_yaw_spin)
        form.addRow('Goal:', goal_row)
        insp_layout.addLayout(form)

        self.area_info_label = QLabel('No area selected.')
        self.area_info_label.setStyleSheet('color: #94a3b8; font-size: 12px;')
        insp_layout.addWidget(self.area_info_label)

        action_row = QHBoxLayout()
        self.snap_btn = QPushButton('Snap Goal to Free Space')
        self.snap_btn.clicked.connect(self._snap_selected_goal)
        self.send_sel_btn = QPushButton('Send Robot Here')
        self.send_sel_btn.setObjectName('primaryBtn')
        self.send_sel_btn.clicked.connect(self._send_robot_to_selected)
        self.send_sel_btn.setEnabled(self.ros_bridge.connected)
        action_row.addWidget(self.snap_btn)
        action_row.addWidget(self.send_sel_btn)
        insp_layout.addLayout(action_row)
        side_layout.addWidget(insp_group)

        # --- Voice & Command Tester Group ---
        voice_group = QGroupBox('Voice & Command Navigation')
        voice_layout = QVBoxLayout(voice_group)

        cmd_row = QHBoxLayout()
        self.cmd_edit = QLineEdit()
        self.cmd_edit.setPlaceholderText('Say or type: "go to the kitchen" or "snacks"')
        self.cmd_edit.returnPressed.connect(self._run_text_command)
        self.cmd_go_btn = QPushButton('Go / Test')
        self.cmd_go_btn.setObjectName('primaryBtn')
        self.cmd_go_btn.clicked.connect(self._run_text_command)
        cmd_row.addWidget(self.cmd_edit)
        cmd_row.addWidget(self.cmd_go_btn)
        voice_layout.addLayout(cmd_row)

        mic_row = QHBoxLayout()
        self.mic_btn = QPushButton('🎤 Speak Command')
        self.mic_btn.setObjectName('micBtn')
        self.mic_btn.clicked.connect(self._start_push_to_talk)
        self.stop_robot_btn = QPushButton('■ Stop Robot')
        self.stop_robot_btn.setObjectName('dangerBtn')
        self.stop_robot_btn.clicked.connect(self._stop_robot)
        self.stop_robot_btn.setEnabled(self.ros_bridge.connected)
        mic_row.addWidget(self.mic_btn)
        mic_row.addWidget(self.stop_robot_btn)
        voice_layout.addLayout(mic_row)

        self.cmd_result_label = QLabel(
            'ROS 2 connected — commands will drive Kerfus live.'
            if self.ros_bridge.connected
            else 'Offline editor mode — commands highlight matching areas.'
        )
        self.cmd_result_label.setWordWrap(True)
        self.cmd_result_label.setStyleSheet('color: #93c5fd; font-size: 12px;')
        voice_layout.addWidget(self.cmd_result_label)

        side_layout.addWidget(voice_group)
        side_layout.addStretch(1)

        splitter.addWidget(sidebar)
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 1)
        self.setCentralWidget(splitter)

        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bar.showMessage('Ready.')

        self._set_inspector_enabled(False)

    def _build_toolbar_and_menus(self):
        """Create the File/Edit menus and top toolbar (tools, brush controls, fit/grid toggles)."""
        menubar = self.menuBar()
        file_menu = menubar.addMenu('&File')

        open_act = QAction('Open Map (.yaml)...', self)
        open_act.setShortcut(QKeySequence.Open)
        open_act.triggered.connect(self._open_map_dialog)
        file_menu.addAction(open_act)

        save_zones_act = QAction('Save Areas (.zones.yaml)', self)
        save_zones_act.setShortcut(QKeySequence.Save)
        save_zones_act.triggered.connect(self.save_current_zones)
        file_menu.addAction(save_zones_act)

        save_zones_as_act = QAction('Save Areas As...', self)
        save_zones_as_act.triggered.connect(self._save_zones_as_dialog)
        file_menu.addAction(save_zones_as_act)

        file_menu.addSeparator()
        save_map_act = QAction('Save Edited Map Image (.pgm)', self)
        save_map_act.triggered.connect(self._save_map_image)
        file_menu.addAction(save_map_act)

        edit_menu = menubar.addMenu('&Edit')
        undo_act = QAction('Undo', self)
        undo_act.setShortcut(QKeySequence.Undo)
        undo_act.triggered.connect(self.undo)
        edit_menu.addAction(undo_act)

        redo_act = QAction('Redo', self)
        redo_act.setShortcut(QKeySequence.Redo)
        redo_act.triggered.connect(self.redo)
        edit_menu.addAction(redo_act)

        tb = QToolBar('Tools')
        tb.setMovable(False)
        self.addToolBar(tb)

        tb.addAction(open_act)
        tb.addAction(save_zones_act)
        tb.addSeparator()

        self.tool_group = QActionGroup(self)
        self.tool_group.setExclusive(True)
        self.tool_actions = {}
        tools = [
            ('select', 'Select / Edit (V)', 'V'),
            ('polygon', 'Draw Polygon (P)', 'P'),
            ('rect', 'Draw Rectangle (R)', 'R'),
            ('goal', 'Set Goal Arrow (G)', 'G'),
            ('paint', 'Paint Map (B)', 'B'),
        ]
        for key, label, shortcut in tools:
            act = QAction(label, self)
            act.setCheckable(True)
            act.setShortcut(shortcut)
            act.triggered.connect(lambda _chk, k=key: self._select_tool(k))
            self.tool_group.addAction(act)
            tb.addAction(act)
            self.tool_actions[key] = act
        self.tool_actions['select'].setChecked(True)

        tb.addSeparator()
        tb.addWidget(QLabel(' Brush: '))
        self.paint_type_combo = QComboBox()
        self.paint_type_combo.addItems(['Wall (Occupied)', 'Free Space', 'Unknown'])
        self.paint_type_combo.currentIndexChanged.connect(self._on_paint_type_changed)
        tb.addWidget(self.paint_type_combo)

        self.brush_size_spin = QSpinBox()
        self.brush_size_spin.setRange(1, 15)
        self.brush_size_spin.setValue(2)
        self.brush_size_spin.setSuffix(' px')
        self.brush_size_spin.valueChanged.connect(
            lambda val: setattr(self.canvas, 'brush_radius_px', int(val))
        )
        tb.addWidget(self.brush_size_spin)

        tb.addSeparator()
        fit_act = QAction('Fit View (F)', self)
        fit_act.setShortcut('F')
        fit_act.triggered.connect(self.canvas.fit_to_view)
        tb.addAction(fit_act)

        grid_act = QAction('Grid', self)
        grid_act.setCheckable(True)
        grid_act.setChecked(True)
        grid_act.toggled.connect(self._toggle_grid)
        tb.addAction(grid_act)

    def _setup_shortcuts(self):
        """Bind Delete key to remove the selected area when the canvas or list has focus."""
        del_sc = QShortcut(QKeySequence(Qt.Key_Delete), self)
        del_sc.activated.connect(self._delete_selected_if_canvas_focused)

    def _delete_selected_if_canvas_focused(self):
        """Guard Delete shortcut so pressing Delete inside a text box edits text, not zones."""
        focus = QApplication.focusWidget()
        if focus in (self.canvas, self.zone_list):
            self._delete_selected()

    # --- Tool selection & undo/redo history ---

    def _select_tool(self, tool_key: str):
        """Activate a canvas tool, check its toolbar action, and show a usage tip."""
        self.tool_actions[tool_key].setChecked(True)
        self.canvas.set_tool(tool_key)
        tips = {
            'select': 'Click an area to select. Drag vertices/goal/arrow. Double-click edge to add vertex. Right-click vertex to remove.',
            'polygon': 'Click to place area corners. Click first green dot, double-click, or press Enter to finish. Esc cancels.',
            'rect': 'Click and drag on the map to draw a rectangular area.',
            'goal': 'Click and drag to place the selected area goal position and facing direction.',
            'paint': 'Click and drag to paint walls/free/unknown cells onto the occupancy map.',
        }
        self.status_bar.showMessage(tips.get(tool_key, ''))

    def _on_paint_type_changed(self, idx: int):
        """Map the brush dropdown index to its ROS occupancy pixel value (0, 254, or 205)."""
        values = [0, 254, 205]
        self.canvas.paint_value = values[idx]

    def _toggle_grid(self, checked: bool):
        """Toggle the 1-meter metric grid overlay on the canvas."""
        self.canvas.show_grid = checked
        self.canvas.update()

    def _push_undo_snapshot(self, include_pixels: bool = False):
        """Record a snapshot of `self.zones` (and optionally map pixels) onto the undo stack."""
        zones_snap = [z.copy() for z in self.zones]
        pix_snap = (
            self.map_data.pixels.copy()
            if (include_pixels and self.map_data is not None)
            else None
        )
        self._undo_stack.append((zones_snap, pix_snap))
        if len(self._undo_stack) > 40:
            self._undo_stack.pop(0)
        self._redo_stack.clear()

    def undo(self):
        """Restore the previous zone/pixel snapshot and push the current state to redo."""
        if not self._undo_stack:
            return
        cur_pix = self.map_data.pixels.copy() if self.map_data is not None else None
        self._redo_stack.append(([z.copy() for z in self.zones], cur_pix))
        zones_snap, pix_snap = self._undo_stack.pop()
        self.zones = zones_snap
        if pix_snap is not None and self.map_data is not None:
            self.map_data.pixels = pix_snap
            self.canvas._rebuild_qimage()
        self.canvas.set_zones(self.zones, min(self.canvas.selected_idx, len(self.zones) - 1))
        self._refresh_zone_list()
        self._load_inspector(self.canvas.selected_idx)

    def redo(self):
        """Re-apply the most recently undone zone/pixel snapshot."""
        if not self._redo_stack:
            return
        cur_pix = self.map_data.pixels.copy() if self.map_data is not None else None
        self._undo_stack.append(([z.copy() for z in self.zones], cur_pix))
        zones_snap, pix_snap = self._redo_stack.pop()
        self.zones = zones_snap
        if pix_snap is not None and self.map_data is not None:
            self.map_data.pixels = pix_snap
            self.canvas._rebuild_qimage()
        self.canvas.set_zones(self.zones, min(self.canvas.selected_idx, len(self.zones) - 1))
        self._refresh_zone_list()
        self._load_inspector(self.canvas.selected_idx)

    # --- Map & zones file I/O ---

    def _open_map_dialog(self):
        """Show a file dialog to choose and open a ROS 2 `.yaml` map."""
        start_dir = os.path.dirname(self.map_data.yaml_path) if self.map_data else os.getcwd()
        path, _ = QFileDialog.getOpenFileName(
            self, 'Open ROS 2 Map YAML', start_dir, 'ROS Map YAML (*.yaml *.yml)'
        )
        if path:
            self.open_map(path)

    def open_map(self, map_yaml_path: str, zones_override: str = ''):
        """Load a ROS 2 occupancy map and its companion `.zones.yaml` (if present)."""
        try:
            self.map_data = load_ros_map(map_yaml_path)
        except Exception as exc:
            QMessageBox.critical(self, 'Failed to Open Map', str(exc))
            return

        self.zones_path = (
            os.path.abspath(os.path.expanduser(zones_override))
            if zones_override
            else default_zones_path_for_map(self.map_data.yaml_path)
        )
        self.zones = load_zones(self.zones_path) if os.path.isfile(self.zones_path) else []
        self._undo_stack.clear()
        self._redo_stack.clear()
        self.zones_dirty = False
        self.map_pixels_dirty = False

        self.canvas.set_map(self.map_data)
        self.canvas.set_zones(self.zones, 0 if self.zones else -1)
        self._refresh_zone_list()
        self._load_inspector(0 if self.zones else -1)
        self._update_window_title()
        self.status_bar.showMessage(
            f'Loaded {os.path.basename(self.map_data.yaml_path)} '
            f'({self.map_data.width}x{self.map_data.height} @ {self.map_data.resolution}m/px) — '
            f'{len(self.zones)} areas.'
        )

    def save_current_zones(self) -> bool:
        """Write `self.zones` to `self.zones_path` (prompting for a path if unset)."""
        if not self.zones_path:
            return self._save_zones_as_dialog()
        try:
            save_zones(
                self.zones_path,
                self.zones,
                map_yaml_path=self.map_data.yaml_path if self.map_data else None,
            )
            self.zones_dirty = False
            self._update_window_title()
            self.status_bar.showMessage(f'Saved {len(self.zones)} areas to {self.zones_path}')
            return True
        except Exception as exc:
            QMessageBox.critical(self, 'Save Failed', str(exc))
            return False

    def _save_zones_as_dialog(self) -> bool:
        """Prompt for a destination `.zones.yaml` path and save the current areas."""
        default_path = self.zones_path or (
            default_zones_path_for_map(self.map_data.yaml_path)
            if self.map_data
            else os.path.abspath('areas.zones.yaml')
        )
        path, _ = QFileDialog.getSaveFileName(
            self, 'Save Semantic Areas', default_path, 'Zones YAML (*.zones.yaml *.yaml)'
        )
        if not path:
            return False
        self.zones_path = path
        return self.save_current_zones()

    def _save_map_image(self):
        """Confirm and overwrite the map's `.pgm`/`.png` file with painted occupancy pixels."""
        if self.map_data is None:
            return
        reply = QMessageBox.question(
            self,
            'Save Map Image',
            f'Overwrite map occupancy image?\n{self.map_data.image_path}',
            QMessageBox.Yes | QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            try:
                self.map_data.save_image()
                self.map_pixels_dirty = False
                self._update_window_title()
                self.status_bar.showMessage(f'Saved map image to {self.map_data.image_path}')
            except Exception as exc:
                QMessageBox.critical(self, 'Save Map Image Failed', str(exc))

    def _update_window_title(self):
        """Reflect the loaded map name, unsaved `*` marker, and `[ROS 2 LIVE]` badge in the title."""
        map_name = os.path.basename(self.map_data.yaml_path) if self.map_data else 'No Map'
        dirty = '*' if (self.zones_dirty or self.map_pixels_dirty) else ''
        ros_tag = ' [ROS 2 LIVE]' if self.ros_bridge.connected else ''
        self.setWindowTitle(f'Kerfus Semantic Map Editor — {map_name}{dirty}{ros_tag}')

    # --- Sidebar list & inspector synchronization ---

    def _refresh_zone_list(self):
        """Filter and repopulate `self.zone_list` while preserving the active selection."""
        query = self.search_edit.text().strip().lower()
        # Block signals while rebuilding rows so `currentRowChanged` doesn't fire spuriously.
        self.zone_list.blockSignals(True)
        self.zone_list.clear()
        selected_row = -1
        for idx, z in enumerate(self.zones):
            haystack = f'{z.name} {" ".join(z.aliases)} {z.description}'.lower()
            if query and query not in haystack:
                continue
            area_m2 = polygon_area(z.polygon)
            subtitle = f'{area_m2:.1f} m²' if len(z.polygon) >= 3 else 'point'
            item = QListWidgetItem(f'●  {z.name}   ({subtitle})')
            # Store the unfiltered index in `Qt.UserRole` so search filtering still maps to `self.zones`.
            item.setData(Qt.UserRole, idx)
            item.setForeground(QColor(z.color))
            self.zone_list.addItem(item)
            if idx == self.canvas.selected_idx:
                selected_row = self.zone_list.count() - 1
        if selected_row >= 0:
            self.zone_list.setCurrentRow(selected_row)
        self.zone_list.blockSignals(False)

    def _set_inspector_enabled(self, enabled: bool):
        """Enable or disable inspector fields depending on whether a zone is selected."""
        for w in (
            self.name_edit,
            self.aliases_edit,
            self.desc_edit,
            self.color_btn,
            self.goal_x_spin,
            self.goal_y_spin,
            self.goal_yaw_spin,
            self.snap_btn,
            self.dup_btn,
            self.del_btn,
        ):
            w.setEnabled(enabled)
        self.send_sel_btn.setEnabled(enabled and self.ros_bridge.connected)

    def _load_inspector(self, idx: int):
        """Fill all inspector widgets from `self.zones[idx]` without triggering edit handlers."""
        self._updating_inspector = True
        if idx < 0 or idx >= len(self.zones):
            self._set_inspector_enabled(False)
            self.name_edit.setText('')
            self.aliases_edit.setText('')
            self.desc_edit.setPlainText('')
            self.area_info_label.setText('No area selected.')
            self._updating_inspector = False
            return

        z = self.zones[idx]
        self._set_inspector_enabled(True)
        self.name_edit.setText(z.name)
        self.aliases_edit.setText(', '.join(z.aliases))
        self.desc_edit.setPlainText(z.description)
        self.goal_x_spin.setValue(z.goal_x)
        self.goal_y_spin.setValue(z.goal_y)
        self.goal_yaw_spin.setValue(math.degrees(z.goal_yaw))
        self.color_btn.setStyleSheet(
            f'background-color: {z.color}; color: #0f172a; font-weight: bold;'
        )
        area_m2 = polygon_area(z.polygon)
        if len(z.polygon) >= 3:
            self.area_info_label.setText(
                f'Polygon: {len(z.polygon)} vertices | Area: {area_m2:.2f} m² | ID: {z.id}'
            )
        else:
            self.area_info_label.setText(f'Point-only area | ID: {z.id}')
        self._updating_inspector = False

    def _on_list_selection_changed(self, row: int):
        """Sync canvas selection and inspector when a row is picked in the sidebar list."""
        if row < 0:
            return
        item = self.zone_list.item(row)
        if item is None:
            return
        idx = int(item.data(Qt.UserRole))
        self.canvas.selected_idx = idx
        self.canvas.highlight_idx = -1
        self.canvas.update()
        self._load_inspector(idx)

    def _on_canvas_zone_selected(self, idx: int):
        """Slot for `MapCanvas.zone_selected`: refresh list highlight and inspector."""
        self.canvas.highlight_idx = -1
        self._refresh_zone_list()
        self._load_inspector(idx)

    def _on_canvas_zones_changed(self):
        """Slot for `MapCanvas.zones_changed`: mark dirty and sync sidebar with canvas edits."""
        self.zones_dirty = True
        self._refresh_zone_list()
        self._load_inspector(self.canvas.selected_idx)
        self._update_window_title()

    def _on_canvas_zone_created(self, idx: int):
        """Slot for `MapCanvas.zone_created`: push undo snapshot, focus Name, and switch to Select."""
        # The canvas already appended the new zone to `self.zones`, so snapshot `self.zones[:-1]`.
        self._undo_stack.append(([z.copy() for z in self.zones[:-1]], None))
        self._redo_stack.clear()
        self.zones_dirty = True
        self._refresh_zone_list()
        self._load_inspector(idx)
        self._update_window_title()
        self.name_edit.setFocus()
        self.name_edit.selectAll()
        self._select_tool('select')

    def _on_map_pixels_changed(self):
        """Slot for `MapCanvas.map_pixels_changed`: mark the occupancy image as modified."""
        self.map_pixels_dirty = True
        self._update_window_title()

    def _on_cursor_moved(
        self, wx: float, wy: float, px: int, py: int, cell_state: str, zone_name: str
    ):
        """Slot for `MapCanvas.cursor_moved`: show world/pixel coords, cell state, and hovered area."""
        zone_str = f' | Area: {zone_name}' if zone_name else ''
        self.status_bar.showMessage(
            f'World: ({wx:+.2f}, {wy:+.2f}) m | Pixel: ({px}, {py}) | Cell: {cell_state}{zone_str}'
        )

    def _on_inspector_edited(self):
        """Apply edited inspector fields (name, aliases, description, goal pose) to the active zone."""
        if self._updating_inspector:
            return
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones):
            return
        z = self.zones[idx]
        z.name = self.name_edit.text().strip() or f'Area {idx + 1}'
        z.id = slugify(z.name)
        z.aliases = [a.strip() for a in self.aliases_edit.text().split(',') if a.strip()]
        z.description = self.desc_edit.toPlainText().strip()
        z.goal_x = float(self.goal_x_spin.value())
        z.goal_y = float(self.goal_y_spin.value())
        z.goal_yaw = math.radians(float(self.goal_yaw_spin.value()))

        self.zones_dirty = True
        self._refresh_zone_list()
        self.canvas.update()
        self._update_window_title()

    # --- Zone CRUD actions ---

    def _pick_color(self):
        """Open a Qt color dialog to assign a custom color to the selected zone."""
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones):
            return
        col = QColorDialog.getColor(QColor(self.zones[idx].color), self, 'Choose Area Color')
        if col.isValid():
            self._set_zone_color(col.name())

    def _set_zone_color(self, hex_color: str):
        """Set the selected zone's color (undoable) and refresh UI elements."""
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones):
            return
        self._push_undo_snapshot()
        self.zones[idx].color = hex_color
        self.zones_dirty = True
        self._load_inspector(idx)
        self._refresh_zone_list()
        self.canvas.update()
        self._update_window_title()

    def _add_point_area(self):
        """Create a polygon-less point area placed on a safe free-space cell near map center."""
        self._push_undo_snapshot()
        idx = len(self.zones)
        gx, gy = (0.0, 0.0)
        if self.map_data is not None:
            cx, cy = self.map_data.pixel_to_world(self.map_data.width * 0.5, self.map_data.height * 0.5)
            gx, gy = find_safe_goal_in_polygon([], self.map_data, preferred_point=(cx, cy))
        zone = MapZone(
            id=f'point_{idx + 1}',
            name=f'Spot {idx + 1}',
            color=DEFAULT_ZONE_COLORS[idx % len(DEFAULT_ZONE_COLORS)],
            goal_x=gx,
            goal_y=gy,
        )
        self.zones.append(zone)
        self.canvas.set_zones(self.zones, len(self.zones) - 1)
        self.zones_dirty = True
        self._refresh_zone_list()
        self._load_inspector(self.canvas.selected_idx)
        self._update_window_title()
        self.name_edit.setFocus()
        self.name_edit.selectAll()

    def _duplicate_selected(self):
        """Clone the currently selected zone offset slightly in +X so both remain visible."""
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones):
            return
        self._push_undo_snapshot()
        dup = self.zones[idx].copy()
        dup.name = f'{dup.name} Copy'
        dup.id = slugify(dup.name)
        dup.goal_x += 0.35
        dup.polygon = [(x + 0.35, y) for x, y in dup.polygon]
        self.zones.append(dup)
        self.canvas.set_zones(self.zones, len(self.zones) - 1)
        self.zones_dirty = True
        self._refresh_zone_list()
        self._load_inspector(self.canvas.selected_idx)
        self._update_window_title()

    def _delete_selected(self):
        """Delete the currently selected zone (undoable)."""
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones):
            return
        self._push_undo_snapshot()
        self.zones.pop(idx)
        new_idx = min(idx, len(self.zones) - 1)
        self.canvas.set_zones(self.zones, new_idx)
        self.zones_dirty = True
        self._refresh_zone_list()
        self._load_inspector(new_idx)
        self._update_window_title()

    def _snap_selected_goal(self):
        """Move the selected zone's goal to the safest obstacle-free cell inside its area."""
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones) or self.map_data is None:
            return
        self._push_undo_snapshot()
        z = self.zones[idx]
        gx, gy = find_safe_goal_in_polygon(
            z.polygon,
            self.map_data,
            clearance_m=0.35,
            preferred_point=(z.goal_x, z.goal_y) if not z.polygon else None,
        )
        z.goal_x, z.goal_y = gx, gy
        self.zones_dirty = True
        self._load_inspector(idx)
        self.canvas.update()
        self._update_window_title()

    # --- Voice / text command testing & live ROS 2 control ---

    def _send_robot_to_selected(self):
        """Publish the selected zone's goal pose directly to ROS 2 `/goal_pose`."""
        idx = self.canvas.selected_idx
        if idx < 0 or idx >= len(self.zones):
            return
        z = self.zones[idx]
        if self.ros_bridge.publish_goal_pose(z.goal_x, z.goal_y, z.goal_yaw):
            self.cmd_result_label.setText(
                f'Sent Kerfus to "{z.name}" ({z.goal_x:.2f}, {z.goal_y:.2f}).'
            )

    def _stop_robot(self):
        """Send an immediate STOP command to the robot via ROS 2."""
        if self.ros_bridge.publish_stop():
            self.cmd_result_label.setText('Sent STOP command to Kerfus.')

    def _run_text_command(self):
        """Parse and execute the command currently typed in `self.cmd_edit`."""
        raw = self.cmd_edit.text().strip()
        if not raw:
            return
        self._handle_command_text(raw)

    def _handle_command_text(self, raw_text: str):
        """Match `raw_text` against defined zones, highlight the match, and forward to ROS 2 if live."""
        res = parse_voice_command(raw_text, self.zones)
        if res.zone is not None:
            idx = next((i for i, z in enumerate(self.zones) if z.id == res.zone.id), -1)
            self.canvas.highlight_idx = idx
            if idx >= 0:
                self.canvas.selected_idx = idx
                self._refresh_zone_list()
                self._load_inspector(idx)
            self.canvas.update()

        conf_pct = int(round(res.confidence * 100))
        detail = f' ({conf_pct}% via {res.matched_on})' if res.matched_on else ''
        msg = f'Heard: "{raw_text}" → {res.message}{detail}'

        if self.ros_bridge.connected:
            # Publish to voice_navigator, and if it's a direct navigate also ensure Nav2 gets it
            self.ros_bridge.publish_voice_command(raw_text)
            if res.intent == 'navigate' and res.zone is not None:
                self.ros_bridge.publish_goal_pose(
                    res.zone.goal_x, res.zone.goal_y, res.zone.goal_yaw
                )
            msg += ' [Sent to ROS 2]'

        self.cmd_result_label.setText(msg)

    def _start_push_to_talk(self):
        """Lazily initialize `SpeechRecognizer` and start a `PushToTalkWorker` background thread."""
        if self._ptt_worker is not None and self._ptt_worker.isRunning():
            return

        if self.speech_recognizer is None:
            self.speech_recognizer = SpeechRecognizer(backend='auto')

        if not self.speech_recognizer.is_ready:
            QMessageBox.information(
                self,
                'Voice Recognition Setup Needed',
                install_instructions(),
            )
            return

        # Feed current area names and aliases to the recognizer to bias speech decoding.
        hints = []
        for z in self.zones:
            hints.append(z.name)
            hints.extend(z.aliases)
        self.speech_recognizer.set_vocabulary_hints(hints)

        self.mic_btn.setEnabled(False)
        self.mic_btn.setText('🎙 Listening...')
        self.cmd_result_label.setText(
            f'Listening ({self.speech_recognizer.active_backend}) — speak a destination now...'
        )

        self._ptt_worker = PushToTalkWorker(self.speech_recognizer, max_seconds=5.5)
        self._ptt_worker.finished_text.connect(self._on_ptt_finished)
        self._ptt_worker.failed.connect(self._on_ptt_failed)
        self._ptt_worker.start()

    def _on_ptt_finished(self, text: str):
        """Slot for `PushToTalkWorker.finished_text`: restore mic button and run transcribed text."""
        self.mic_btn.setEnabled(True)
        self.mic_btn.setText('🎤 Speak Command')
        if not text:
            self.cmd_result_label.setText('Did not hear any speech. Try speaking closer to the mic.')
            return
        self.cmd_edit.setText(text)
        self._handle_command_text(text)

    def _on_ptt_failed(self, err: str):
        """Slot for `PushToTalkWorker.failed`: restore mic button and display the error."""
        self.mic_btn.setEnabled(True)
        self.mic_btn.setText('🎤 Speak Command')
        self.cmd_result_label.setText(f'Microphone error: {err}')

    # --- Live pose polling & window lifecycle ---

    def _poll_ros_pose(self):
        """10 Hz `QTimer` slot: repaint the canvas only when the live robot TF pose changes."""
        if self.ros_bridge.connected and self.ros_bridge.robot_pose != self.canvas.robot_pose:
            self.canvas.robot_pose = self.ros_bridge.robot_pose
            self.canvas.update()

    def closeEvent(self, event):
        """Prompt to save unsaved zone edits and shut down the ROS 2 bridge cleanly on exit."""
        if self.zones_dirty:
            reply = QMessageBox.question(
                self,
                'Unsaved Changes',
                'You have unsaved area changes. Save before closing?',
                QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel,
            )
            if reply == QMessageBox.Save:
                if not self.save_current_zones():
                    event.ignore()
                    return
            elif reply == QMessageBox.Cancel:
                event.ignore()
                return
        self.ros_bridge.shutdown()
        event.accept()


# --- CLI Entrypoint ---


def main(args=None):
    """Parse CLI arguments (stripping ROS 2 `--ros-args`), create `QApplication`, and launch."""
    # Strip ROS 2 --ros-args when launched via `ros2 run` or `ros2 launch`
    raw_argv = list(sys.argv[1:])
    try:
        import rclpy.utilities
        raw_argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    except Exception:
        pass

    parser = argparse.ArgumentParser(
        description='Interactive Semantic Map Editor for Kerfus'
    )
    parser.add_argument(
        'map_yaml',
        nargs='?',
        default='',
        help='Optional path to ROS 2 map .yaml file',
    )
    parser.add_argument(
        '--zones',
        default='',
        help='Optional explicit path to .zones.yaml file',
    )
    parser.add_argument(
        '--no-ros',
        action='store_true',
        help='Disable live ROS 2 bridge (pure offline editor mode)',
    )
    # Forward unknown flags (e.g. `-platform offscreen`) straight to Qt's QApplication.
    parsed, qt_args = parser.parse_known_args(raw_argv)

    app = QApplication([sys.argv[0]] + qt_args)
    win = MapEditorWindow(
        initial_map_yaml=parsed.map_yaml,
        initial_zones_yaml=parsed.zones,
        enable_ros=not parsed.no_ros,
    )
    win.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
