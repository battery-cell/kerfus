#!/usr/bin/env python3
"""ROS 2 Voice & Semantic Area Navigator node for Kerfus.

Loads named map areas from a `.zones.yaml` file (created with `map_editor`),
visualizes them in RViz2 on `/kerfus/zones`, listens for spoken commands via
microphone (Vosk / faster-whisper / Whisper / SpeechRecognition) and on the
`/kerfus/voice_command` topic, and drives Kerfus via Nav2 `NavigateToPose`.

How this script works:
1. Inputs: Accepts natural-language commands from three sources — live microphone
   (`ContinuousMicListener`), the `/kerfus/voice_command` (`std_msgs/String`) topic,
   and an optional stdin CLI — and watches the `.zones.yaml` file on disk for edits.
2. Core Logic: Drains incoming commands on a ROS 2 timer thread, parses intents and
   target zones via `parse_voice_command`, and manages a FIFO route queue (`_route_queue`)
   for single- or multi-stop Nav2 `navigate_to_pose` goals (plus TF2 lookups for
   "where am I?" queries).
3. Outputs: Sends `NavigateToPose` action goals to Nav2, publishes JSON parse status
   to `/kerfus/voice_status`, sends pause/resume/stop/zone commands to
   `/kerfus/patrol_control`, publishes RViz2 `MarkerArray` visuals on `/kerfus/zones`,
   and speaks confirmations via `TextToSpeech`.

Usage:
  ros2 run kerfus_nav voice_navigator --ros-args \
    -p zones_file:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.zones.yaml
"""

from collections import deque
import json
import math
import os
import queue
import sys
import threading
from typing import List, Optional, Tuple

from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from kerfus_nav.map_zones import (
    MapZone,
    VoiceCommandResult,
    default_zones_path_for_map,
    find_zone_containing_point,
    load_zones,
    parse_voice_command,
)
from kerfus_nav.speech_engine import (
    ContinuousMicListener,
    SpeechRecognizer,
    TextToSpeech,
    install_instructions,
)


# --- Visualization Helpers ---

def _hex_to_rgb01(hex_color: str) -> Tuple[float, float, float]:
    """Convert a `#RRGGBB` hex string to normalized `(r, g, b)` floats in `[0.0, 1.0]`."""
    h = (hex_color or '#38bdf8').lstrip('#')
    if len(h) != 6:
        return 0.22, 0.74, 0.97
    try:
        return (
            int(h[0:2], 16) / 255.0,
            int(h[2:4], 16) / 255.0,
            int(h[4:6], 16) / 255.0,
        )
    except ValueError:
        return 0.22, 0.74, 0.97


# --- ROS 2 Voice Navigator Node ---

class VoiceNavigator(Node):
    """ROS 2 node that maps voice/text commands to semantic map zones and Nav2 goals."""

    def __init__(self):
        """Declare parameters, wire up ROS 2 interfaces, load zones, and start listeners."""
        super().__init__('voice_navigator')

        # Declare configurable parameters (zones/map path, STT backend, VAD, wake word, frames).
        self.declare_parameter('zones_file', '')
        self.declare_parameter('map_file', '')
        self.declare_parameter('voice_backend', 'auto')
        self.declare_parameter('vosk_model_path', '')
        self.declare_parameter('whisper_model', 'tiny.en')
        self.declare_parameter('language', 'en')
        self.declare_parameter('audio_device', '')
        self.declare_parameter('energy_threshold', 0.015)
        self.declare_parameter('silence_sec', 0.85)
        self.declare_parameter('wake_word', '')
        self.declare_parameter('min_confidence', 0.55)
        self.declare_parameter('enable_microphone', True)
        self.declare_parameter('enable_tts', True)
        self.declare_parameter('enable_cli', False)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')

        # Resolve the `.zones.yaml` path either directly or alongside the provided `.yaml` map.
        zones_param = str(self.get_parameter('zones_file').value).strip()
        map_param = str(self.get_parameter('map_file').value).strip()
        if zones_param:
            self.zones_path = os.path.abspath(os.path.expanduser(zones_param))
        elif map_param:
            self.zones_path = default_zones_path_for_map(
                os.path.abspath(os.path.expanduser(map_param))
            )
        else:
            self.zones_path = ''

        self.voice_backend = str(self.get_parameter('voice_backend').value)
        self.vosk_model_path = str(self.get_parameter('vosk_model_path').value)
        self.whisper_model = str(self.get_parameter('whisper_model').value)
        self.language = str(self.get_parameter('language').value)
        self.audio_device = str(self.get_parameter('audio_device').value)
        self.energy_threshold = float(self.get_parameter('energy_threshold').value)
        self.silence_sec = float(self.get_parameter('silence_sec').value)
        self.wake_word = str(self.get_parameter('wake_word').value).strip()
        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.enable_microphone = bool(self.get_parameter('enable_microphone').value)
        self.enable_tts = bool(self.get_parameter('enable_tts').value)
        self.enable_cli = bool(self.get_parameter('enable_cli').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.robot_frame = str(self.get_parameter('robot_frame').value)

        # ROS interfaces (topics, TF2 lookup buffer, and Nav2 action client)
        self.cmd_sub = self.create_subscription(
            String, '/kerfus/voice_command', self._topic_command_cb, 10
        )
        self.status_pub = self.create_publisher(String, '/kerfus/voice_status', 10)
        self.patrol_pub = self.create_publisher(String, '/kerfus/patrol_control', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/kerfus/zones', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Zone & navigation state
        self.zones: List[MapZone] = []
        self._zones_mtime: float = -1.0
        # Thread-safe inbox bridging mic/CLI worker threads into the ROS 2 executor thread.
        self._pending_commands: queue.Queue = queue.Queue()
        # FIFO queue of upcoming zones for multi-stop routes ("kitchen then office").
        self._route_queue: deque = deque()
        self._active_goal_handle = None
        self._active_zone: Optional[MapZone] = None

        # Speech recognition & TTS
        self.tts = TextToSpeech(enabled=self.enable_tts)
        self.recognizer: Optional[SpeechRecognizer] = None
        self.mic_listener: Optional[ContinuousMicListener] = None

        self._reload_zones_if_changed(force=True)
        self._init_speech()

        if self.enable_cli:
            threading.Thread(target=self._cli_input_loop, daemon=True).start()

        # Drain queued commands quickly (~6.7 Hz) and check for `.zones.yaml` edits every 2 s.
        self.cmd_timer = self.create_timer(0.15, self._process_pending_commands)
        self.reload_timer = self.create_timer(2.0, self._periodic_refresh)

        self.get_logger().info(
            f'VoiceNavigator ready | zones={len(self.zones)} | '
            f'mic_backend={self.recognizer.active_backend if self.recognizer else "disabled"} | '
            f'topic=/kerfus/voice_command'
        )

    # --- Speech & Live Zones Hot-Reload ---

    def _init_speech(self):
        """Initialize the STT backend and start continuous background microphone listening."""
        if not self.enable_microphone:
            self.get_logger().info('Microphone listening disabled (using /kerfus/voice_command topic).')
            return

        self.recognizer = SpeechRecognizer(
            backend=self.voice_backend,
            vosk_model_path=self.vosk_model_path,
            whisper_model=self.whisper_model,
            language=self.language,
            audio_device=self.audio_device,
            energy_threshold=self.energy_threshold,
            logger=lambda msg: self.get_logger().info(msg),
        )
        self._update_vocab_hints()

        if not self.recognizer.is_ready:
            self.get_logger().warn(install_instructions())
            return

        self.mic_listener = ContinuousMicListener(
            recognizer=self.recognizer,
            on_transcript=lambda text: self._pending_commands.put(('mic', text)),
            on_error=lambda err: self.get_logger().warn(f'[mic] {err}'),
            silence_sec=self.silence_sec,
            energy_threshold=self.energy_threshold,
        )
        if self.mic_listener.start():
            wake_note = f' (wake word: "{self.wake_word}")' if self.wake_word else ''
            self.get_logger().info(
                f'Microphone listening active via {self.recognizer.active_backend}{wake_note}.'
            )

    def _update_vocab_hints(self):
        """Refresh STT vocabulary prompts with current zone names, aliases, and key verbs."""
        if self.recognizer is None:
            return
        phrases = ['go to', 'drive to', 'stop', 'cancel', 'patrol', 'where are you']
        for z in self.zones:
            phrases.append(z.name)
            phrases.extend(z.aliases)
        self.recognizer.set_vocabulary_hints(phrases)

    def _reload_zones_if_changed(self, force: bool = False):
        """Hot-reload `.zones.yaml` whenever its modification timestamp changes on disk."""
        if not self.zones_path or not os.path.isfile(self.zones_path):
            if force and self.zones_path:
                self.get_logger().warn(
                    f'Zones file not found yet: {self.zones_path} '
                    '(create it with `ros2 run kerfus_nav map_editor` — will auto-load on save!).'
                )
            return

        try:
            mtime = os.path.getmtime(self.zones_path)
        except OSError:
            return

        # Skip parsing if the file has not been saved since our last load.
        if not force and mtime == self._zones_mtime:
            return

        try:
            loaded = load_zones(self.zones_path)
            self.zones = loaded
            self._zones_mtime = mtime
            self._update_vocab_hints()
            names = ', '.join(z.name for z in self.zones) or '(none)'
            self.get_logger().info(
                f'Loaded {len(self.zones)} semantic areas from {self.zones_path}: {names}'
            )
            self._publish_zone_markers()
        except Exception as exc:
            self.get_logger().error(f'Failed to reload zones from {self.zones_path}: {exc}')

    def _periodic_refresh(self):
        """Timer callback: hot-reload zones if modified and republish RViz2 markers for late joiners."""
        self._reload_zones_if_changed(force=False)
        if self.zones:
            self._publish_zone_markers()

    # --- Command Ingestion & Intent Dispatch ---

    def _topic_command_cb(self, msg: String):
        """Queue an incoming `/kerfus/voice_command` message for processing."""
        text = (msg.data or '').strip()
        if text:
            self._pending_commands.put(('topic', text))

    def _cli_input_loop(self):
        """Background thread reading typed commands from stdin when `enable_cli` is True."""
        self.get_logger().info('Interactive voice CLI active — type a command and press Enter.')
        while rclpy.ok():
            try:
                line = sys.stdin.readline()
                if not line:
                    break
                text = line.strip()
                if text:
                    self._pending_commands.put(('cli', text))
            except Exception:
                break

    def _process_pending_commands(self):
        """Drain the cross-thread command queue on the ROS 2 executor thread."""
        while True:
            try:
                source, raw_text = self._pending_commands.get_nowait()
            except queue.Empty:
                break
            # Topic & CLI commands bypass wake-word requirement so explicit programmatic calls always work.
            wake = self.wake_word if source == 'mic' else ''
            self._handle_command(source, raw_text, wake_word=wake)

    def _publish_status(self, payload: dict):
        """Publish a JSON-encoded status dictionary to `/kerfus/voice_status`."""
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def _send_patrol_control(self, cmd: str):
        """Publish a control command (`pause`, `resume`, `stop`, `patrol_zone:<id>`) to `/kerfus/patrol_control`."""
        msg = String()
        msg.data = cmd
        self.patrol_pub.publish(msg)

    def _handle_command(self, source: str, raw_text: str, wake_word: str = ''):
        """Parse a raw command string, publish status, and execute the resulting intent."""
        result: VoiceCommandResult = parse_voice_command(
            raw_text,
            self.zones,
            wake_word=wake_word,
            min_confidence=self.min_confidence,
        )
        self.get_logger().info(
            f'[{source}] "{raw_text}" -> intent={result.intent} '
            f'conf={result.confidence:.2f} ({result.message})'
        )
        self._publish_status({
            'source': source,
            'raw_text': raw_text,
            'intent': result.intent,
            'zone': result.zone.name if result.zone else '',
            'confidence': round(result.confidence, 3),
            'matched_on': result.matched_on,
            'message': result.message,
        })

        if result.intent == 'ignored':
            return

        if result.intent == 'stop':
            self._route_queue.clear()
            self._active_zone = None
            self._cancel_active_goal()
            self._send_patrol_control('stop')
            self.tts.speak('Stopping.')
            self._publish_zone_markers()
            return

        if result.intent == 'patrol_all':
            self._route_queue.clear()
            self._active_zone = None
            self._cancel_active_goal()
            self._send_patrol_control('resume')
            self.tts.speak('Starting patrol.')
            self._publish_zone_markers()
            return

        if result.intent == 'patrol_zone' and result.zone is not None:
            self._route_queue.clear()
            self._active_zone = result.zone
            self._cancel_active_goal()
            self._send_patrol_control(f'patrol_zone:{result.zone.id}')
            self.tts.speak(f'Patrolling {result.zone.name}.')
            self._publish_zone_markers()
            return

        if result.intent == 'where_am_i':
            self._report_current_location()
            return

        if result.intent == 'list_zones':
            if not self.zones:
                reply = 'No map areas are defined yet.'
            else:
                names = ', '.join(z.name for z in self.zones)
                reply = f'I can go to: {names}.'
            self.get_logger().info(reply)
            self.tts.speak(reply)
            return

        if result.intent in ('navigate', 'navigate_sequence') and result.zones_sequence:
            # Pause any background patrol node so it does not compete for Nav2 goals.
            self._send_patrol_control('pause')
            self._route_queue.clear()
            for z in result.zones_sequence:
                self._route_queue.append(z)
            if len(result.zones_sequence) == 1:
                self.tts.speak(f'Heading to {result.zones_sequence[0].name}.')
            else:
                seq_str = ', then '.join(z.name for z in result.zones_sequence)
                self.tts.speak(f'Heading to {seq_str}.')
            self._dispatch_next_route_stop()
            return

        # Unknown
        self.tts.speak('Sorry, I did not recognize that area.')

    # --- Nav2 Goal Queueing & Action Callbacks ---

    def _cancel_active_goal(self):
        """Request asynchronous cancellation of any currently executing Nav2 goal."""
        if self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._active_goal_handle = None

    def _dispatch_next_route_stop(self):
        """Pop the next queued `MapZone` and send its goal pose to Nav2 `navigate_to_pose`."""
        if not self._route_queue:
            self._active_zone = None
            self._publish_zone_markers()
            return

        if not self.nav_client.server_is_ready():
            self.get_logger().warn(
                'Nav2 navigate_to_pose action server is not ready yet — waiting...'
            )
            self.tts.speak('Navigation is not ready yet.')
            return

        zone: MapZone = self._route_queue.popleft()
        self._active_zone = zone
        self._publish_zone_markers()

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(zone.goal_x)
        goal.pose.pose.position.y = float(zone.goal_y)
        # Convert 2D heading angle (yaw around Z) into a planar quaternion (x=0, y=0).
        goal.pose.pose.orientation.z = math.sin(float(zone.goal_yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(zone.goal_yaw) / 2.0)

        self.get_logger().info(
            f'Navigating to "{zone.name}" at '
            f'({zone.goal_x:.2f}, {zone.goal_y:.2f}, yaw={math.degrees(zone.goal_yaw):.0f} deg)'
        )
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        """Handle Nav2 goal acceptance; on rejection, skip ahead to the next queued stop."""
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to dispatch navigation goal: {exc}')
            self._active_goal_handle = None
            return

        if not handle.accepted:
            name = self._active_zone.name if self._active_zone else 'target'
            self.get_logger().warn(f'Nav2 rejected goal for "{name}".')
            self.tts.speak(f'Could not plan a path to {name}.')
            self._active_goal_handle = None
            self._dispatch_next_route_stop()
            return

        self._active_goal_handle = handle
        handle.get_result_async().add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future):
        """Handle Nav2 goal completion and advance multi-stop routes unless explicitly canceled."""
        try:
            status = future.result().status
        except Exception:
            status = -1

        finished_zone = self._active_zone
        self._active_goal_handle = None

        # action_msgs/GoalStatus values: 4 = STATUS_SUCCEEDED, 5 = STATUS_CANCELED.
        if status == 4:  # SUCCEEDED
            name = finished_zone.name if finished_zone else 'destination'
            self.get_logger().info(f'Arrived at "{name}"!')
            self.tts.speak(f'Arrived at {name}.')
            self._dispatch_next_route_stop()
        elif status == 5:  # CANCELED
            # Do not advance the route queue when a goal was canceled by a new command or "stop".
            self.get_logger().info('Navigation goal canceled.')
        else:
            name = finished_zone.name if finished_zone else 'destination'
            self.get_logger().warn(f'Navigation to "{name}" ended with status {status}.')
            self.tts.speak(f'Could not reach {name}.')
            self._dispatch_next_route_stop()

    # --- Localization & RViz2 Visualization ---

    def _report_current_location(self):
        """Look up the robot pose via TF2 and announce its enclosing (or nearest) map zone."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, rclpy.time.Time()
            )
            rx = float(tf.transform.translation.x)
            ry = float(tf.transform.translation.y)
        except TransformException:
            msg = 'I do not know my current position on the map yet.'
            self.get_logger().warn(msg)
            self.tts.speak(msg)
            return

        zone = find_zone_containing_point(rx, ry, self.zones)
        if zone is not None:
            msg = f'I am currently in {zone.name}.'
        elif self.zones:
            nearest = min(
                self.zones,
                key=lambda z: math.hypot(z.goal_x - rx, z.goal_y - ry),
            )
            dist = math.hypot(nearest.goal_x - rx, nearest.goal_y - ry)
            msg = f'I am {dist:.1f} meters from {nearest.name}.'
        else:
            msg = f'I am at coordinates {rx:.1f}, {ry:.1f}.'
        self.get_logger().info(msg)
        self.tts.speak(msg)

    def _publish_zone_markers(self):
        """Publish RViz2 polygon outlines, goal arrows, and floating labels to `/kerfus/zones`."""
        ma = MarkerArray()
        # Start with DELETEALL so deleted or renamed zones do not leave ghost markers in RViz2.
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        now = self.get_clock().now().to_msg()
        active_id = self._active_zone.id if self._active_zone else ''

        for idx, z in enumerate(self.zones):
            is_active = z.id == active_id
            # Highlight the active destination in bright green; otherwise use the zone's saved color.
            r, g, b = (0.15, 1.0, 0.35) if is_active else _hex_to_rgb01(z.color)

            # 1. Polygon boundary outline (append first vertex again to close the loop)
            if len(z.polygon) >= 3:
                poly_m = Marker()
                poly_m.header.frame_id = self.map_frame
                poly_m.header.stamp = now
                poly_m.ns = 'zone_polygons'
                poly_m.id = idx * 3 + 1
                poly_m.type = Marker.LINE_STRIP
                poly_m.action = Marker.ADD
                poly_m.scale.x = 0.08 if is_active else 0.045
                poly_m.color.r, poly_m.color.g, poly_m.color.b, poly_m.color.a = r, g, b, 0.95
                for wx, wy in z.polygon:
                    poly_m.points.append(Point(x=float(wx), y=float(wy), z=0.05))
                wx0, wy0 = z.polygon[0]
                poly_m.points.append(Point(x=float(wx0), y=float(wy0), z=0.05))
                ma.markers.append(poly_m)

            # 2. Goal pose arrow
            arrow_m = Marker()
            arrow_m.header.frame_id = self.map_frame
            arrow_m.header.stamp = now
            arrow_m.ns = 'zone_goals'
            arrow_m.id = idx * 3 + 2
            arrow_m.type = Marker.ARROW
            arrow_m.action = Marker.ADD
            arrow_m.pose.position.x = float(z.goal_x)
            arrow_m.pose.position.y = float(z.goal_y)
            arrow_m.pose.position.z = 0.08
            arrow_m.pose.orientation.z = math.sin(float(z.goal_yaw) / 2.0)
            arrow_m.pose.orientation.w = math.cos(float(z.goal_yaw) / 2.0)
            arrow_m.scale.x = 0.45 if is_active else 0.32
            arrow_m.scale.y = 0.09 if is_active else 0.06
            arrow_m.scale.z = 0.09 if is_active else 0.06
            arrow_m.color.r, arrow_m.color.g, arrow_m.color.b, arrow_m.color.a = r, g, b, 0.95
            ma.markers.append(arrow_m)

            # 3. Floating 3D text label
            txt_m = Marker()
            txt_m.header.frame_id = self.map_frame
            txt_m.header.stamp = now
            txt_m.ns = 'zone_labels'
            txt_m.id = idx * 3 + 3
            txt_m.type = Marker.TEXT_VIEW_FACING
            txt_m.action = Marker.ADD
            txt_m.pose.position.x = float(z.goal_x)
            txt_m.pose.position.y = float(z.goal_y)
            txt_m.pose.position.z = 0.55 if is_active else 0.42
            txt_m.scale.z = 0.28 if is_active else 0.22
            txt_m.color.r, txt_m.color.g, txt_m.color.b, txt_m.color.a = (
                (0.4, 1.0, 0.55, 1.0) if is_active else (0.95, 0.97, 1.0, 0.95)
            )
            txt_m.text = f'★ {z.name}' if is_active else z.name
            ma.markers.append(txt_m)

        self.marker_pub.publish(ma)

    def destroy_node(self):
        """Stop the background microphone listener cleanly before shutting down the node."""
        if self.mic_listener is not None:
            self.mic_listener.stop()
        super().destroy_node()


# --- Entrypoint ---

def main(args=None):
    """Initialize rclpy, spin the `VoiceNavigator` node until interrupted, and clean up."""
    rclpy.init(args=args)
    node = VoiceNavigator()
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
