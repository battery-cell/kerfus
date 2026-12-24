#!/usr/bin/env python3
"""Tkinter Quick Start Wizard for Kerfus Navigation.

How this script works
---------------------
This script provides a self-contained Tkinter wizard (`KerfusQuickStartApp`)
that takes a user from selecting or creating a ROS 2 occupancy map all the way
to running autonomous navigation and sending semantic/voice commands:

  1. **Select or Create Map (`MapSelectFrame` / `CreateMapFrame`)**
     Scans a maps folder for valid ROS 2 `.yaml` + image pairs, loads any
     companion `.zones.yaml` files into `SavedMapInfo` records, and renders a
     scaled preview with translucent zone overlays. Users can also click
     "+ Create New Map" to launch SLAM mapping (`mapping.launch.py`), run
     autonomous frontier exploration or manual teleop, save the resulting map
     (`save_map`), and continue straight to defining areas.
  2. **Define / Edit Areas (`AreaEditorFrame`)**
     If the chosen map has no areas yet (or the user clicks "Edit Areas" in
     `ask_edit_existing_areas`), opens an interactive canvas editor to draw
     rectangle/polygon areas, place Nav2 goal poses + headings, edit voice
     aliases/descriptions, undo changes, and save `.zones.yaml`.
  3. **Configure & Start Navigation (`NavigationFrame`)**
     Builds the `ros2 launch kerfus_nav traverse.launch.py ...` command from UI
     controls, launches it in its own process session (`start_new_session=True`)
     for clean process-group shutdown, streams stdout/stderr into a thread-safe
     `queue.Queue` polled via `after()`, and offers one-click "Go to <area>"
     and custom voice/text command buttons.

UI layout & data flow
---------------------
`KerfusQuickStartApp` stacks all wizard `tk.Frame` screens inside one container
using `place(relwidth=1, relheight=1)` and raises the active screen with
`tkraise()`. A single `SavedMapInfo` object flows forward from Step 1 (or
Create Map) to Step 2 and Step 3, refreshing zones from disk after edits.

Usage:
  ./quick_start.py [--maps-dir DIR]
  ros2 run kerfus_nav quick_start [--maps-dir DIR]
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
import os
import queue
import re
import shlex
import signal
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import colorchooser, filedialog, messagebox, scrolledtext, ttk
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
import yaml

from PIL import Image, ImageDraw, ImageTk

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
        polygon_area,
        polygon_centroid,
        save_zones,
        slugify,
    )
except ImportError:
    # Support running directly (e.g. `python3 quick_start.py`) when `kerfus_nav`
    # is not installed on PYTHONPATH or ROS 2 has not been sourced yet.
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
        polygon_area,
        polygon_centroid,
        save_zones,
        slugify,
    )


# --- Theme & Visual Constants ---
# Shared dark-mode color palette used across all wizard screens and dialogs.

BG_DARK = '#1a1e26'
BG_PANEL = '#232833'
BG_INPUT = '#13161c'
BG_HOVER = '#2e3545'
BORDER = '#363e4f'
FG_TEXT = '#e2e8f0'
FG_MUTED = '#94a3b8'
ACCENT = '#0284c7'
ACCENT_LIGHT = '#38bdf8'
GREEN = '#15803d'
GREEN_LIGHT = '#4ade80'
RED = '#b91c1c'
RED_LIGHT = '#f87171'
AMBER = '#d97706'
AMBER_LIGHT = '#fbbf24'


# --- Repo Discovery, Map Metadata & Launch Command Helpers ---


def find_repo_root(start_dir: Optional[str] = None) -> str:
    """Locate the Kerfus project root (directory containing `maps/` or `ros2_ws/`)."""
    candidates = []
    if start_dir:
        candidates.append(os.path.abspath(start_dir))
    candidates.append(os.path.abspath(os.getcwd()))
    candidates.append(os.path.dirname(os.path.abspath(__file__)))

    # Walk up at most 7 parent directories from each starting point so the script
    # works whether launched from repo root, ros2_ws/install, or another folder.
    for base in candidates:
        cur = base
        for _ in range(7):
            if os.path.isdir(os.path.join(cur, 'maps')) or os.path.isdir(
                os.path.join(cur, 'ros2_ws')
            ):
                return cur
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    return os.path.abspath(os.getcwd())


def find_default_maps_dir(start_dir: Optional[str] = None) -> str:
    """Return the default `maps/` directory path."""
    root = find_repo_root(start_dir)
    maps_dir = os.path.join(root, 'maps')
    if os.path.isdir(maps_dir):
        return maps_dir
    return root


def find_default_ros_setup() -> str:
    """Detect an installed ROS 2 setup.bash (preferring Humble)."""
    for distro in ('humble', 'iron', 'jazzy', 'galactic', 'foxy'):
        path = f'/opt/ros/{distro}/setup.bash'
        if os.path.isfile(path):
            return path
    return '/opt/ros/humble/setup.bash'


def find_default_ws_setup(start_dir: Optional[str] = None) -> str:
    """Detect `<repo>/ros2_ws/install/setup.bash`."""
    root = find_repo_root(start_dir)
    return os.path.join(root, 'ros2_ws', 'install', 'setup.bash')


def find_default_cyd_bridge(start_dir: Optional[str] = None) -> str:
    """Locate `kerfus_cyd_bridge.py` in sibling `clever_waist_device/kerfus_hud` or repo."""
    root = find_repo_root(start_dir)
    parent = os.path.dirname(root)
    candidates = [
        os.path.join(parent, 'clever_waist_device', 'kerfus_hud', 'bridge', 'kerfus_cyd_bridge.py'),
        os.path.join(root, 'kerfus_hud', 'bridge', 'kerfus_cyd_bridge.py'),
        os.path.join(root, 'cyd_display', 'bridge', 'kerfus_cyd_bridge.py'),
    ]
    for path in candidates:
        if os.path.isfile(path):
            return path
    return candidates[0]


@dataclass
class SavedMapInfo:
    """Metadata about a saved ROS 2 occupancy map and any companion areas."""

    name: str
    yaml_path: str
    image_path: str
    zones_path: str
    has_zones_file: bool
    zones: List[MapZone] = field(default_factory=list)
    width: int = 0
    height: int = 0
    resolution: float = 0.05

    @property
    def zone_count(self) -> int:
        """Number of semantic areas loaded for this map."""
        return len(self.zones)

    @property
    def has_areas(self) -> bool:
        """True if at least one semantic area is defined on this map."""
        return len(self.zones) > 0

    @property
    def world_size_str(self) -> str:
        """Human-readable pixel and meter dimensions (e.g. `400×300 px (20.0×15.0 m)`)."""
        if self.width <= 0 or self.height <= 0:
            return 'unknown'
        wm = self.width * self.resolution
        hm = self.height * self.resolution
        return f'{self.width}×{self.height} px ({wm:.1f}×{hm:.1f} m)'


def inspect_map_yaml(yaml_path: str) -> Optional[SavedMapInfo]:
    """Validate a single `.yaml` file as a ROS 2 map and gather its metadata.

    Returns `None` for `.zones.yaml` files, malformed YAML, or maps whose
    referenced `.pgm`/`.png` image cannot be opened.
    """
    abs_yaml = os.path.abspath(os.path.expanduser(yaml_path))
    lower = os.path.basename(abs_yaml).lower()
    if lower.endswith('.zones.yaml') or lower.endswith('.zones.yml'):
        return None
    if not os.path.isfile(abs_yaml):
        return None

    try:
        with open(abs_yaml, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)
    except Exception:
        return None

    if not isinstance(meta, dict) or 'image' not in meta:
        return None

    image_rel = str(meta['image'])
    image_path = (
        image_rel
        if os.path.isabs(image_rel)
        else os.path.normpath(os.path.join(os.path.dirname(abs_yaml), image_rel))
    )
    if not os.path.isfile(image_path):
        return None

    width, height = 0, 0
    try:
        with Image.open(image_path) as img:
            width, height = img.size
    except Exception:
        return None

    resolution = float(meta.get('resolution', 0.05))
    zones_path = default_zones_path_for_map(abs_yaml)
    has_zones_file = os.path.isfile(zones_path)
    zones: List[MapZone] = []
    if has_zones_file:
        try:
            zones = load_zones(zones_path)
        except Exception:
            zones = []

    stem = os.path.splitext(os.path.basename(abs_yaml))[0]
    return SavedMapInfo(
        name=stem,
        yaml_path=abs_yaml,
        image_path=image_path,
        zones_path=zones_path,
        has_zones_file=has_zones_file,
        zones=zones,
        width=width,
        height=height,
        resolution=resolution,
    )


def discover_saved_maps(maps_dir: str) -> List[SavedMapInfo]:
    """Scan `maps_dir` for valid ROS 2 map `.yaml` files."""
    if not maps_dir or not os.path.isdir(maps_dir):
        return []
    found: List[SavedMapInfo] = []
    try:
        entries = sorted(os.listdir(maps_dir))
    except OSError:
        return []
    for fname in entries:
        low = fname.lower()
        if not (low.endswith('.yaml') or low.endswith('.yml')):
            continue
        if low.endswith('.zones.yaml') or low.endswith('.zones.yml'):
            continue
        info = inspect_map_yaml(os.path.join(maps_dir, fname))
        if info is not None:
            found.append(info)
    return found


WORLD_FILETYPES = [
    ('Gazebo World / 3D Map', '*.world *.sdf *.dae *.stl *.obj'),
    ('Gazebo World', '*.world *.sdf'),
    ('3D Mesh', '*.dae *.stl *.obj'),
    ('All Files', '*.*'),
]


def default_world_meta_path_for_map(map_yaml: str) -> str:
    """Return the companion `<map_stem>.world.json` path storing linked Gazebo world settings."""
    abs_yaml = os.path.abspath(os.path.expanduser(map_yaml))
    stem, _ = os.path.splitext(abs_yaml)
    return f'{stem}.world.json'


def load_map_world_meta(map_yaml: str) -> Dict[str, Any]:
    """Load linked Gazebo world & spawn pose for `map_yaml` (or return defaults)."""
    result: Dict[str, Any] = {'world': '', 'x_pose': 0.0, 'y_pose': 0.0, 'z_pose': 0.01}
    if not map_yaml:
        return result
    meta_path = default_world_meta_path_for_map(map_yaml)
    if os.path.isfile(meta_path):
        try:
            with open(meta_path, 'r', encoding='utf-8') as f:
                data = json.load(f) or {}
            world = str(data.get('world', '') or '').strip()
            if world and os.path.isfile(os.path.abspath(os.path.expanduser(world))):
                result['world'] = os.path.abspath(os.path.expanduser(world))
            for key, default_val in (('x_pose', 0.0), ('y_pose', 0.0), ('z_pose', 0.01)):
                try:
                    result[key] = float(data.get(key, default_val))
                except (TypeError, ValueError):
                    result[key] = default_val
            return result
        except Exception:
            pass
    # Fallback: auto-detect a sibling `<map_stem>.world` placed next to `<map_stem>.yaml`
    stem, _ = os.path.splitext(os.path.abspath(os.path.expanduser(map_yaml)))
    sibling_world = f'{stem}.world'
    if os.path.isfile(sibling_world):
        result['world'] = sibling_world
    return result


def save_map_world_meta(
    map_yaml: str,
    world: str,
    x_pose: float = 0.0,
    y_pose: float = 0.0,
    z_pose: float = 0.01,
) -> None:
    """Persist linked Gazebo world & spawn pose beside `map_yaml` (or clean up if default)."""
    if not map_yaml:
        return
    meta_path = default_world_meta_path_for_map(map_yaml)
    clean_world = os.path.abspath(os.path.expanduser(world.strip())) if world.strip() else ''
    is_default_pose = (
        abs(x_pose) <= 1e-6 and abs(y_pose) <= 1e-6 and abs(z_pose - 0.01) <= 1e-6
    )
    if not clean_world and is_default_pose:
        if os.path.isfile(meta_path):
            try:
                os.remove(meta_path)
            except OSError:
                pass
        return
    payload = {
        'world': clean_world,
        'x_pose': float(x_pose),
        'y_pose': float(y_pose),
        'z_pose': float(z_pose),
    }
    try:
        with open(meta_path, 'w', encoding='utf-8') as f:
            json.dump(payload, f, indent=2)
            f.write('\n')
    except OSError:
        pass


def _append_sim_world_and_pose_args(
    args: List[str],
    world: str,
    x_pose: float,
    y_pose: float,
    z_pose: float,
) -> None:
    """Append `world:=` and non-default spawn pose arguments for Gazebo launches."""
    world_path = (world or '').strip()
    if world_path:
        args.append(f'world:={os.path.abspath(os.path.expanduser(world_path))}')
    if abs(x_pose) > 1e-6:
        args.append(f'x_pose:={x_pose:.3f}')
    if abs(y_pose) > 1e-6:
        args.append(f'y_pose:={y_pose:.3f}')
    if abs(z_pose - 0.01) > 1e-6:
        args.append(f'z_pose:={z_pose:.3f}')


@dataclass
class NavigationOptions:
    """Configuration values passed to `ros2 launch kerfus_nav traverse.launch.py`."""

    use_sim: bool = True
    headless: bool = False
    rviz: bool = True
    use_lidar_odom: bool = True
    lidar_odom_freq: float = 10.0
    world: str = ''
    x_pose: float = 0.0
    y_pose: float = 0.0
    z_pose: float = 0.01
    auto_patrol: bool = True
    loop_patrol: bool = True
    waypoint_spacing_m: float = 1.6
    voice_control: bool = True
    voice_backend: str = 'auto'
    enable_microphone: bool = True
    enable_tts: bool = True
    wake_word: str = ''
    enable_cyd_hud: bool = True
    cyd_ip: str = ''
    cyd_camera_topic: str = '/camera/image_raw'
    cyd_bridge_script: str = field(default_factory=find_default_cyd_bridge)
    ros_setup: str = field(default_factory=find_default_ros_setup)
    ws_setup: str = field(default_factory=find_default_ws_setup)


def _bool_str(val: bool) -> str:
    """Format a Python boolean as the lowercase `'true'`/`'false'` ROS 2 launch string."""
    return 'true' if val else 'false'


def build_traverse_launch_args(
    map_yaml: str,
    zones_yaml: str = '',
    options: Optional[NavigationOptions] = None,
) -> List[str]:
    """Build the `ros2 launch kerfus_nav traverse.launch.py ...` argument list."""
    opts = options or NavigationOptions()
    args = [
        'ros2',
        'launch',
        'kerfus_nav',
        'traverse.launch.py',
        f'map:={os.path.abspath(map_yaml)}',
    ]
    if zones_yaml and os.path.isfile(zones_yaml):
        args.append(f'zones_file:={os.path.abspath(zones_yaml)}')

    args.extend([
        f'use_sim:={_bool_str(opts.use_sim)}',
        f'rviz:={_bool_str(opts.rviz)}',
        f'auto_patrol:={_bool_str(opts.auto_patrol)}',
        f'loop_patrol:={_bool_str(opts.loop_patrol)}',
        f'waypoint_spacing_m:={opts.waypoint_spacing_m:.2f}',
        f'voice_control:={_bool_str(opts.voice_control)}',
    ])

    if opts.use_sim:
        args.append(f'headless:={_bool_str(opts.headless)}')
        _append_sim_world_and_pose_args(
            args, opts.world, opts.x_pose, opts.y_pose, opts.z_pose
        )
    else:
        args.append(f'use_lidar_odom:={_bool_str(opts.use_lidar_odom)}')
        args.append(f'lidar_odom_freq:={opts.lidar_odom_freq:.1f}')

    if opts.voice_control:
        args.extend([
            f'voice_backend:={opts.voice_backend.strip() or "auto"}',
            f'enable_microphone:={_bool_str(opts.enable_microphone)}',
            f'enable_tts:={_bool_str(opts.enable_tts)}',
        ])
        if opts.wake_word.strip():
            args.append(f'wake_word:={opts.wake_word.strip()}')

    return args


def build_cyd_bridge_args(
    bridge_script: str,
    zones_yaml: str = '',
    options: Optional[NavigationOptions] = None,
) -> List[str]:
    """Build the command arguments to launch `kerfus_cyd_bridge.py` for the ESP32 CYD HUD."""
    opts = options or NavigationOptions()
    args = [sys.executable, os.path.abspath(bridge_script)]
    if zones_yaml and os.path.isfile(zones_yaml):
        args.extend(['--zones', os.path.abspath(zones_yaml)])
    if opts.cyd_ip.strip():
        args.extend(['--cyd-ip', opts.cyd_ip.strip()])
    cam_topic = opts.cyd_camera_topic.strip()
    if cam_topic:
        args.extend(['--camera-topic', cam_topic])
    return args


def build_ros_shell_command(
    cmd_args: Sequence[str],
    ros_setup: str = '',
    ws_setup: str = '',
) -> str:
    """Build a bash command string that sources ROS 2 / workspace setup then execs `cmd_args`."""
    parts: List[str] = []
    if ros_setup and os.path.isfile(ros_setup):
        parts.append(f'source {shlex.quote(ros_setup)}')
    if ws_setup and os.path.isfile(ws_setup):
        parts.append(f'source {shlex.quote(ws_setup)}')
    quoted_cmd = ' '.join(shlex.quote(a) for a in cmd_args)
    # `exec` replaces the bash process with `ros2` so signals reach it cleanly
    # without leaving an extra wrapper shell process behind.
    parts.append(f'exec {quoted_cmd}')
    return ' && '.join(parts)


@dataclass
class MappingOptions:
    """Configuration values passed to `ros2 launch kerfus_nav mapping.launch.py`."""

    use_sim: bool = True
    headless: bool = False
    rviz: bool = True
    use_lidar_odom: bool = True
    lidar_odom_freq: float = 10.0
    auto_explore: bool = True
    auto_save: bool = True
    world: str = ''
    x_pose: float = 0.0
    y_pose: float = 0.0
    z_pose: float = 0.01
    ros_setup: str = field(default_factory=find_default_ros_setup)
    ws_setup: str = field(default_factory=find_default_ws_setup)


def sanitize_map_name(name: str) -> str:
    """Normalize a user-entered map name into a safe filename stem (no extension)."""
    raw = (name or '').strip()
    for ext in ('.zones.yaml', '.zones.yml', '.yaml', '.yml', '.pgm', '.png'):
        if raw.lower().endswith(ext):
            raw = raw[: -len(ext)]
            break
    cleaned = re.sub(r'[^A-Za-z0-9_-]+', '_', raw)
    cleaned = re.sub(r'_+', '_', cleaned).strip('_-')
    return cleaned


def suggest_new_map_name(maps_dir: str, base_name: str = 'my_map') -> str:
    """Return an unused map name stem inside `maps_dir` (e.g. `my_map`, `my_map_2`, ...)."""
    stem = sanitize_map_name(base_name) or 'my_map'
    if not maps_dir or not os.path.isdir(maps_dir):
        return stem
    candidate = stem
    suffix = 2
    while os.path.exists(os.path.join(maps_dir, f'{candidate}.yaml')):
        candidate = f'{stem}_{suffix}'
        suffix += 1
    return candidate


def build_mapping_launch_args(
    save_map_prefix: str = '',
    options: Optional[MappingOptions] = None,
) -> List[str]:
    """Build the `ros2 launch kerfus_nav mapping.launch.py ...` argument list."""
    opts = options or MappingOptions()
    args = [
        'ros2',
        'launch',
        'kerfus_nav',
        'mapping.launch.py',
        f'use_sim:={_bool_str(opts.use_sim)}',
        f'rviz:={_bool_str(opts.rviz)}',
        f'auto_explore:={_bool_str(opts.auto_explore)}',
    ]

    if opts.use_sim:
        args.append(f'headless:={_bool_str(opts.headless)}')
        _append_sim_world_and_pose_args(
            args, opts.world, opts.x_pose, opts.y_pose, opts.z_pose
        )
    else:
        args.append(f'use_lidar_odom:={_bool_str(opts.use_lidar_odom)}')
        args.append(f'lidar_odom_freq:={opts.lidar_odom_freq:.1f}')

    prefix = save_map_prefix.strip()
    if opts.auto_explore and opts.auto_save and prefix:
        args.append(f'save_map_path:={os.path.abspath(os.path.expanduser(prefix))}')

    return args


def build_save_map_args(output_prefix: str) -> List[str]:
    """Build the `ros2 run kerfus_nav save_map <output_prefix>` argument list."""
    return [
        'ros2',
        'run',
        'kerfus_nav',
        'save_map',
        os.path.abspath(os.path.expanduser(output_prefix.strip())),
    ]


def terminate_process_group(proc: Optional[subprocess.Popen]):
    """Gracefully terminate a process group (SIGINT -> SIGTERM -> SIGKILL)."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    except Exception:
        proc.terminate()
    try:
        proc.wait(timeout=6.0)
        return
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=3.0)
        return
    except Exception:
        pass
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except Exception:
        pass


# --- PIL Map & Zone Image Rendering ---


def hex_to_rgba(hex_color: str, alpha: int = 85) -> Tuple[int, int, int, int]:
    """Convert `#rrggbb` (or 3-digit `#rgb`) to an `(r, g, b, alpha)` tuple."""
    h = (hex_color or '#38bdf8').lstrip('#')
    if len(h) == 3:
        h = ''.join(ch * 2 for ch in h)
    if len(h) != 6:
        return (56, 189, 248, alpha)
    try:
        return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16), alpha)
    except ValueError:
        return (56, 189, 248, alpha)


def render_map_with_zones_image(
    map_data: OccupancyMapData,
    zones: Sequence[MapZone],
    scale: float,
    selected_idx: int = -1,
) -> Image.Image:
    """Render an occupancy map scaled by `scale` with translucent colored zone fills.

    Tkinter's `Canvas.create_polygon` does not support true alpha blending (only
    coarse stipple masks), so translucent polygon fills are composited here with
    PIL (`Image.alpha_composite`) and crisp outlines/handles are drawn on top in
    the Tkinter canvas.
    """
    target_w = max(1, int(round(map_data.width * scale)))
    target_h = max(1, int(round(map_data.height * scale)))

    base = Image.fromarray(map_data.pixels, mode='L').convert('RGBA')
    # Use nearest-neighbor when zoomed in so individual occupancy grid cells stay
    # crisp; use bilinear when shrinking to avoid aliasing artifacts.
    resample = Image.NEAREST if scale >= 2.0 else Image.BILINEAR
    if (target_w, target_h) != (map_data.width, map_data.height):
        base = base.resize((target_w, target_h), resample=resample)

    if not zones:
        return base

    # Draw all translucent zone fills onto a transparent RGBA layer at the final
    # scaled resolution, then alpha-composite onto the occupancy map image.
    overlay = Image.new('RGBA', (target_w, target_h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay, 'RGBA')
    sx = target_w / max(1.0, float(map_data.width))
    sy = target_h / max(1.0, float(map_data.height))

    for idx, zone in enumerate(zones):
        if len(zone.polygon) < 3:
            continue
        pts = []
        for wx, wy in zone.polygon:
            px, py = map_data.world_to_pixel(wx, wy)
            pts.append((px * sx, py * sy))
        alpha = 115 if idx == selected_idx else 68
        draw.polygon(pts, fill=hex_to_rgba(zone.color, alpha))

    return Image.alpha_composite(base, overlay)


# --- Existing-Areas Prompt Dialog ---


def ask_edit_existing_areas(parent: tk.Misc, map_info: SavedMapInfo) -> str:
    """Ask the user whether to edit existing areas on `map_info`.

    Returns one of: `'edit'`, `'navigate'`, or `'cancel'`.
    """
    result = {'choice': 'cancel'}

    dlg = tk.Toplevel(parent)
    dlg.title('Areas Already Defined')
    dlg.configure(bg=BG_DARK)
    dlg.transient(parent.winfo_toplevel())
    dlg.resizable(False, False)

    outer = tk.Frame(dlg, bg=BG_DARK, padx=22, pady=18)
    outer.pack(fill=tk.BOTH, expand=True)

    tk.Label(
        outer,
        text=f'"{map_info.name}" already has {map_info.zone_count} defined area'
        f'{"s" if map_info.zone_count != 1 else ""}',
        bg=BG_DARK,
        fg=FG_TEXT,
        font=('TkDefaultFont', 12, 'bold'),
        anchor='w',
    ).pack(fill=tk.X)

    area_names = ', '.join(z.name for z in map_info.zones[:8])
    if len(map_info.zones) > 8:
        area_names += f', +{len(map_info.zones) - 8} more'

    tk.Label(
        outer,
        text=f'Existing areas: {area_names}',
        bg=BG_DARK,
        fg=ACCENT_LIGHT,
        wraplength=440,
        justify=tk.LEFT,
        anchor='w',
        pady=6,
    ).pack(fill=tk.X)

    tk.Label(
        outer,
        text='Would you like to edit these areas before starting navigation?',
        bg=BG_DARK,
        fg=FG_MUTED,
        anchor='w',
        pady=4,
    ).pack(fill=tk.X)

    btn_row = tk.Frame(outer, bg=BG_DARK, pady=12)
    btn_row.pack(fill=tk.X)

    def choose(val: str):
        result['choice'] = val
        dlg.destroy()

    edit_btn = tk.Button(
        btn_row,
        text='Edit Areas',
        command=lambda: choose('edit'),
        bg=ACCENT,
        fg='#ffffff',
        activebackground='#0369a1',
        activeforeground='#ffffff',
        relief=tk.FLAT,
        padx=14,
        pady=7,
        font=('TkDefaultFont', 10, 'bold'),
        cursor='hand2',
    )
    edit_btn.pack(side=tk.LEFT, padx=(0, 8))

    nav_btn = tk.Button(
        btn_row,
        text='Keep & Start Navigation →',
        command=lambda: choose('navigate'),
        bg=GREEN,
        fg='#ffffff',
        activebackground='#166534',
        activeforeground='#ffffff',
        relief=tk.FLAT,
        padx=14,
        pady=7,
        font=('TkDefaultFont', 10, 'bold'),
        cursor='hand2',
    )
    nav_btn.pack(side=tk.LEFT, padx=(0, 8))

    cancel_btn = tk.Button(
        btn_row,
        text='Cancel',
        command=lambda: choose('cancel'),
        bg=BG_PANEL,
        fg=FG_TEXT,
        activebackground=BG_HOVER,
        activeforeground=FG_TEXT,
        relief=tk.FLAT,
        padx=12,
        pady=7,
        cursor='hand2',
    )
    cancel_btn.pack(side=tk.RIGHT)

    dlg.bind('<Escape>', lambda _e: choose('cancel'))
    dlg.protocol('WM_DELETE_WINDOW', lambda: choose('cancel'))

    # Center on parent
    dlg.update_idletasks()
    top = parent.winfo_toplevel()
    pw, ph = top.winfo_width(), top.winfo_height()
    px, py = top.winfo_rootx(), top.winfo_rooty()
    dw, dh = dlg.winfo_reqwidth(), dlg.winfo_reqheight()
    x = max(0, px + (pw - dw) // 2)
    y = max(0, py + (ph - dh) // 2)
    dlg.geometry(f'+{x}+{y}')

    # Modal grab blocks input to the parent window until the user picks an option.
    dlg.grab_set()
    edit_btn.focus_set()
    dlg.wait_window()
    return result['choice']


# --- Step 1: Saved Map Selector (MapSelectFrame) ---


class MapSelectFrame(tk.Frame):
    """Step 1 screen: browse/list saved maps with live preview & area badges."""

    def __init__(
        self,
        parent: tk.Misc,
        maps_dir: str,
        on_continue: Callable[[SavedMapInfo], None],
        on_create_map: Optional[Callable[[str], None]] = None,
    ):
        """Initialize the map selector panel and scan `maps_dir`."""
        super().__init__(parent, bg=BG_DARK)
        self.maps_dir = maps_dir
        self.on_continue = on_continue
        self.on_create_map = on_create_map
        self.maps: List[SavedMapInfo] = []
        self.selected_map: Optional[SavedMapInfo] = None
        # Hold a reference to the active PhotoImage so Tkinter does not garbage-collect it.
        self._preview_photo: Optional[ImageTk.PhotoImage] = None
        self._loaded_preview_data: Optional[OccupancyMapData] = None

        self._build_ui()
        self.refresh_maps()

    def _build_ui(self):
        """Build the map banner, option cards, command preview, start/stop bar, quick bar, and log."""
        """Construct the folder bar, saved-maps table, details box, and preview canvas."""
        # Top directory bar
        top_bar = tk.Frame(self, bg=BG_PANEL, padx=12, pady=8)
        top_bar.pack(fill=tk.X, padx=14, pady=(10, 8))

        tk.Label(top_bar, text='Maps Folder:', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT)
        self.dir_var = tk.StringVar(value=self.maps_dir)
        dir_entry = tk.Entry(
            top_bar,
            textvariable=self.dir_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            highlightcolor=ACCENT_LIGHT,
        )
        dir_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=8, ipady=3)
        dir_entry.bind('<Return>', lambda _e: self._set_maps_dir(self.dir_var.get()))

        self._make_btn(top_bar, 'Folder…', self._browse_folder).pack(side=tk.LEFT, padx=3)
        self._make_btn(top_bar, 'Open Map File…', self._browse_single_map).pack(
            side=tk.LEFT, padx=3
        )
        self._make_btn(top_bar, '↻ Refresh', self.refresh_maps).pack(side=tk.LEFT, padx=(3, 0))

        # Main split pane
        body = tk.Frame(self, bg=BG_DARK)
        body.pack(fill=tk.BOTH, expand=True, padx=14, pady=4)
        body.columnconfigure(0, weight=5)
        body.columnconfigure(1, weight=7)
        body.rowconfigure(0, weight=1)

        # Left column: Saved maps table + metadata summary
        left = tk.Frame(body, bg=BG_PANEL, padx=10, pady=10)
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 8))

        tk.Label(
            left,
            text='Saved Maps',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 11, 'bold'),
            anchor='w',
        ).pack(fill=tk.X, pady=(0, 6))

        tree_frame = tk.Frame(left, bg=BG_INPUT)
        tree_frame.pack(fill=tk.BOTH, expand=True)

        self.tree = ttk.Treeview(
            tree_frame,
            columns=('name', 'areas', 'size'),
            show='headings',
            selectmode='browse',
            style='Kerfus.Treeview',
        )
        self.tree.heading('name', text='Map Name')
        self.tree.heading('areas', text='Defined Areas')
        self.tree.heading('size', text='Dimensions')
        self.tree.column('name', width=155, anchor='w')
        self.tree.column('areas', width=105, anchor='center')
        self.tree.column('size', width=140, anchor='e')

        sb = ttk.Scrollbar(tree_frame, orient=tk.VERTICAL, command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.tree.bind('<<TreeviewSelect>>', self._on_tree_select)
        self.tree.bind('<Double-1>', lambda _e: self._continue_clicked())

        # Details box
        self.details_label = tk.Label(
            left,
            text='Select a saved map from the list above.',
            bg=BG_INPUT,
            fg=FG_MUTED,
            justify=tk.LEFT,
            anchor='nw',
            wraplength=390,
            padx=10,
            pady=8,
            height=5,
        )
        self.details_label.pack(fill=tk.X, pady=(8, 0))

        # Right column: Live map preview
        right = tk.Frame(body, bg=BG_PANEL, padx=10, pady=10)
        right.grid(row=0, column=1, sticky='nsew')

        self.preview_title = tk.Label(
            right,
            text='Map Preview',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 11, 'bold'),
            anchor='w',
        )
        self.preview_title.pack(fill=tk.X, pady=(0, 6))

        self.preview_canvas = tk.Canvas(
            right,
            bg=BG_INPUT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.preview_canvas.pack(fill=tk.BOTH, expand=True)
        self.preview_canvas.bind('<Configure>', lambda _e: self._render_preview())

        # Bottom action bar
        bottom = tk.Frame(self, bg=BG_DARK, pady=10)
        bottom.pack(fill=tk.X, padx=14)

        self.create_map_btn = tk.Button(
            bottom,
            text='+ Create New Map',
            command=self._create_map_clicked,
            bg=GREEN,
            fg='#ffffff',
            activebackground='#166534',
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=14,
            pady=8,
            font=('TkDefaultFont', 10, 'bold'),
            cursor='hand2',
        )
        self.create_map_btn.pack(side=tk.LEFT, padx=(0, 12))

        self.hint_label = tk.Label(
            bottom,
            text='Choose a saved map or create a new one with SLAM.',
            bg=BG_DARK,
            fg=FG_MUTED,
            anchor='w',
        )
        self.hint_label.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.continue_btn = tk.Button(
            bottom,
            text='Continue →',
            command=self._continue_clicked,
            bg=ACCENT,
            fg='#ffffff',
            activebackground='#0369a1',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=18,
            pady=8,
            font=('TkDefaultFont', 10, 'bold'),
            cursor='hand2',
            state=tk.DISABLED,
        )
        self.continue_btn.pack(side=tk.RIGHT)

    def _make_btn(self, parent: tk.Misc, text: str, cmd: Callable[[], None]) -> tk.Button:
        """Create a uniformly styled secondary toolbar button."""
        return tk.Button(
            parent,
            text=text,
            command=cmd,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=10,
            pady=4,
            cursor='hand2',
        )

    def _set_maps_dir(self, path: str):
        """Validate a folder path and rescan it for saved ROS 2 maps."""
        path = os.path.abspath(os.path.expanduser(path.strip()))
        if os.path.isdir(path):
            self.maps_dir = path
            self.dir_var.set(path)
            self.refresh_maps()
        else:
            messagebox.showwarning('Folder Not Found', f'Directory does not exist:\n{path}')

    def _browse_folder(self):
        """Prompt the user to pick a directory containing saved maps."""
        chosen = filedialog.askdirectory(
            parent=self,
            initialdir=self.maps_dir if os.path.isdir(self.maps_dir) else os.getcwd(),
            title='Select Saved Maps Directory',
        )
        if chosen:
            self._set_maps_dir(chosen)

    def _browse_single_map(self):
        """Prompt for a single map `.yaml` file, switch to its folder, and select it."""
        chosen = filedialog.askopenfilename(
            parent=self,
            initialdir=self.maps_dir if os.path.isdir(self.maps_dir) else os.getcwd(),
            title='Open ROS 2 Map YAML',
            filetypes=[('ROS 2 Map YAML', '*.yaml *.yml'), ('All Files', '*.*')],
        )
        if not chosen:
            return
        info = inspect_map_yaml(chosen)
        if info is None:
            messagebox.showerror(
                'Invalid Map',
                'Selected file is not a valid ROS 2 map YAML (or its referenced image is missing).',
            )
            return
        # Switch folder to the chosen file's folder and select it
        self.maps_dir = os.path.dirname(info.yaml_path)
        self.dir_var.set(self.maps_dir)
        self.refresh_maps(select_yaml=info.yaml_path)

    def refresh_maps(self, select_yaml: Optional[str] = None):
        """Rescan `self.maps_dir`, repopulate the table, and restore selection if possible."""
        prev_yaml = select_yaml or (self.selected_map.yaml_path if self.selected_map else None)
        self.maps = discover_saved_maps(self.maps_dir)
        self.tree.delete(*self.tree.get_children())

        selected_iid = None
        for idx, info in enumerate(self.maps):
            iid = str(idx)
            area_text = (
                f'{info.zone_count} area{"s" if info.zone_count != 1 else ""}'
                if info.has_areas
                else 'None yet'
            )
            self.tree.insert('', tk.END, iid=iid, values=(info.name, area_text, info.world_size_str))
            if prev_yaml and os.path.abspath(info.yaml_path) == os.path.abspath(prev_yaml):
                selected_iid = iid

        if not self.maps:
            self.selected_map = None
            self._loaded_preview_data = None
            self.continue_btn.configure(state=tk.DISABLED)
            self.details_label.configure(
                text=f'No saved ROS 2 maps found in:\n{self.maps_dir}\n\n'
                'Click "+ Create New Map" to build a map with SLAM, or "Folder…" / '
                '"Open Map File…" to locate an existing map.'
            )
            self.preview_canvas.delete('all')
            return

        target_iid = selected_iid if selected_iid is not None else '0'
        self.tree.selection_set(target_iid)
        self.tree.focus(target_iid)
        self._on_tree_select()

    def _on_tree_select(self, _event=None):
        """Load metadata and map pixels for the newly selected table row."""
        sel = self.tree.selection()
        if not sel:
            self.selected_map = None
            self.continue_btn.configure(state=tk.DISABLED)
            return
        idx = int(sel[0])
        if idx < 0 or idx >= len(self.maps):
            return
        info = self.maps[idx]
        self.selected_map = info
        self.continue_btn.configure(state=tk.NORMAL)

        if info.has_areas:
            names = ', '.join(z.name for z in info.zones)
            area_line = f'Areas ({info.zone_count}): {names}'
            self.hint_label.configure(
                text=f'"{info.name}" already has {info.zone_count} area(s) — you will be asked whether to edit them.'
            )
        else:
            area_line = 'Areas: none defined yet (you will be taken to the area editor).'
            self.hint_label.configure(
                text=f'"{info.name}" has no areas yet — click Continue to define areas on this map.'
            )

        self.details_label.configure(
            text=(
                f'File: {info.yaml_path}\n'
                f'Resolution: {info.resolution:.3f} m/px   ·   Size: {info.world_size_str}\n'
                f'{area_line}'
            ),
            fg=FG_TEXT,
        )
        self.preview_title.configure(text=f'Map Preview — {info.name}')

        try:
            self._loaded_preview_data = load_ros_map(info.yaml_path)
        except Exception as exc:
            self._loaded_preview_data = None
            self.preview_canvas.delete('all')
            self.preview_canvas.create_text(
                20, 20, anchor='nw', text=f'Failed to load map preview:\n{exc}', fill=RED_LIGHT
            )
            return

        self._render_preview()

    def _render_preview(self):
        """Fit the selected occupancy map and its zone overlays inside the preview canvas."""
        self.preview_canvas.delete('all')
        if self._loaded_preview_data is None or self.selected_map is None:
            return
        cw = max(1, self.preview_canvas.winfo_width())
        ch = max(1, self.preview_canvas.winfo_height())
        if cw < 20 or ch < 20:
            return

        m = self._loaded_preview_data
        margin = 16
        scale = min((cw - 2 * margin) / max(1, m.width), (ch - 2 * margin) / max(1, m.height))
        scale = max(0.2, min(scale, 8.0))

        img = render_map_with_zones_image(m, self.selected_map.zones, scale)
        # Keep the PhotoImage reference alive on `self` so Tk retains the rendered bitmap.
        self._preview_photo = ImageTk.PhotoImage(img)

        ox = (cw - img.width) / 2.0
        oy = (ch - img.height) / 2.0
        self.preview_canvas.create_image(ox, oy, anchor='nw', image=self._preview_photo)

        # Draw crisp vector zone outlines, goal markers, and shadowed labels on top of the bitmap.
        sx = img.width / max(1.0, float(m.width))
        sy = img.height / max(1.0, float(m.height))
        for zone in self.selected_map.zones:
            if len(zone.polygon) >= 3:
                flat: List[float] = []
                for wx, wy in zone.polygon:
                    px, py = m.world_to_pixel(wx, wy)
                    flat.extend([ox + px * sx, oy + py * sy])
                self.preview_canvas.create_polygon(
                    flat, fill='', outline=zone.color, width=2
                )
            gpx, gpy = m.world_to_pixel(zone.goal_x, zone.goal_y)
            gx, gy = ox + gpx * sx, oy + gpy * sy
            self.preview_canvas.create_oval(
                gx - 4, gy - 4, gx + 4, gy + 4, fill=zone.color, outline='#ffffff', width=1
            )
            cx, cy = polygon_centroid(zone.polygon) if zone.polygon else (zone.goal_x, zone.goal_y)
            lpx, lpy = m.world_to_pixel(cx, cy)
            lx, ly = ox + lpx * sx, oy + lpy * sy
            self.preview_canvas.create_text(
                lx + 1, ly + 1, text=zone.name, fill='#000000', font=('TkDefaultFont', 9, 'bold')
            )
            self.preview_canvas.create_text(
                lx, ly, text=zone.name, fill='#ffffff', font=('TkDefaultFont', 9, 'bold')
            )

    def _continue_clicked(self):
        """Advance the wizard with the currently selected map."""
        if self.selected_map is not None:
            self.on_continue(self.selected_map)

    def _create_map_clicked(self):
        """Open the SLAM Create New Map workflow targeting the current maps directory."""
        if self.on_create_map is not None:
            self.on_create_map(self.maps_dir)


# --- Create New Map (SLAM) Screen (CreateMapFrame) ---


class CreateMapFrame(tk.Frame):
    """SLAM map-creation screen: configure and run `mapping.launch.py` and `save_map`."""

    def __init__(
        self,
        parent: tk.Misc,
        maps_dir: str,
        on_back: Callable[[Optional[str]], None],
        on_map_created: Callable[[SavedMapInfo], None],
    ):
        """Initialize SLAM mapping controls, live command preview, save button, and log console."""
        super().__init__(parent, bg=BG_DARK)
        self.on_back = on_back
        self.on_map_created = on_map_created

        self.process: Optional[subprocess.Popen] = None
        self._saving: bool = False
        self._log_queue: 'queue.Queue[str]' = queue.Queue()
        self._poll_job: Optional[str] = None

        self.saved_map_info: Optional[SavedMapInfo] = None
        self._saved_yaml_in_session: Optional[str] = None
        self._active_auto_save_prefix: str = ''
        self._save_baseline_mtime: float = 0.0

        self._init_vars(maps_dir)
        self._build_ui()
        self._update_controls_and_preview()

    def _init_vars(self, maps_dir: str):
        """Create Tkinter variables for SLAM mapping flags and bind live preview updates."""
        initial_dir = os.path.abspath(maps_dir) if maps_dir else find_default_maps_dir()
        self.output_dir_var = tk.StringVar(value=initial_dir)
        self.map_name_var = tk.StringVar(value=suggest_new_map_name(initial_dir))
        self.use_sim_var = tk.BooleanVar(value=True)
        self.headless_var = tk.BooleanVar(value=False)
        self.rviz_var = tk.BooleanVar(value=True)
        self.use_lidar_odom_var = tk.BooleanVar(value=True)
        self.lidar_odom_freq_var = tk.StringVar(value='10.0')
        self.auto_explore_var = tk.BooleanVar(value=True)
        self.auto_save_var = tk.BooleanVar(value=True)
        self.world_var = tk.StringVar(value='')
        self.x_pose_var = tk.StringVar(value='0.0')
        self.y_pose_var = tk.StringVar(value='0.0')
        self.z_pose_var = tk.StringVar(value='0.01')
        self.ros_setup_var = tk.StringVar(value=find_default_ros_setup())
        self.ws_setup_var = tk.StringVar(value=find_default_ws_setup())
        self.cmd_preview_var = tk.StringVar(value='')

        for var in (
            self.output_dir_var,
            self.map_name_var,
            self.use_sim_var,
            self.headless_var,
            self.rviz_var,
            self.use_lidar_odom_var,
            self.lidar_odom_freq_var,
            self.auto_explore_var,
            self.auto_save_var,
            self.world_var,
            self.x_pose_var,
            self.y_pose_var,
            self.z_pose_var,
            self.ros_setup_var,
            self.ws_setup_var,
        ):
            var.trace_add('write', lambda *_: self._update_controls_and_preview())

    def _build_ui(self):
        """Build the header banner, SLAM option cards, command preview, controls, and log console."""
        # Top banner
        banner = tk.Frame(self, bg=BG_PANEL, padx=12, pady=10)
        banner.pack(fill=tk.X, padx=14, pady=(10, 8))

        info_col = tk.Frame(banner, bg=BG_PANEL)
        info_col.pack(side=tk.LEFT, fill=tk.X, expand=True)

        tk.Label(
            info_col,
            text='Create New Map (SLAM)',
            bg=BG_PANEL,
            fg=FG_TEXT,
            font=('TkDefaultFont', 11, 'bold'),
            anchor='w',
        ).pack(fill=tk.X)

        tk.Label(
            info_col,
            text='Launch slam_toolbox + Nav2 to explore and save a new .yaml + .pgm occupancy map.',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            anchor='w',
            font=('TkDefaultFont', 9),
        ).pack(fill=tk.X)

        tk.Button(
            banner,
            text='← Back to Maps',
            command=self._back_clicked,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=12,
            pady=5,
            cursor='hand2',
        ).pack(side=tk.RIGHT)

        # Options grid (2 columns)
        opts_row = tk.Frame(self, bg=BG_DARK)
        opts_row.pack(fill=tk.X, padx=14, pady=(0, 6))
        opts_row.columnconfigure(0, weight=1)
        opts_row.columnconfigure(1, weight=1)

        # Left card: Environment & Platform
        env_card = tk.LabelFrame(
            opts_row,
            text=' Environment & Platform ',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 9, 'bold'),
            padx=10,
            pady=8,
            relief=tk.GROOVE,
            bd=1,
        )
        env_card.grid(row=0, column=0, sticky='nsew', padx=(0, 6))

        mode_row = tk.Frame(env_card, bg=BG_PANEL)
        mode_row.pack(fill=tk.X, pady=(0, 6))
        for text, val in [('Simulation (Gazebo)', True), ('Real Hardware (RPi4)', False)]:
            tk.Radiobutton(
                mode_row,
                text=text,
                variable=self.use_sim_var,
                value=val,
                bg=BG_PANEL,
                fg=FG_TEXT,
                selectcolor=BG_INPUT,
                activebackground=BG_PANEL,
                activeforeground=FG_TEXT,
                cursor='hand2',
            ).pack(side=tk.LEFT, padx=(0, 14))

        self.rviz_cb = self._make_check(env_card, 'Launch RViz2 visualization', self.rviz_var)
        self.rviz_cb.pack(anchor='w', pady=1)

        self.headless_cb = self._make_check(
            env_card, 'Headless Gazebo (gzserver only, no GUI)', self.headless_var
        )
        self.headless_cb.pack(anchor='w', pady=1)

        hw_row = tk.Frame(env_card, bg=BG_PANEL)
        hw_row.pack(fill=tk.X, pady=(4, 4))
        self.lidar_odom_cb = self._make_check(
            hw_row, 'LiDAR Odometry (rf2o)', self.use_lidar_odom_var
        )
        self.lidar_odom_cb.pack(side=tk.LEFT)
        tk.Label(hw_row, text='Freq (Hz):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(10, 4)
        )
        self.lidar_freq_entry = tk.Entry(
            hw_row,
            textvariable=self.lidar_odom_freq_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.lidar_freq_entry.pack(side=tk.LEFT, ipady=1)

        world_row = tk.Frame(env_card, bg=BG_PANEL)
        world_row.pack(fill=tk.X, pady=(2, 0))
        tk.Label(world_row, text='World (blank=default):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        self.world_entry = tk.Entry(
            world_row,
            textvariable=self.world_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.world_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=1)
        self.world_browse_btn = tk.Button(
            world_row,
            text='Browse…',
            command=self._browse_world,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            cursor='hand2',
        )
        self.world_browse_btn.pack(side=tk.LEFT, padx=(6, 0))

        spawn_row = tk.Frame(env_card, bg=BG_PANEL)
        spawn_row.pack(fill=tk.X, pady=(4, 0))
        tk.Label(spawn_row, text='Spawn X/Y/Z (m):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        self.x_pose_entry = tk.Entry(
            spawn_row,
            textvariable=self.x_pose_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.x_pose_entry.pack(side=tk.LEFT, padx=(0, 4), ipady=1)
        self.y_pose_entry = tk.Entry(
            spawn_row,
            textvariable=self.y_pose_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.y_pose_entry.pack(side=tk.LEFT, padx=(0, 4), ipady=1)
        self.z_pose_entry = tk.Entry(
            spawn_row,
            textvariable=self.z_pose_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.z_pose_entry.pack(side=tk.LEFT, ipady=1)

        # Right card: Map Output & Exploration Mode
        out_card = tk.LabelFrame(
            opts_row,
            text=' Map Output & Exploration ',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 9, 'bold'),
            padx=10,
            pady=8,
            relief=tk.GROOVE,
            bd=1,
        )
        out_card.grid(row=0, column=1, sticky='nsew', padx=(6, 0))

        name_row = tk.Frame(out_card, bg=BG_PANEL)
        name_row.pack(fill=tk.X, pady=(0, 4))
        tk.Label(name_row, text='Map Name:', bg=BG_PANEL, fg=FG_MUTED, width=11, anchor='w').pack(
            side=tk.LEFT
        )
        self.map_name_entry = tk.Entry(
            name_row,
            textvariable=self.map_name_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            highlightcolor=ACCENT_LIGHT,
        )
        self.map_name_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2)

        dir_row = tk.Frame(out_card, bg=BG_PANEL)
        dir_row.pack(fill=tk.X, pady=(0, 4))
        tk.Label(dir_row, text='Save Folder:', bg=BG_PANEL, fg=FG_MUTED, width=11, anchor='w').pack(
            side=tk.LEFT
        )
        self.output_dir_entry = tk.Entry(
            dir_row,
            textvariable=self.output_dir_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.output_dir_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2)
        tk.Button(
            dir_row,
            text='Folder…',
            command=self._browse_output_dir,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            cursor='hand2',
        ).pack(side=tk.LEFT, padx=(6, 0))

        self.output_preview_lbl = tk.Label(
            out_card,
            text='',
            bg=BG_PANEL,
            fg=FG_MUTED,
            anchor='w',
            font=('TkDefaultFont', 8),
        )
        self.output_preview_lbl.pack(fill=tk.X, pady=(0, 4))

        self.auto_explore_cb = self._make_check(
            out_card, 'Autonomous Exploration (frontier_explorer)', self.auto_explore_var
        )
        self.auto_explore_cb.pack(anchor='w', pady=1)

        self.auto_save_cb = self._make_check(
            out_card, 'Auto-save map when exploration completes', self.auto_save_var
        )
        self.auto_save_cb.pack(anchor='w', pady=1)

        self.manual_tip_lbl = tk.Label(
            out_card,
            text='',
            bg=BG_PANEL,
            fg=FG_MUTED,
            anchor='w',
            justify=tk.LEFT,
            font=('TkDefaultFont', 8),
        )
        self.manual_tip_lbl.pack(fill=tk.X, pady=(3, 0))

        # ROS 2 setup & command preview bar
        cmd_box = tk.Frame(self, bg=BG_PANEL, padx=10, pady=6)
        cmd_box.pack(fill=tk.X, padx=14, pady=(0, 6))

        ros_row = tk.Frame(cmd_box, bg=BG_PANEL)
        ros_row.pack(fill=tk.X, pady=(0, 4))
        tk.Label(ros_row, text='ROS Setup:', bg=BG_PANEL, fg=FG_MUTED, width=10, anchor='w').pack(
            side=tk.LEFT
        )
        tk.Entry(
            ros_row,
            textvariable=self.ros_setup_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 10), ipady=1)
        tk.Label(ros_row, text='WS Setup:', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT, padx=(0, 4))
        tk.Entry(
            ros_row,
            textvariable=self.ws_setup_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=1)

        preview_row = tk.Frame(cmd_box, bg=BG_PANEL)
        preview_row.pack(fill=tk.X)
        tk.Label(preview_row, text='Command:', bg=BG_PANEL, fg=FG_MUTED, width=10, anchor='w').pack(
            side=tk.LEFT
        )
        tk.Entry(
            preview_row,
            textvariable=self.cmd_preview_var,
            state='readonly',
            readonlybackground=BG_INPUT,
            fg='#93c5fd',
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            font=('TkFixedFont', 9),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2)
        tk.Button(
            preview_row,
            text='Copy',
            command=self._copy_command,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            cursor='hand2',
        ).pack(side=tk.LEFT, padx=(6, 0))

        # Start / Save / Stop bar
        ctrl_bar = tk.Frame(self, bg=BG_DARK, pady=4)
        ctrl_bar.pack(fill=tk.X, padx=14)

        self.start_btn = tk.Button(
            ctrl_bar,
            text='▶  Start Mapping',
            command=self.start_mapping,
            bg=GREEN,
            fg='#ffffff',
            activebackground='#166534',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=18,
            pady=9,
            font=('TkDefaultFont', 11, 'bold'),
            cursor='hand2',
        )
        self.start_btn.pack(side=tk.LEFT, padx=(0, 8))

        self.save_now_btn = tk.Button(
            ctrl_bar,
            text='Save Map Now',
            command=self.save_map_now,
            bg=ACCENT,
            fg='#ffffff',
            activebackground='#0369a1',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=14,
            pady=9,
            font=('TkDefaultFont', 10, 'bold'),
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.save_now_btn.pack(side=tk.LEFT, padx=(0, 8))

        self.stop_btn = tk.Button(
            ctrl_bar,
            text='■  Stop Mapping',
            command=self.stop_mapping,
            bg=RED,
            fg='#ffffff',
            activebackground='#991b1b',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=14,
            pady=9,
            font=('TkDefaultFont', 10, 'bold'),
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.stop_btn.pack(side=tk.LEFT, padx=(0, 12))

        self.status_badge = tk.Label(
            ctrl_bar,
            text='● Idle — ready to map',
            bg=BG_DARK,
            fg=FG_MUTED,
            font=('TkDefaultFont', 10, 'bold'),
        )
        self.status_badge.pack(side=tk.LEFT)

        tk.Button(
            ctrl_bar,
            text='Clear Log',
            command=self._clear_log,
            bg=BG_PANEL,
            fg=FG_MUTED,
            activebackground=BG_HOVER,
            activeforeground=FG_TEXT,
            relief=tk.FLAT,
            padx=10,
            pady=5,
            cursor='hand2',
        ).pack(side=tk.RIGHT)

        # Live log console
        self.log_text = scrolledtext.ScrolledText(
            self,
            bg=BG_INPUT,
            fg='#cbd5e1',
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            font=('TkFixedFont', 9),
            height=12,
            state=tk.DISABLED,
        )
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=14, pady=(4, 6))

        # Bottom bar: continue with saved map
        bottom = tk.Frame(self, bg=BG_DARK, pady=8)
        bottom.pack(fill=tk.X, padx=14)

        self.bottom_hint = tk.Label(
            bottom,
            text='Start SLAM mapping, then click "Save Map Now" (or wait for auto-save) to use your new map.',
            bg=BG_DARK,
            fg=FG_MUTED,
            anchor='w',
        )
        self.bottom_hint.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.use_map_btn = tk.Button(
            bottom,
            text='Use Saved Map & Define Areas →',
            command=self._use_saved_map_clicked,
            bg=GREEN,
            fg='#ffffff',
            activebackground='#166534',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=16,
            pady=8,
            font=('TkDefaultFont', 10, 'bold'),
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.use_map_btn.pack(side=tk.RIGHT)

    def _make_check(self, parent: tk.Misc, text: str, var: tk.BooleanVar) -> tk.Checkbutton:
        """Create a dark-themed checkbox bound to `var`."""
        return tk.Checkbutton(
            parent,
            text=text,
            variable=var,
            bg=BG_PANEL,
            fg=FG_TEXT,
            selectcolor=BG_INPUT,
            activebackground=BG_PANEL,
            activeforeground=FG_TEXT,
            disabledforeground='#64748b',
            cursor='hand2',
        )

    def prepare(self, maps_dir: str):
        """Reset saved-map state and suggest a fresh map name inside `maps_dir`."""
        target_dir = os.path.abspath(maps_dir) if maps_dir else find_default_maps_dir()
        if not self.is_running():
            self.output_dir_var.set(target_dir)
            self.map_name_var.set(suggest_new_map_name(target_dir))
            self.saved_map_info = None
            self._saved_yaml_in_session = None
            self._active_auto_save_prefix = ''
            self._save_baseline_mtime = 0.0
            self.use_map_btn.configure(state=tk.DISABLED)
            self.status_badge.configure(text='● Idle — ready to map', fg=FG_MUTED)
            self.bottom_hint.configure(
                text='Start SLAM mapping, then click "Save Map Now" (or wait for auto-save) to use your new map.',
                fg=FG_MUTED,
            )
        self._update_controls_and_preview()

    def _browse_output_dir(self):
        """Prompt the user to choose the folder where the new map files will be saved."""
        cur = self.output_dir_var.get().strip()
        chosen = filedialog.askdirectory(
            parent=self,
            initialdir=cur if os.path.isdir(cur) else os.getcwd(),
            title='Select Folder to Save New Map',
        )
        if chosen:
            self.output_dir_var.set(os.path.abspath(chosen))

    def _browse_world(self):
        """Prompt the user to choose an optional Gazebo `.world` / `.sdf` / 3D mesh file."""
        cur = self.world_var.get().strip()
        default_worlds = os.path.join(
            find_repo_root(), 'ros2_ws', 'src', 'kerfus_nav', 'worlds'
        )
        if cur and os.path.isdir(os.path.dirname(os.path.abspath(os.path.expanduser(cur)))):
            initial = os.path.dirname(os.path.abspath(os.path.expanduser(cur)))
        elif os.path.isdir(default_worlds):
            initial = default_worlds
        else:
            initial = os.getcwd()
        chosen = filedialog.askopenfilename(
            parent=self,
            initialdir=initial,
            title='Select Gazebo World or 3D Map File',
            filetypes=WORLD_FILETYPES,
        )
        if chosen:
            self.world_var.set(os.path.abspath(chosen))

    def current_output_prefix(self) -> str:
        """Return the resolved `<output_dir>/<sanitized_map_name>` prefix, or `''` if invalid."""
        stem = sanitize_map_name(self.map_name_var.get())
        out_dir = self.output_dir_var.get().strip()
        if not stem or not out_dir:
            return ''
        return os.path.join(os.path.abspath(os.path.expanduser(out_dir)), stem)

    def current_options(self) -> MappingOptions:
        """Read all SLAM mapping UI widgets into a `MappingOptions` dataclass."""
        try:
            lidar_freq = float(self.lidar_odom_freq_var.get())
        except ValueError:
            lidar_freq = 10.0
        try:
            x_pose = float(self.x_pose_var.get())
        except ValueError:
            x_pose = 0.0
        try:
            y_pose = float(self.y_pose_var.get())
        except ValueError:
            y_pose = 0.0
        try:
            z_pose = float(self.z_pose_var.get())
        except ValueError:
            z_pose = 0.01

        return MappingOptions(
            use_sim=bool(self.use_sim_var.get()),
            headless=bool(self.headless_var.get()),
            rviz=bool(self.rviz_var.get()),
            use_lidar_odom=bool(self.use_lidar_odom_var.get()),
            lidar_odom_freq=lidar_freq,
            auto_explore=bool(self.auto_explore_var.get()),
            auto_save=bool(self.auto_save_var.get()),
            world=self.world_var.get().strip(),
            x_pose=x_pose,
            y_pose=y_pose,
            z_pose=z_pose,
            ros_setup=self.ros_setup_var.get().strip(),
            ws_setup=self.ws_setup_var.get().strip(),
        )

    def _update_controls_and_preview(self):
        """Enable/disable dependent SLAM widgets and refresh the output path & command preview."""
        use_sim = bool(self.use_sim_var.get())
        sim_state = tk.NORMAL if use_sim else tk.DISABLED
        self.headless_cb.configure(state=sim_state)
        self.world_entry.configure(state=sim_state)
        self.world_browse_btn.configure(state=sim_state)
        self.x_pose_entry.configure(state=sim_state)
        self.y_pose_entry.configure(state=sim_state)
        self.z_pose_entry.configure(state=sim_state)

        self.lidar_odom_cb.configure(state=tk.DISABLED if use_sim else tk.NORMAL)
        lidar_freq_state = (
            tk.NORMAL if (not use_sim and self.use_lidar_odom_var.get()) else tk.DISABLED
        )
        self.lidar_freq_entry.configure(state=lidar_freq_state)

        auto_exp = bool(self.auto_explore_var.get())
        self.auto_save_cb.configure(state=tk.NORMAL if auto_exp else tk.DISABLED)
        if auto_exp:
            self.manual_tip_lbl.configure(
                text='Kerfus will explore unknown frontiers automatically; you can also click "Save Map Now" anytime.'
            )
        else:
            self.manual_tip_lbl.configure(
                text='Manual mode: drive Kerfus (e.g. teleop_twist_keyboard), then click "Save Map Now".'
            )

        prefix = self.current_output_prefix()
        if not prefix:
            self.output_preview_lbl.configure(
                text='Enter a valid map name (letters, numbers, _ or -) and save folder.',
                fg=RED_LIGHT,
            )
        else:
            yaml_path = f'{prefix}.yaml'
            if os.path.isfile(yaml_path) and self._saved_yaml_in_session != yaml_path:
                self.output_preview_lbl.configure(
                    text=f'Will overwrite existing: {os.path.basename(yaml_path)} (+ .pgm)',
                    fg=AMBER_LIGHT,
                )
            else:
                self.output_preview_lbl.configure(
                    text=f'Output: {yaml_path} (+ .pgm)',
                    fg=FG_MUTED,
                )

        args = build_mapping_launch_args(prefix, self.current_options())
        self.cmd_preview_var.set(' '.join(shlex.quote(a) for a in args))

    def _copy_command(self):
        """Copy the generated `ros2 launch kerfus_nav mapping.launch.py ...` command to clipboard."""
        cmd = self.cmd_preview_var.get()
        if cmd:
            self.clipboard_clear()
            self.clipboard_append(cmd)
            self._append_log('[QuickStart] Mapping launch command copied to clipboard.\n')

    # --- Process execution, map saving & logging ---

    def is_running(self) -> bool:
        """Return True if the ROS 2 mapping subprocess is currently alive."""
        return self.process is not None and self.process.poll() is None

    def _set_running_ui(self, running: bool, status_text: str, status_color: str):
        """Update Start/Save/Stop button states and the status badge."""
        self.start_btn.configure(state=tk.DISABLED if running else tk.NORMAL)
        self.stop_btn.configure(state=tk.NORMAL if running else tk.DISABLED)
        self.save_now_btn.configure(
            state=tk.NORMAL if (running and not self._saving) else tk.DISABLED
        )
        self.status_badge.configure(text=status_text, fg=status_color)

    def start_mapping(self):
        """Spawn `ros2 launch kerfus_nav mapping.launch.py` and stream its logs."""
        if self.is_running():
            return

        prefix = self.current_output_prefix()
        if not prefix:
            messagebox.showwarning(
                'Invalid Map Name',
                'Please enter a valid map name and save folder before starting mapping.',
                parent=self,
            )
            return

        opts = self.current_options()
        if opts.use_sim and opts.world:
            abs_world = os.path.abspath(os.path.expanduser(opts.world))
            if not os.path.isfile(abs_world):
                messagebox.showerror(
                    'World File Not Found',
                    f'Selected Gazebo world file does not exist:\n{abs_world}',
                    parent=self,
                )
                return

        yaml_path = f'{prefix}.yaml'
        if opts.auto_explore and opts.auto_save and os.path.isfile(yaml_path):
            ans = messagebox.askyesno(
                'Overwrite Existing Map?',
                f'"{os.path.basename(yaml_path)}" already exists.\n\n'
                'Auto-save will overwrite it when exploration completes. Continue?',
                parent=self,
            )
            if not ans:
                return

        os.makedirs(os.path.dirname(prefix), exist_ok=True)
        self._active_auto_save_prefix = prefix if (opts.auto_explore and opts.auto_save) else ''
        self._save_baseline_mtime = (
            os.path.getmtime(yaml_path) if os.path.isfile(yaml_path) else 0.0
        )

        launch_args = build_mapping_launch_args(prefix, opts)
        shell_cmd = build_ros_shell_command(launch_args, opts.ros_setup, opts.ws_setup)

        self._append_log(f'\n=== Starting Kerfus SLAM Mapping ({os.path.basename(prefix)}) ===\n')
        self._append_log(f'$ {shell_cmd}\n\n')

        try:
            self.process = subprocess.Popen(
                ['bash', '-c', shell_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except Exception as exc:
            messagebox.showerror('Launch Error', f'Failed to start mapping:\n{exc}', parent=self)
            self._append_log(f'[ERROR] {exc}\n')
            return

        self._set_running_ui(True, f'● Mapping (PID {self.process.pid})', GREEN_LIGHT)
        threading.Thread(
            target=self._read_process_output,
            args=(self.process,),
            daemon=True,
        ).start()
        self._schedule_log_poll()

    def save_map_now(self):
        """Invoke `ros2 run kerfus_nav save_map <prefix>` in a background thread to save `/map`."""
        if not self.is_running() or self._saving:
            return

        prefix = self.current_output_prefix()
        if not prefix:
            messagebox.showwarning(
                'Invalid Map Name',
                'Please enter a valid map name and save folder.',
                parent=self,
            )
            return

        yaml_path = f'{prefix}.yaml'
        if os.path.isfile(yaml_path) and self._saved_yaml_in_session != yaml_path:
            ans = messagebox.askyesno(
                'Overwrite Existing Map?',
                f'"{os.path.basename(yaml_path)}" already exists. Overwrite it?',
                parent=self,
            )
            if not ans:
                return

        os.makedirs(os.path.dirname(prefix), exist_ok=True)
        opts = self.current_options()
        save_args = build_save_map_args(prefix)
        shell_cmd = build_ros_shell_command(save_args, opts.ros_setup, opts.ws_setup)

        self._saving = True
        self.save_now_btn.configure(state=tk.DISABLED)
        self.status_badge.configure(text='● Saving map…', fg=AMBER_LIGHT)
        self._append_log(f'\n[SaveMap] Saving /map to {prefix}.yaml ...\n')

        def _run_save():
            rc = -1
            err_text = ''
            try:
                res = subprocess.run(
                    ['bash', '-c', shell_cmd],
                    capture_output=True,
                    text=True,
                    timeout=20.0,
                )
                rc = res.returncode
                if res.stdout:
                    for line in res.stdout.splitlines():
                        self._log_queue.put(f'[SaveMap] {line}\n')
                if res.stderr:
                    for line in res.stderr.splitlines():
                        self._log_queue.put(f'[SaveMap] {line}\n')
                    err_text = res.stderr.strip()
            except Exception as exc:
                err_text = str(exc)
                self._log_queue.put(f'[SaveMap ERROR] {exc}\n')

            try:
                self.after(0, lambda: self._on_save_finished(rc, yaml_path, err_text))
            except tk.TclError:
                pass

        threading.Thread(target=_run_save, daemon=True).start()

    def _on_save_finished(self, returncode: int, yaml_path: str, err_text: str):
        """Handle completion of `save_map` on the Tk main thread."""
        self._saving = False
        self._drain_log_queue()
        if self.is_running():
            self.save_now_btn.configure(state=tk.NORMAL)

        if returncode == 0 and self._mark_map_saved(yaml_path):
            return

        if self.is_running() and self.process is not None:
            self.status_badge.configure(text=f'● Mapping (PID {self.process.pid})', fg=GREEN_LIGHT)
        else:
            self.status_badge.configure(text='● Save failed', fg=RED_LIGHT)
        messagebox.showerror(
            'Map Save Failed',
            f'Could not save /map to {yaml_path}.\n\n'
            f'{err_text or "Make sure slam_toolbox is publishing /map and try again."}',
            parent=self,
        )

    def _mark_map_saved(self, yaml_path: str) -> bool:
        """Validate `yaml_path`, record it as ready, and enable continuing to Define Areas."""
        info = inspect_map_yaml(yaml_path)
        if info is None:
            return False
        opts = self.current_options()
        if opts.use_sim:
            save_map_world_meta(info.yaml_path, opts.world, opts.x_pose, opts.y_pose, opts.z_pose)
        self.saved_map_info = info
        self._saved_yaml_in_session = info.yaml_path
        self.use_map_btn.configure(state=tk.NORMAL)
        self.status_badge.configure(
            text=f'● Map saved: {info.name}.yaml ({info.world_size_str})',
            fg=GREEN_LIGHT,
        )
        self.bottom_hint.configure(
            text=f'Saved "{info.name}" ({info.world_size_str}). Ready to define semantic areas!',
            fg=GREEN_LIGHT,
        )
        self._update_controls_and_preview()
        return True

    def _check_auto_saved_map(self):
        """Detect if `frontier_explorer` auto-saved a fresh `.yaml` map during this session."""
        if not self._active_auto_save_prefix:
            return
        yaml_path = f'{self._active_auto_save_prefix}.yaml'
        if not os.path.isfile(yaml_path):
            return
        try:
            mtime = os.path.getmtime(yaml_path)
        except OSError:
            return
        if mtime <= self._save_baseline_mtime:
            return
        if self._mark_map_saved(yaml_path):
            self._save_baseline_mtime = mtime

    def _read_process_output(self, proc: subprocess.Popen):
        """Worker thread: read combined stdout/stderr lines and enqueue them for the UI."""
        try:
            if proc.stdout is not None:
                for line in proc.stdout:
                    self._log_queue.put(line)
        except Exception as exc:
            self._log_queue.put(f'[Reader error] {exc}\n')
        finally:
            code = proc.wait()
            self._log_queue.put(f'\n=== Mapping exited (code {code}) ===\n')

    def _schedule_log_poll(self):
        """Main-thread timer (`after`) draining mapping logs and checking for auto-saved maps."""
        self._drain_log_queue()
        self._check_auto_saved_map()
        if self.is_running():
            self._poll_job = self.after(120, self._schedule_log_poll)
        else:
            if self.process is not None:
                rc = self.process.poll()
                if rc is not None:
                    self._drain_log_queue()
                    self._check_auto_saved_map()
                    if self.saved_map_info is not None:
                        status_text = (
                            f'● Stopped — saved {self.saved_map_info.name}.yaml '
                            f'({self.saved_map_info.world_size_str})'
                        )
                        color = GREEN_LIGHT
                    else:
                        status_text = f'● Stopped (exit {rc})'
                        color = FG_MUTED if rc in (0, -2, 130) else RED_LIGHT
                    self._set_running_ui(False, status_text, color)
                    self.process = None

    def _drain_log_queue(self):
        """Flush all queued log lines into the scrolled text console."""
        chunks: List[str] = []
        try:
            while True:
                chunks.append(self._log_queue.get_nowait())
        except queue.Empty:
            pass
        if chunks:
            self._append_log(''.join(chunks))

    def _append_log(self, text: str):
        """Append `text` to the read-only log console and scroll to the bottom."""
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, text)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _clear_log(self):
        """Clear all text from the mapping log console."""
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete('1.0', tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def stop_mapping(self, blocking: bool = False):
        """Gracefully shut down the SLAM mapping process group."""
        if not self.is_running() or self.process is None:
            return
        proc = self.process
        self._append_log('\n[QuickStart] Stopping mapping (SIGINT)...\n')
        self.status_badge.configure(text='● Stopping…', fg=AMBER_LIGHT)
        if blocking:
            terminate_process_group(proc)
        else:
            threading.Thread(target=terminate_process_group, args=(proc,), daemon=True).start()

    def _confirm_if_running(self, action_label: str) -> bool:
        """Ask before leaving the Create Map screen while mapping is running; stop if confirmed."""
        if not self.is_running():
            return True
        ans = messagebox.askyesno(
            'Mapping Running',
            f'SLAM mapping is currently running. Stop mapping and {action_label}?',
            parent=self,
        )
        if ans:
            self.stop_mapping(blocking=True)
            return True
        return False

    def _back_clicked(self):
        """Return to Step 1 (stopping mapping first if running)."""
        if self._confirm_if_running('return to Saved Maps'):
            saved_yaml = self.saved_map_info.yaml_path if self.saved_map_info else None
            self.on_back(saved_yaml)

    def _use_saved_map_clicked(self):
        """Stop mapping if needed and open the newly saved map in Step 2 (Area Editor)."""
        if self.saved_map_info is None:
            return
        info = inspect_map_yaml(self.saved_map_info.yaml_path)
        if info is None:
            messagebox.showerror(
                'Saved Map Missing',
                f'Could not reload saved map:\n{self.saved_map_info.yaml_path}',
                parent=self,
            )
            return
        if self._confirm_if_running('define areas on the saved map'):
            self.on_map_created(info)


# --- Step 2: Interactive Area Editor (AreaEditorFrame) ---


class AreaEditorFrame(tk.Frame):
    """Step 2 screen: interactive Tkinter Canvas semantic area editor."""

    def __init__(
        self,
        parent: tk.Misc,
        on_back: Callable[[], None],
        on_continue: Callable[[SavedMapInfo], None],
    ):
        """Initialize the area editor canvas, inspector panel, and interaction state."""
        super().__init__(parent, bg=BG_DARK)
        self.on_back = on_back
        self.on_continue = on_continue

        self.map_info: Optional[SavedMapInfo] = None
        self.map_data: Optional[OccupancyMapData] = None
        self.zones: List[MapZone] = []
        self.selected_idx: int = -1
        # Snapshots of `self.zones` (deep copies) taken right before each mutating action.
        self._undo_stack: List[List[MapZone]] = []
        self._dirty: bool = False
        # Guard set while programmatically populating form fields to avoid trace recursion.
        self._suppress_form_events: bool = False

        # Canvas viewport transform: canvas_px = offset + map_pixel * zoom
        self.zoom: float = 2.5
        self.offset_x: float = 20.0
        self.offset_y: float = 20.0
        self.tool: str = 'rect'  # select | rect | polygon | goal | pan
        # Keep PhotoImage referenced on `self` so Tkinter does not drop the rendered map.
        self._canvas_photo: Optional[ImageTk.PhotoImage] = None

        self._rect_start_world: Optional[Tuple[float, float]] = None
        self._rect_curr_world: Optional[Tuple[float, float]] = None
        self._poly_points_world: List[Tuple[float, float]] = []
        self._cursor_world: Optional[Tuple[float, float]] = None
        self._goal_drag_origin: Optional[Tuple[float, float]] = None
        self._goal_drag_curr: Optional[Tuple[float, float]] = None
        self._drag_mode: Optional[str] = None  # 'vertex' | 'goal' | 'pan'
        self._drag_vertex_idx: int = -1
        self._pan_start_canvas: Tuple[float, float] = (0.0, 0.0)
        self._pan_start_offset: Tuple[float, float] = (0.0, 0.0)

        self._build_ui()

    def _build_ui(self):
        """Build the map banner, option cards, command preview, start/stop bar, quick bar, and log."""
        """Build the top banner, drawing toolbar, interactive canvas, and right inspector."""
        # Info banner (for maps with no areas yet, or editing notice)
        self.banner_label = tk.Label(
            self,
            text='',
            bg='#172554',
            fg='#bfdbfe',
            anchor='w',
            padx=14,
            pady=6,
            font=('TkDefaultFont', 9),
        )
        self.banner_label.pack(fill=tk.X)

        # Toolbar
        toolbar = tk.Frame(self, bg=BG_PANEL, padx=10, pady=6)
        toolbar.pack(fill=tk.X, padx=12, pady=(8, 6))

        self._tool_buttons: Dict[str, tk.Button] = {}
        tools = [
            ('select', 'Select / Move'),
            ('rect', 'Draw Rectangle'),
            ('polygon', 'Draw Polygon'),
            ('goal', 'Set Goal Pose'),
            ('pan', 'Pan'),
        ]
        for key, label in tools:
            btn = tk.Button(
                toolbar,
                text=label,
                command=lambda k=key: self.set_tool(k),
                bg=BG_HOVER,
                fg=FG_TEXT,
                activebackground=ACCENT,
                activeforeground='#ffffff',
                relief=tk.FLAT,
                padx=9,
                pady=4,
                cursor='hand2',
            )
            btn.pack(side=tk.LEFT, padx=2)
            self._tool_buttons[key] = btn

        tk.Frame(toolbar, bg=BORDER, width=1).pack(side=tk.LEFT, fill=tk.Y, padx=8, pady=2)

        self.finish_poly_btn = tk.Button(
            toolbar,
            text='Finish Polygon',
            command=self._finish_polygon,
            bg=GREEN,
            fg='#ffffff',
            activebackground='#166534',
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=4,
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.finish_poly_btn.pack(side=tk.LEFT, padx=2)

        self.undo_btn = tk.Button(
            toolbar,
            text='Undo',
            command=self.undo,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=4,
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.undo_btn.pack(side=tk.LEFT, padx=2)

        tk.Frame(toolbar, bg=BORDER, width=1).pack(side=tk.LEFT, fill=tk.Y, padx=8, pady=2)

        for label, cb in [
            ('+', lambda: self._zoom_by(1.25)),
            ('−', lambda: self._zoom_by(0.8)),
            ('Fit', self.fit_to_view),
        ]:
            tk.Button(
                toolbar,
                text=label,
                command=cb,
                bg=BG_HOVER,
                fg=FG_TEXT,
                activebackground=ACCENT,
                activeforeground='#ffffff',
                relief=tk.FLAT,
                padx=8,
                pady=4,
                cursor='hand2',
            ).pack(side=tk.LEFT, padx=2)

        # Right side of toolbar: Save button
        self.save_btn = tk.Button(
            toolbar,
            text='Save Areas',
            command=self.save_current_zones,
            bg=BG_HOVER,
            fg=GREEN_LIGHT,
            activebackground=GREEN,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=10,
            pady=4,
            font=('TkDefaultFont', 9, 'bold'),
            cursor='hand2',
        )
        self.save_btn.pack(side=tk.RIGHT, padx=(6, 0))

        # Main workspace: Canvas (left) + Inspector (right)
        main = tk.Frame(self, bg=BG_DARK)
        main.pack(fill=tk.BOTH, expand=True, padx=12, pady=2)
        main.columnconfigure(0, weight=1)
        main.columnconfigure(1, weight=0)
        main.rowconfigure(0, weight=1)

        # Canvas container
        canvas_wrap = tk.Frame(main, bg=BG_DARK)
        canvas_wrap.grid(row=0, column=0, sticky='nsew', padx=(0, 8))

        self.canvas = tk.Canvas(
            canvas_wrap,
            bg=BG_INPUT,
            highlightthickness=1,
            highlightbackground=BORDER,
            cursor='crosshair',
        )
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.canvas_status = tk.Label(
            canvas_wrap,
            text='Ready.',
            bg=BG_PANEL,
            fg=FG_MUTED,
            anchor='w',
            padx=8,
            pady=4,
            font=('TkDefaultFont', 9),
        )
        self.canvas_status.pack(fill=tk.X, pady=(4, 0))

        # Canvas mouse events (Button-4/5 handle Linux X11 scroll wheel events)
        self.canvas.bind('<ButtonPress-1>', self._on_left_down)
        self.canvas.bind('<B1-Motion>', self._on_left_drag)
        self.canvas.bind('<ButtonRelease-1>', self._on_left_up)
        self.canvas.bind('<Double-Button-1>', self._on_double_left)
        self.canvas.bind('<ButtonPress-3>', self._on_right_down)
        self.canvas.bind('<B3-Motion>', self._on_pan_drag)
        self.canvas.bind('<ButtonRelease-3>', self._on_pan_up)
        self.canvas.bind('<ButtonPress-2>', self._on_pan_down)
        self.canvas.bind('<B2-Motion>', self._on_pan_drag)
        self.canvas.bind('<ButtonRelease-2>', self._on_pan_up)
        self.canvas.bind('<Motion>', self._on_mouse_move)
        self.canvas.bind('<MouseWheel>', self._on_mouse_wheel)
        self.canvas.bind('<Button-4>', lambda e: self._zoom_at(1.18, e.x, e.y))
        self.canvas.bind('<Button-5>', lambda e: self._zoom_at(1 / 1.18, e.x, e.y))
        self.canvas.bind('<Configure>', lambda _e: self.redraw_canvas())

        # Right inspector panel
        inspector = tk.Frame(main, bg=BG_PANEL, width=320, padx=10, pady=10)
        inspector.grid(row=0, column=1, sticky='ns')
        inspector.grid_propagate(False)

        # Areas list header
        hdr = tk.Frame(inspector, bg=BG_PANEL)
        hdr.pack(fill=tk.X, pady=(0, 6))
        self.areas_hdr_label = tk.Label(
            hdr,
            text='Defined Areas (0)',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 10, 'bold'),
        )
        self.areas_hdr_label.pack(side=tk.LEFT)

        tk.Button(
            hdr,
            text='Delete',
            command=self.delete_selected_zone,
            bg=RED,
            fg='#ffffff',
            activebackground='#991b1b',
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            font=('TkDefaultFont', 9),
            cursor='hand2',
        ).pack(side=tk.RIGHT)

        tk.Button(
            hdr,
            text='+ Point Area',
            command=self.add_point_area,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            font=('TkDefaultFont', 9),
            cursor='hand2',
        ).pack(side=tk.RIGHT, padx=(0, 5))

        list_wrap = tk.Frame(inspector, bg=BG_INPUT)
        list_wrap.pack(fill=tk.X, pady=(0, 10))

        self.zone_listbox = tk.Listbox(
            list_wrap,
            height=7,
            bg=BG_INPUT,
            fg=FG_TEXT,
            selectbackground=ACCENT,
            selectforeground='#ffffff',
            activestyle='none',
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            exportselection=False,
        )
        list_sb = ttk.Scrollbar(list_wrap, orient=tk.VERTICAL, command=self.zone_listbox.yview)
        self.zone_listbox.configure(yscrollcommand=list_sb.set)
        self.zone_listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        list_sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.zone_listbox.bind('<<ListboxSelect>>', self._on_zone_list_select)

        # Properties editor
        tk.Label(
            inspector,
            text='Selected Area Properties',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 10, 'bold'),
            anchor='w',
        ).pack(fill=tk.X, pady=(2, 6))

        form = tk.Frame(inspector, bg=BG_PANEL)
        form.pack(fill=tk.BOTH, expand=True)

        # Name
        tk.Label(form, text='Name:', bg=BG_PANEL, fg=FG_MUTED, anchor='w').pack(fill=tk.X)
        self.name_var = tk.StringVar()
        self.name_entry = self._make_entry(form, self.name_var)
        self.name_entry.pack(fill=tk.X, pady=(1, 6), ipady=3)
        self.name_var.trace_add('write', lambda *_: self._apply_text_fields())

        # Aliases
        tk.Label(
            form,
            text='Voice Aliases (comma-separated):',
            bg=BG_PANEL,
            fg=FG_MUTED,
            anchor='w',
        ).pack(fill=tk.X)
        self.aliases_var = tk.StringVar()
        self.aliases_entry = self._make_entry(form, self.aliases_var)
        self.aliases_entry.pack(fill=tk.X, pady=(1, 6), ipady=3)
        self.aliases_var.trace_add('write', lambda *_: self._apply_text_fields())

        # Description
        tk.Label(form, text='Description (for voice matching):', bg=BG_PANEL, fg=FG_MUTED, anchor='w').pack(
            fill=tk.X
        )
        self.desc_text = tk.Text(
            form,
            height=3,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            highlightcolor=ACCENT_LIGHT,
            wrap=tk.WORD,
            font=('TkDefaultFont', 9),
        )
        self.desc_text.pack(fill=tk.X, pady=(1, 6))
        self.desc_text.bind('<KeyRelease>', lambda _e: self._apply_text_fields())

        # Color row
        color_row = tk.Frame(form, bg=BG_PANEL)
        color_row.pack(fill=tk.X, pady=(2, 8))
        tk.Label(color_row, text='Color:', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT)
        self.color_btn = tk.Button(
            color_row,
            text='  #38bdf8  ',
            command=self._pick_color,
            bg='#38bdf8',
            fg='#0f172a',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            cursor='hand2',
        )
        self.color_btn.pack(side=tk.LEFT, padx=8)

        # Goal pose row
        tk.Label(form, text='Nav2 Goal Pose (m / deg):', bg=BG_PANEL, fg=FG_MUTED, anchor='w').pack(
            fill=tk.X
        )
        goal_row = tk.Frame(form, bg=BG_PANEL)
        goal_row.pack(fill=tk.X, pady=(2, 6))

        self.goal_x_var = tk.StringVar()
        self.goal_y_var = tk.StringVar()
        self.goal_yaw_var = tk.StringVar()
        for lbl, var in [('X', self.goal_x_var), ('Y', self.goal_y_var), ('Yaw°', self.goal_yaw_var)]:
            tk.Label(goal_row, text=lbl, bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT, padx=(0, 2))
            e = self._make_entry(goal_row, var, width=7)
            e.pack(side=tk.LEFT, padx=(0, 6), ipady=2)
            e.bind('<FocusOut>', lambda _e: self._apply_goal_fields())
            e.bind('<Return>', lambda _e: self._apply_goal_fields())

        self.auto_goal_btn = tk.Button(
            form,
            text='Auto-Pick Safe Goal Inside Area',
            command=self._auto_safe_goal,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=5,
            cursor='hand2',
        )
        self.auto_goal_btn.pack(fill=tk.X, pady=(2, 4))

        # Bottom navigation buttons
        bottom = tk.Frame(self, bg=BG_DARK, pady=8)
        bottom.pack(fill=tk.X, padx=12)

        tk.Button(
            bottom,
            text='← Back to Maps',
            command=self._back_clicked,
            bg=BG_PANEL,
            fg=FG_TEXT,
            activebackground=BG_HOVER,
            activeforeground=FG_TEXT,
            relief=tk.FLAT,
            padx=14,
            pady=7,
            cursor='hand2',
        ).pack(side=tk.LEFT)

        self.continue_btn = tk.Button(
            bottom,
            text='Save & Continue to Navigation →',
            command=self._continue_clicked,
            bg=GREEN,
            fg='#ffffff',
            activebackground='#166534',
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=18,
            pady=7,
            font=('TkDefaultFont', 10, 'bold'),
            cursor='hand2',
        )
        self.continue_btn.pack(side=tk.RIGHT)

        self.set_tool('rect')
        self._set_form_enabled(False)

    def _make_entry(self, parent: tk.Misc, var: tk.StringVar, width: int = 0) -> tk.Entry:
        """Create a dark-themed text entry bound to `var`."""
        kwargs: Dict[str, Any] = dict(
            textvariable=var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            highlightcolor=ACCENT_LIGHT,
        )
        if width > 0:
            kwargs['width'] = width
        return tk.Entry(parent, **kwargs)

    # --- Public lifecycle ---

    def load_map(self, map_info: SavedMapInfo):
        """Load a `SavedMapInfo` and its zones into the editor."""
        self.map_info = map_info
        self.map_data = load_ros_map(map_info.yaml_path)
        self.zones = [z.copy() for z in load_zones(map_info.zones_path)]
        self.selected_idx = 0 if self.zones else -1
        self._undo_stack.clear()
        self._dirty = False
        self._cancel_drawing()

        if self.zones:
            self.banner_label.configure(
                text=(
                    f'Editing {len(self.zones)} area(s) for "{map_info.name}". '
                    'Use Select/Move to drag vertices or goals, or draw new Rectangle/Polygon areas.'
                )
            )
            self.set_tool('select')
        else:
            self.banner_label.configure(
                text=(
                    f'No areas defined for "{map_info.name}" yet. '
                    'Drag on the map to draw a Rectangle area (or switch to Draw Polygon), '
                    'then click "Save & Continue to Navigation".'
                )
            )
            self.set_tool('rect')

        self._refresh_zone_list()
        self._sync_form_from_selected()
        self._update_undo_button()
        # Defer fit_to_view briefly so Tk finishes computing the canvas geometry first.
        self.after(30, self.fit_to_view)

    def handle_key_escape(self):
        """Cancel any in-progress polygon or rectangle draft when Esc is pressed."""
        if self._poly_points_world or self._rect_start_world is not None:
            self._cancel_drawing()
            self.redraw_canvas()

    def handle_key_return(self):
        """Close and commit the in-progress polygon when Enter is pressed."""
        if self.tool == 'polygon' and len(self._poly_points_world) >= 3:
            self._finish_polygon()

    # --- Coordinate conversions ---
    # Three coordinate spaces are used in the editor:
    #   1. World (meters, ROS `map` frame: +X right, +Y up)
    #   2. Map pixel (occupancy grid image: +X right, +Y down — converted by OccupancyMapData)
    #   3. Canvas pixel (Tkinter viewport: `offset + map_pixel * zoom`)

    def world_to_canvas(self, wx: float, wy: float) -> Tuple[float, float]:
        """Convert ROS map-frame coordinates (meters) to Tkinter canvas pixels."""
        assert self.map_data is not None
        px, py = self.map_data.world_to_pixel(wx, wy)
        return self.offset_x + px * self.zoom, self.offset_y + py * self.zoom

    def canvas_to_world(self, cx: float, cy: float) -> Tuple[float, float]:
        """Convert Tkinter canvas pixels back to ROS map-frame coordinates (meters)."""
        assert self.map_data is not None
        px = (cx - self.offset_x) / self.zoom
        py = (cy - self.offset_y) / self.zoom
        return self.map_data.pixel_to_world(px, py)

    def fit_to_view(self):
        """Zoom and center the occupancy map to fit inside the canvas with a small margin."""
        if self.map_data is None:
            return
        cw = max(100, self.canvas.winfo_width())
        ch = max(100, self.canvas.winfo_height())
        margin = 24
        self.zoom = max(
            0.3,
            min(
                (cw - 2 * margin) / max(1, self.map_data.width),
                (ch - 2 * margin) / max(1, self.map_data.height),
                12.0,
            ),
        )
        self.offset_x = (cw - self.map_data.width * self.zoom) / 2.0
        self.offset_y = (ch - self.map_data.height * self.zoom) / 2.0
        self.redraw_canvas()

    def _zoom_by(self, factor: float):
        """Zoom in or out relative to the center of the canvas."""
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        self._zoom_at(factor, cw / 2.0, ch / 2.0)

    def _zoom_at(self, factor: float, cx: float, cy: float):
        """Zoom by `factor` while keeping the map point under `(cx, cy)` fixed on screen."""
        if self.map_data is None:
            return
        old_zoom = self.zoom
        new_zoom = max(0.3, min(old_zoom * factor, 24.0))
        if abs(new_zoom - old_zoom) < 1e-6:
            return
        # Adjust pan offset so the pixel beneath the cursor stays anchored after scaling.
        ratio = new_zoom / old_zoom
        self.offset_x = cx - (cx - self.offset_x) * ratio
        self.offset_y = cy - (cy - self.offset_y) * ratio
        self.zoom = new_zoom
        self.redraw_canvas()

    # --- Tool management ---

    def set_tool(self, tool_name: str):
        """Switch the active drawing/editing tool, highlight its button, and update cursor."""
        self._cancel_drawing()
        self.tool = tool_name
        for key, btn in self._tool_buttons.items():
            if key == tool_name:
                btn.configure(bg=ACCENT, fg='#ffffff')
            else:
                btn.configure(bg=BG_HOVER, fg=FG_TEXT)
        cursor_map = {
            'select': 'arrow',
            'rect': 'crosshair',
            'polygon': 'crosshair',
            'goal': 'tcross',
            'pan': 'fleur',
        }
        self.canvas.configure(cursor=cursor_map.get(tool_name, 'arrow'))
        self._update_status_text()
        self.redraw_canvas()

    def _cancel_drawing(self):
        """Reset all in-progress rubber-band geometry and drag states."""
        self._rect_start_world = None
        self._rect_curr_world = None
        self._poly_points_world = []
        self._goal_drag_origin = None
        self._goal_drag_curr = None
        self._drag_mode = None
        self._drag_vertex_idx = -1
        self._update_finish_poly_btn()

    def _update_finish_poly_btn(self):
        """Enable 'Finish Polygon' only when at least 3 polygon corners are placed."""
        can_finish = self.tool == 'polygon' and len(self._poly_points_world) >= 3
        self.finish_poly_btn.configure(state=tk.NORMAL if can_finish else tk.DISABLED)

    # --- Undo & state helpers ---

    def _push_undo(self):
        """Save a deep copy of `self.zones` onto the undo stack (capped at 40 steps)."""
        self._undo_stack.append([z.copy() for z in self.zones])
        if len(self._undo_stack) > 40:
            self._undo_stack.pop(0)
        self._dirty = True
        self._update_undo_button()

    def undo(self):
        """Restore the most recent zone snapshot from the undo stack."""
        if not self._undo_stack:
            return
        self.zones = self._undo_stack.pop()
        if self.selected_idx >= len(self.zones):
            self.selected_idx = len(self.zones) - 1
        self._dirty = True
        self._refresh_zone_list()
        self._sync_form_from_selected()
        self._update_undo_button()
        self.redraw_canvas()

    def _update_undo_button(self):
        """Enable or disable the Undo button based on whether history exists."""
        self.undo_btn.configure(state=tk.NORMAL if self._undo_stack else tk.DISABLED)

    def _unique_zone_id(self, name: str, exclude_idx: int = -1) -> str:
        """Slugify `name` and append `_2`, `_3`, ... if another zone already uses that ID."""
        base = slugify(name)
        existing = {z.id for i, z in enumerate(self.zones) if i != exclude_idx}
        if base not in existing:
            return base
        n = 2
        while f'{base}_{n}' in existing:
            n += 1
        return f'{base}_{n}'

    def _create_zone_from_polygon(self, polygon: List[Tuple[float, float]]):
        """Create a new `MapZone` from `polygon`, pick a safe Nav2 goal inside it, and select it."""
        self._push_undo()
        idx = len(self.zones)
        name = f'Area {idx + 1}'
        color = DEFAULT_ZONE_COLORS[idx % len(DEFAULT_ZONE_COLORS)]
        gx, gy = find_safe_goal_in_polygon(polygon, self.map_data, clearance_m=0.30)
        zone = MapZone(
            id=self._unique_zone_id(name),
            name=name,
            description='',
            aliases=[],
            color=color,
            polygon=list(polygon),
            goal_x=gx,
            goal_y=gy,
            goal_yaw=0.0,
        )
        self.zones.append(zone)
        self.selected_idx = len(self.zones) - 1
        self._refresh_zone_list()
        self._sync_form_from_selected()
        self.redraw_canvas()
        # Focus and highlight the Name box so the user can type an area name immediately.
        self.name_entry.focus_set()
        self.name_entry.select_range(0, tk.END)

    def add_point_area(self):
        """Add a small default square area near the map center."""
        if self.map_data is None:
            return
        cx, cy = self.map_data.pixel_to_world(self.map_data.width / 2.0, self.map_data.height / 2.0)
        gx, gy = find_safe_goal_in_polygon([], self.map_data, preferred_point=(cx, cy))
        half = 0.65
        poly = [
            (gx - half, gy - half),
            (gx + half, gy - half),
            (gx + half, gy + half),
            (gx - half, gy + half),
        ]
        self._create_zone_from_polygon(poly)

    def delete_selected_zone(self):
        """Remove the currently selected area (undoable)."""
        if not (0 <= self.selected_idx < len(self.zones)):
            return
        self._push_undo()
        self.zones.pop(self.selected_idx)
        if self.selected_idx >= len(self.zones):
            self.selected_idx = len(self.zones) - 1
        self._refresh_zone_list()
        self._sync_form_from_selected()
        self.redraw_canvas()

    # --- Canvas mouse handlers ---

    def _hit_test_selected_goal(self, cx: float, cy: float) -> bool:
        """Return True if canvas point `(cx, cy)` is within 11 px of the selected zone's goal."""
        if not (0 <= self.selected_idx < len(self.zones)):
            return False
        z = self.zones[self.selected_idx]
        gx, gy = self.world_to_canvas(z.goal_x, z.goal_y)
        return math.hypot(cx - gx, cy - gy) <= 11.0

    def _hit_test_selected_vertex(self, cx: float, cy: float) -> int:
        """Return the index of a vertex within 10 px of `(cx, cy)` on the selected zone, or -1."""
        if not (0 <= self.selected_idx < len(self.zones)):
            return -1
        z = self.zones[self.selected_idx]
        for i, (vx, vy) in enumerate(z.polygon):
            vcx, vcy = self.world_to_canvas(vx, vy)
            if math.hypot(cx - vcx, cy - vcy) <= 10.0:
                return i
        return -1

    def _on_left_down(self, event):
        """Handle left mouse press according to the active tool (pan, rect, polygon, goal, select)."""
        if self.map_data is None:
            return
        wx, wy = self.canvas_to_world(event.x, event.y)

        if self.tool == 'pan':
            self._drag_mode = 'pan'
            self._pan_start_canvas = (event.x, event.y)
            self._pan_start_offset = (self.offset_x, self.offset_y)
            return

        if self.tool == 'rect':
            self._rect_start_world = (wx, wy)
            self._rect_curr_world = (wx, wy)
            self.redraw_canvas()
            return

        if self.tool == 'polygon':
            # Close polygon if clicking near the first vertex with >= 3 vertices
            if len(self._poly_points_world) >= 3:
                f_cx, f_cy = self.world_to_canvas(*self._poly_points_world[0])
                if math.hypot(event.x - f_cx, event.y - f_cy) <= 12.0:
                    self._finish_polygon()
                    return
            self._poly_points_world.append((wx, wy))
            self._update_finish_poly_btn()
            self.redraw_canvas()
            return

        if self.tool == 'goal':
            if not (0 <= self.selected_idx < len(self.zones)):
                messagebox.showinfo(
                    'Select an Area',
                    'Please select or draw an area first before placing its goal pose.',
                    parent=self,
                )
                return
            self._goal_drag_origin = (wx, wy)
            self._goal_drag_curr = (wx, wy)
            self.redraw_canvas()
            return

        # Select / Move tool
        if self._hit_test_selected_goal(event.x, event.y):
            self._push_undo()
            self._drag_mode = 'goal'
            return
        v_idx = self._hit_test_selected_vertex(event.x, event.y)
        if v_idx >= 0:
            self._push_undo()
            self._drag_mode = 'vertex'
            self._drag_vertex_idx = v_idx
            return

        hit = find_zone_containing_point(wx, wy, self.zones)
        if hit is not None:
            for i, z in enumerate(self.zones):
                if z is hit:
                    self._select_zone(i)
                    return
        else:
            # Allow dragging empty background to pan even in select mode
            self._drag_mode = 'pan'
            self._pan_start_canvas = (event.x, event.y)
            self._pan_start_offset = (self.offset_x, self.offset_y)

    def _on_left_drag(self, event):
        """Update active pan, rubber-band rectangle, goal drag, or vertex/goal move."""
        if self.map_data is None:
            return
        wx, wy = self.canvas_to_world(event.x, event.y)
        self._cursor_world = (wx, wy)

        if self._drag_mode == 'pan':
            dx = event.x - self._pan_start_canvas[0]
            dy = event.y - self._pan_start_canvas[1]
            self.offset_x = self._pan_start_offset[0] + dx
            self.offset_y = self._pan_start_offset[1] + dy
            self.redraw_canvas()
            return

        if self.tool == 'rect' and self._rect_start_world is not None:
            self._rect_curr_world = (wx, wy)
            self.redraw_canvas()
            return

        if self.tool == 'goal' and self._goal_drag_origin is not None:
            self._goal_drag_curr = (wx, wy)
            self.redraw_canvas()
            return

        if self._drag_mode == 'vertex' and 0 <= self.selected_idx < len(self.zones):
            z = self.zones[self.selected_idx]
            if 0 <= self._drag_vertex_idx < len(z.polygon):
                z.polygon[self._drag_vertex_idx] = (wx, wy)
                self._refresh_zone_list()
                self.redraw_canvas()
            return

        if self._drag_mode == 'goal' and 0 <= self.selected_idx < len(self.zones):
            z = self.zones[self.selected_idx]
            z.goal_x, z.goal_y = wx, wy
            self._sync_form_from_selected()
            self.redraw_canvas()

    def _on_left_up(self, event):
        """Finish an active drag, commit a drawn rectangle, or apply a dragged goal pose."""
        if self.map_data is None:
            return
        wx, wy = self.canvas_to_world(event.x, event.y)

        if self._drag_mode in ('pan', 'vertex', 'goal'):
            self._drag_mode = None
            self._drag_vertex_idx = -1
            return

        if self.tool == 'rect' and self._rect_start_world is not None:
            x0, y0 = self._rect_start_world
            x1, y1 = wx, wy
            self._rect_start_world = None
            self._rect_curr_world = None
            if abs(x1 - x0) >= 0.15 and abs(y1 - y0) >= 0.15:
                xmin, xmax = min(x0, x1), max(x0, x1)
                ymin, ymax = min(y0, y1), max(y0, y1)
                poly = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
                self._create_zone_from_polygon(poly)
            else:
                self.redraw_canvas()
            return

        if self.tool == 'goal' and self._goal_drag_origin is not None:
            ox, oy = self._goal_drag_origin
            self._goal_drag_origin = None
            self._goal_drag_curr = None
            if 0 <= self.selected_idx < len(self.zones):
                self._push_undo()
                z = self.zones[self.selected_idx]
                z.goal_x, z.goal_y = ox, oy
                if math.hypot(wx - ox, wy - oy) >= 0.10:
                    z.goal_yaw = math.atan2(wy - oy, wx - ox)
                self._sync_form_from_selected()
                self.redraw_canvas()

    def _on_double_left(self, _event):
        """Finish the active polygon on double-click, removing the duplicate click point."""
        if self.tool == 'polygon' and len(self._poly_points_world) >= 3:
            # Double-click fires after two `<ButtonPress-1>` events, so drop the
            # duplicate trailing corner if it landed within 8 cm of the previous one.
            if len(self._poly_points_world) >= 4:
                p_last = self._poly_points_world[-1]
                p_prev = self._poly_points_world[-2]
                if math.hypot(p_last[0] - p_prev[0], p_last[1] - p_prev[1]) < 0.08:
                    self._poly_points_world.pop()
            self._finish_polygon()

    def _on_right_down(self, event):
        """Close an in-progress polygon on right-click, or start panning otherwise."""
        if self.tool == 'polygon' and len(self._poly_points_world) >= 3:
            self._finish_polygon()
            return
        self._on_pan_down(event)

    def _on_pan_down(self, event):
        """Record the starting cursor and viewport offsets for panning."""
        self._drag_mode = 'pan'
        self._pan_start_canvas = (event.x, event.y)
        self._pan_start_offset = (self.offset_x, self.offset_y)

    def _on_pan_drag(self, event):
        """Shift the canvas viewport offset as the user drags while panning."""
        if self._drag_mode == 'pan':
            dx = event.x - self._pan_start_canvas[0]
            dy = event.y - self._pan_start_canvas[1]
            self.offset_x = self._pan_start_offset[0] + dx
            self.offset_y = self._pan_start_offset[1] + dy
            self.redraw_canvas()

    def _on_pan_up(self, _event):
        """End the current pan drag."""
        if self._drag_mode == 'pan':
            self._drag_mode = None

    def _on_mouse_move(self, event):
        """Track cursor world coordinates, update the status bar, and refresh polygon rubber-band."""
        if self.map_data is None:
            return
        wx, wy = self.canvas_to_world(event.x, event.y)
        self._cursor_world = (wx, wy)
        self._update_status_text(wx, wy)
        if self.tool == 'polygon' and self._poly_points_world:
            self.redraw_canvas()

    def _on_mouse_wheel(self, event):
        """Zoom centered on the cursor for Windows/macOS `<MouseWheel>` events."""
        factor = 1.18 if event.delta > 0 else (1.0 / 1.18)
        self._zoom_at(factor, event.x, event.y)

    def _finish_polygon(self):
        """Commit the current draft polygon as a new zone and clear draft state."""
        if len(self._poly_points_world) < 3:
            return
        poly = list(self._poly_points_world)
        self._poly_points_world = []
        self._update_finish_poly_btn()
        self._create_zone_from_polygon(poly)

    # --- Canvas rendering ---

    def _update_status_text(self, wx: Optional[float] = None, wy: Optional[float] = None):
        """Show live cursor world coordinates, cell occupancy state, zoom level, and tool hint."""
        hints = {
            'select': 'Click an area to select; drag vertices or goal dot to adjust. Right-drag to pan, scroll to zoom.',
            'rect': 'Click and drag on the map to draw a rectangular area. Scroll to zoom, right-drag to pan.',
            'polygon': 'Click to place polygon corners; double-click, right-click, or press Enter to finish (Esc cancels).',
            'goal': 'Click (or click & drag for heading) to place the Nav2 goal pose for the selected area.',
            'pan': 'Drag to pan the map. Scroll wheel to zoom.',
        }
        prefix = ''
        if wx is not None and wy is not None and self.map_data is not None:
            px, py = self.map_data.world_to_pixel(wx, wy)
            state = self.map_data.cell_state(int(round(px)), int(round(py)))
            prefix = f'({wx:+.2f} m, {wy:+.2f} m) [{state}]  ·  Zoom {self.zoom * 100:.0f}%  |  '
        self.canvas_status.configure(text=prefix + hints.get(self.tool, ''))

    def redraw_canvas(self):
        """Redraw the occupancy map bitmap, zone overlays, handles, labels, and active drafts."""
        self.canvas.delete('all')
        if self.map_data is None:
            return

        # Bake translucent polygon fills into a PIL image, then overlay crisp Tk vector shapes.
        img = render_map_with_zones_image(
            self.map_data, self.zones, self.zoom, selected_idx=self.selected_idx
        )
        self._canvas_photo = ImageTk.PhotoImage(img)
        self.canvas.create_image(
            self.offset_x, self.offset_y, anchor='nw', image=self._canvas_photo
        )

        # Draw zone outlines, vertices, goal poses, and labels
        for idx, zone in enumerate(self.zones):
            is_sel = idx == self.selected_idx
            if len(zone.polygon) >= 3:
                flat: List[float] = []
                for wx, wy in zone.polygon:
                    cx, cy = self.world_to_canvas(wx, wy)
                    flat.extend([cx, cy])
                self.canvas.create_polygon(
                    flat,
                    fill='',
                    outline='#ffffff' if is_sel else zone.color,
                    width=3 if is_sel else 2,
                )
                if is_sel:
                    self.canvas.create_polygon(
                        flat, fill='', outline=zone.color, width=1.5
                    )

            # Draggable vertices for selected zone
            if is_sel:
                for wx, wy in zone.polygon:
                    vx, vy = self.world_to_canvas(wx, wy)
                    self.canvas.create_rectangle(
                        vx - 4.5,
                        vy - 4.5,
                        vx + 4.5,
                        vy + 4.5,
                        fill='#ffffff',
                        outline=zone.color,
                        width=2,
                    )

            # Goal marker + yaw heading arrow
            gx, gy = self.world_to_canvas(zone.goal_x, zone.goal_y)
            arrow_len = 22.0 if is_sel else 16.0
            # Note: canvas Y goes downward while ROS world Y goes upward
            ax = gx + arrow_len * math.cos(zone.goal_yaw)
            ay = gy - arrow_len * math.sin(zone.goal_yaw)
            self.canvas.create_line(
                gx,
                gy,
                ax,
                ay,
                fill='#ffffff' if is_sel else zone.color,
                width=2.5 if is_sel else 2,
                arrow=tk.LAST,
            )
            r = 6 if is_sel else 4.5
            self.canvas.create_oval(
                gx - r,
                gy - r,
                gx + r,
                gy + r,
                fill=zone.color,
                outline='#ffffff',
                width=2 if is_sel else 1.5,
            )

            # Label at centroid
            lcx, lcy = polygon_centroid(zone.polygon) if zone.polygon else (zone.goal_x, zone.goal_y)
            lx, ly = self.world_to_canvas(lcx, lcy)
            self.canvas.create_text(
                lx + 1,
                ly - 12 + 1,
                text=zone.name,
                fill='#000000',
                font=('TkDefaultFont', 10 if is_sel else 9, 'bold'),
            )
            self.canvas.create_text(
                lx,
                ly - 12,
                text=zone.name,
                fill='#ffffff',
                font=('TkDefaultFont', 10 if is_sel else 9, 'bold'),
            )

        # In-progress rectangle preview
        if self._rect_start_world and self._rect_curr_world:
            x0, y0 = self.world_to_canvas(*self._rect_start_world)
            x1, y1 = self.world_to_canvas(*self._rect_curr_world)
            self.canvas.create_rectangle(
                x0, y0, x1, y1, outline=ACCENT_LIGHT, width=2, dash=(6, 4)
            )

        # In-progress polygon preview
        if self._poly_points_world:
            pts = [self.world_to_canvas(wx, wy) for wx, wy in self._poly_points_world]
            if len(pts) >= 2:
                flat_line: List[float] = []
                for px, py in pts:
                    flat_line.extend([px, py])
                self.canvas.create_line(flat_line, fill=ACCENT_LIGHT, width=2)
            if self._cursor_world is not None:
                cur_x, cur_y = self.world_to_canvas(*self._cursor_world)
                self.canvas.create_line(
                    pts[-1][0], pts[-1][1], cur_x, cur_y, fill=ACCENT_LIGHT, width=1.5, dash=(4, 4)
                )
                if len(pts) >= 3:
                    self.canvas.create_line(
                        cur_x, cur_y, pts[0][0], pts[0][1], fill=GREEN_LIGHT, width=1, dash=(3, 4)
                    )
            for i, (px, py) in enumerate(pts):
                r = 5 if i == 0 else 4
                fill = GREEN_LIGHT if i == 0 and len(pts) >= 3 else '#ffffff'
                self.canvas.create_oval(
                    px - r, py - r, px + r, py + r, fill=fill, outline=ACCENT_LIGHT, width=1.5
                )

        # In-progress goal drag preview
        if self._goal_drag_origin and self._goal_drag_curr:
            ox, oy = self.world_to_canvas(*self._goal_drag_origin)
            cx, cy = self.world_to_canvas(*self._goal_drag_curr)
            self.canvas.create_oval(ox - 6, oy - 6, ox + 6, oy + 6, fill=AMBER_LIGHT, outline='#ffffff')
            self.canvas.create_line(ox, oy, cx, cy, fill=AMBER_LIGHT, width=2.5, arrow=tk.LAST)

    # --- Zone list & inspector synchronization ---

    def _select_zone(self, idx: int):
        """Select zone `idx` and keep list, inspector form, and canvas in sync."""
        self.selected_idx = idx
        self._refresh_zone_list()
        self._sync_form_from_selected()
        self.redraw_canvas()

    def _refresh_zone_list(self):
        """Rebuild the right-hand listbox of defined areas and highlight the selection."""
        self.zone_listbox.delete(0, tk.END)
        for z in self.zones:
            area_m2 = polygon_area(z.polygon)
            self.zone_listbox.insert(tk.END, f'■ {z.name}   ({area_m2:.1f} m²)')
            self.zone_listbox.itemconfig(tk.END, fg=z.color)
        if 0 <= self.selected_idx < len(self.zones):
            self.zone_listbox.selection_set(self.selected_idx)
            self.zone_listbox.see(self.selected_idx)
        self.areas_hdr_label.configure(text=f'Defined Areas ({len(self.zones)})')

    def _on_zone_list_select(self, _event=None):
        """Update canvas selection and inspector fields when the user clicks an area in the list."""
        sel = self.zone_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if idx != self.selected_idx:
            self.selected_idx = idx
            self._sync_form_from_selected()
            self.redraw_canvas()

    def _set_form_enabled(self, enabled: bool):
        """Enable or disable inspector controls depending on whether an area is selected."""
        state = tk.NORMAL if enabled else tk.DISABLED
        for widget in (
            self.name_entry,
            self.aliases_entry,
            self.desc_text,
            self.color_btn,
            self.auto_goal_btn,
        ):
            widget.configure(state=state)

    def _sync_form_from_selected(self):
        """Populate inspector form widgets from the currently selected zone."""
        # Suppress write traces while setting StringVars so we don't mark `_dirty` or loop.
        self._suppress_form_events = True
        try:
            if not (0 <= self.selected_idx < len(self.zones)):
                self._set_form_enabled(False)
                self.name_var.set('')
                self.aliases_var.set('')
                self.desc_text.configure(state=tk.NORMAL)
                self.desc_text.delete('1.0', tk.END)
                self.desc_text.configure(state=tk.DISABLED)
                self.goal_x_var.set('')
                self.goal_y_var.set('')
                self.goal_yaw_var.set('')
                return

            self._set_form_enabled(True)
            z = self.zones[self.selected_idx]
            self.name_var.set(z.name)
            self.aliases_var.set(', '.join(z.aliases))
            self.desc_text.delete('1.0', tk.END)
            self.desc_text.insert('1.0', z.description)
            self.color_btn.configure(text=f'  {z.color}  ', bg=z.color)
            self.goal_x_var.set(f'{z.goal_x:.2f}')
            self.goal_y_var.set(f'{z.goal_y:.2f}')
            self.goal_yaw_var.set(f'{math.degrees(z.goal_yaw):.0f}')
        finally:
            self._suppress_form_events = False

    def _apply_text_fields(self):
        """Commit edits from the Name, Aliases, and Description fields back onto the active zone."""
        if self._suppress_form_events or not (0 <= self.selected_idx < len(self.zones)):
            return
        z = self.zones[self.selected_idx]
        new_name = self.name_var.get().strip() or z.name
        if new_name != z.name:
            z.name = new_name
            z.id = self._unique_zone_id(new_name, exclude_idx=self.selected_idx)
        z.aliases = [a.strip() for a in self.aliases_var.get().split(',') if a.strip()]
        z.description = self.desc_text.get('1.0', tk.END).strip()
        self._dirty = True
        self._refresh_zone_list()
        self.redraw_canvas()

    def _apply_goal_fields(self):
        """Parse and apply numeric X / Y / Yaw° goal inputs to the selected zone (undoable)."""
        if self._suppress_form_events or not (0 <= self.selected_idx < len(self.zones)):
            return
        z = self.zones[self.selected_idx]
        try:
            gx = float(self.goal_x_var.get())
            gy = float(self.goal_y_var.get())
            gyaw = math.radians(float(self.goal_yaw_var.get()))
        except ValueError:
            return
        if (
            abs(gx - z.goal_x) < 1e-4
            and abs(gy - z.goal_y) < 1e-4
            and abs(gyaw - z.goal_yaw) < 1e-3
        ):
            return
        self._push_undo()
        z.goal_x, z.goal_y, z.goal_yaw = gx, gy, gyaw
        self.redraw_canvas()

    def _pick_color(self):
        """Open a color chooser dialog to change the selected zone's display color."""
        if not (0 <= self.selected_idx < len(self.zones)):
            return
        z = self.zones[self.selected_idx]
        _, hex_col = colorchooser.askcolor(color=z.color, title='Area Color', parent=self)
        if hex_col:
            self._push_undo()
            z.color = hex_col
            self.color_btn.configure(text=f'  {hex_col}  ', bg=hex_col)
            self._refresh_zone_list()
            self.redraw_canvas()

    def _auto_safe_goal(self):
        """Relocate the selected zone's goal to an obstacle-free spot inside its polygon."""
        if not (0 <= self.selected_idx < len(self.zones)):
            return
        z = self.zones[self.selected_idx]
        self._push_undo()
        z.goal_x, z.goal_y = find_safe_goal_in_polygon(z.polygon, self.map_data, clearance_m=0.30)
        self._sync_form_from_selected()
        self.redraw_canvas()

    # --- Saving & navigation transitions ---

    def save_current_zones(self) -> bool:
        """Flush inspector edits and write all zones to the map's `.zones.yaml` file."""
        if self.map_info is None:
            return False
        self._apply_text_fields()
        self._apply_goal_fields()
        try:
            save_zones(
                self.map_info.zones_path,
                self.zones,
                map_yaml_path=self.map_info.yaml_path,
            )
        except Exception as exc:
            messagebox.showerror('Save Failed', f'Could not save areas:\n{exc}', parent=self)
            return False
        self._dirty = False
        self.map_info.has_zones_file = True
        self.map_info.zones = [z.copy() for z in self.zones]
        self.canvas_status.configure(
            text=f'Saved {len(self.zones)} area(s) to {os.path.basename(self.map_info.zones_path)}.'
        )
        return True

    def _back_clicked(self):
        """Prompt to save unsaved changes (if any) before returning to Step 1."""
        if self._dirty:
            ans = messagebox.askyesnocancel(
                'Unsaved Changes',
                'You have unsaved area changes. Save before going back?',
                parent=self,
            )
            if ans is None:
                return
            if ans:
                if not self.save_current_zones():
                    return
        self.on_back()

    def _continue_clicked(self):
        """Save zones if needed and advance to Step 3 (Navigation)."""
        if self.map_info is None:
            return
        if self.zones or self._dirty or self.map_info.has_zones_file:
            if not self.save_current_zones():
                return
        self.on_continue(self.map_info)


# --- Step 3: Navigation Launcher & Console (NavigationFrame) ---


class NavigationFrame(tk.Frame):
    """Step 3 screen: configure `traverse.launch.py`, start/stop navigation & quick commands."""

    def __init__(
        self,
        parent: tk.Misc,
        on_change_map: Callable[[], None],
        on_edit_areas: Callable[[], None],
    ):
        """Initialize launch configuration controls, quick-command bar, and live log console."""
        super().__init__(parent, bg=BG_DARK)
        self.on_change_map = on_change_map
        self.on_edit_areas = on_edit_areas

        self.map_info: Optional[SavedMapInfo] = None
        self.process: Optional[subprocess.Popen] = None
        self.cyd_process: Optional[subprocess.Popen] = None
        # Background stdout reader pushes log lines here; Tkinter polls and drains it on the main thread.
        self._log_queue: 'queue.Queue[str]' = queue.Queue()
        self._poll_job: Optional[str] = None
        self._zone_buttons: List[tk.Button] = []

        self._init_vars()
        self._build_ui()

    def _init_vars(self):
        """Create Tkinter variables for all launch flags and bind them to the live preview."""
        self.use_sim_var = tk.BooleanVar(value=True)
        self.headless_var = tk.BooleanVar(value=False)
        self.rviz_var = tk.BooleanVar(value=True)
        self.use_lidar_odom_var = tk.BooleanVar(value=True)
        self.lidar_odom_freq_var = tk.StringVar(value='10.0')
        self.world_var = tk.StringVar(value='')
        self.x_pose_var = tk.StringVar(value='0.0')
        self.y_pose_var = tk.StringVar(value='0.0')
        self.z_pose_var = tk.StringVar(value='0.01')
        self.auto_patrol_var = tk.BooleanVar(value=True)
        self.loop_patrol_var = tk.BooleanVar(value=True)
        self.waypoint_spacing_var = tk.StringVar(value='1.6')
        self.voice_control_var = tk.BooleanVar(value=True)
        self.voice_backend_var = tk.StringVar(value='auto')
        self.enable_mic_var = tk.BooleanVar(value=True)
        self.enable_tts_var = tk.BooleanVar(value=True)
        self.wake_word_var = tk.StringVar(value='')
        default_bridge = find_default_cyd_bridge()
        self.enable_cyd_var = tk.BooleanVar(value=os.path.isfile(default_bridge))
        self.cyd_ip_var = tk.StringVar(value='')
        self.cyd_cam_topic_var = tk.StringVar(value='/camera/image_raw')
        self.cyd_bridge_script_var = tk.StringVar(value=default_bridge)
        self.ros_setup_var = tk.StringVar(value=find_default_ros_setup())
        self.ws_setup_var = tk.StringVar(value=find_default_ws_setup())
        self.cmd_preview_var = tk.StringVar(value='')
        self.quick_cmd_var = tk.StringVar(value='')
        self.quick_thought_var = tk.StringVar(value='')
        self.quick_mood_var = tk.StringVar(value='thinking')

        for var in (
            self.use_sim_var,
            self.headless_var,
            self.rviz_var,
            self.use_lidar_odom_var,
            self.lidar_odom_freq_var,
            self.world_var,
            self.x_pose_var,
            self.y_pose_var,
            self.z_pose_var,
            self.auto_patrol_var,
            self.loop_patrol_var,
            self.waypoint_spacing_var,
            self.voice_control_var,
            self.voice_backend_var,
            self.enable_mic_var,
            self.enable_tts_var,
            self.wake_word_var,
            self.enable_cyd_var,
            self.cyd_ip_var,
            self.cyd_cam_topic_var,
            self.cyd_bridge_script_var,
            self.ros_setup_var,
            self.ws_setup_var,
        ):
            var.trace_add('write', lambda *_: self._update_controls_and_preview())

    def _build_ui(self):
        """Build the map banner, option cards, command preview, start/stop bar, quick bar, and log."""
        # Selected map summary banner
        summary = tk.Frame(self, bg=BG_PANEL, padx=12, pady=10)
        summary.pack(fill=tk.X, padx=14, pady=(10, 8))

        info_col = tk.Frame(summary, bg=BG_PANEL)
        info_col.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.summary_title = tk.Label(
            info_col,
            text='Selected Map: —',
            bg=BG_PANEL,
            fg=FG_TEXT,
            font=('TkDefaultFont', 11, 'bold'),
            anchor='w',
        )
        self.summary_title.pack(fill=tk.X)

        self.summary_sub = tk.Label(
            info_col,
            text='',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            anchor='w',
            font=('TkDefaultFont', 9),
        )
        self.summary_sub.pack(fill=tk.X)

        tk.Button(
            summary,
            text='Edit Areas',
            command=self._edit_areas_clicked,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=12,
            pady=5,
            cursor='hand2',
        ).pack(side=tk.RIGHT, padx=(6, 0))

        tk.Button(
            summary,
            text='Change Map',
            command=self._change_map_clicked,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=12,
            pady=5,
            cursor='hand2',
        ).pack(side=tk.RIGHT)

        # Options grid (2 columns)
        opts_row = tk.Frame(self, bg=BG_DARK)
        opts_row.pack(fill=tk.X, padx=14, pady=(0, 6))
        opts_row.columnconfigure(0, weight=1)
        opts_row.columnconfigure(1, weight=1)

        # Left card: Mode & Platform
        env_card = tk.LabelFrame(
            opts_row,
            text=' Environment & Platform ',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 9, 'bold'),
            padx=10,
            pady=8,
            relief=tk.GROOVE,
            bd=1,
        )
        env_card.grid(row=0, column=0, sticky='nsew', padx=(0, 6))

        mode_row = tk.Frame(env_card, bg=BG_PANEL)
        mode_row.pack(fill=tk.X, pady=(0, 6))
        for text, val in [('Simulation (Gazebo)', True), ('Real Hardware (RPi4)', False)]:
            tk.Radiobutton(
                mode_row,
                text=text,
                variable=self.use_sim_var,
                value=val,
                bg=BG_PANEL,
                fg=FG_TEXT,
                selectcolor=BG_INPUT,
                activebackground=BG_PANEL,
                activeforeground=FG_TEXT,
                cursor='hand2',
            ).pack(side=tk.LEFT, padx=(0, 14))

        self.rviz_cb = self._make_check(env_card, 'Launch RViz2 visualization', self.rviz_var)
        self.rviz_cb.pack(anchor='w', pady=1)

        self.headless_cb = self._make_check(
            env_card, 'Headless Gazebo (gzserver only, no GUI)', self.headless_var
        )
        self.headless_cb.pack(anchor='w', pady=1)

        hw_row = tk.Frame(env_card, bg=BG_PANEL)
        hw_row.pack(fill=tk.X, pady=(4, 0))
        self.lidar_odom_cb = self._make_check(
            hw_row, 'LiDAR Odometry (rf2o)', self.use_lidar_odom_var
        )
        self.lidar_odom_cb.pack(side=tk.LEFT)
        tk.Label(hw_row, text='Freq (Hz):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(10, 4)
        )
        self.lidar_freq_entry = tk.Entry(
            hw_row,
            textvariable=self.lidar_odom_freq_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.lidar_freq_entry.pack(side=tk.LEFT, ipady=1)

        world_row = tk.Frame(env_card, bg=BG_PANEL)
        world_row.pack(fill=tk.X, pady=(4, 0))
        tk.Label(world_row, text='World (blank=default):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        self.world_entry = tk.Entry(
            world_row,
            textvariable=self.world_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.world_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=1)
        self.world_browse_btn = tk.Button(
            world_row,
            text='Browse…',
            command=self._browse_world,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            cursor='hand2',
        )
        self.world_browse_btn.pack(side=tk.LEFT, padx=(6, 0))

        spawn_row = tk.Frame(env_card, bg=BG_PANEL)
        spawn_row.pack(fill=tk.X, pady=(4, 0))
        tk.Label(spawn_row, text='Spawn X/Y/Z (m):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        self.x_pose_entry = tk.Entry(
            spawn_row,
            textvariable=self.x_pose_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.x_pose_entry.pack(side=tk.LEFT, padx=(0, 4), ipady=1)
        self.y_pose_entry = tk.Entry(
            spawn_row,
            textvariable=self.y_pose_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.y_pose_entry.pack(side=tk.LEFT, padx=(0, 4), ipady=1)
        self.z_pose_entry = tk.Entry(
            spawn_row,
            textvariable=self.z_pose_var,
            width=6,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.z_pose_entry.pack(side=tk.LEFT, ipady=1)

        # Right card: Patrol & Voice
        nav_card = tk.LabelFrame(
            opts_row,
            text=' Patrol & Voice Control ',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 9, 'bold'),
            padx=10,
            pady=8,
            relief=tk.GROOVE,
            bd=1,
        )
        nav_card.grid(row=0, column=1, sticky='nsew', padx=(6, 0))

        patrol_row = tk.Frame(nav_card, bg=BG_PANEL)
        patrol_row.pack(fill=tk.X, pady=(0, 4))
        self._make_check(patrol_row, 'Auto Patrol', self.auto_patrol_var).pack(
            side=tk.LEFT, padx=(0, 10)
        )
        self.loop_cb = self._make_check(patrol_row, 'Loop Patrol', self.loop_patrol_var)
        self.loop_cb.pack(side=tk.LEFT, padx=(0, 10))
        tk.Label(patrol_row, text='Spacing (m):', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT)
        self.spacing_entry = tk.Entry(
            patrol_row,
            textvariable=self.waypoint_spacing_var,
            width=5,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.spacing_entry.pack(side=tk.LEFT, padx=(4, 0), ipady=1)

        voice_row1 = tk.Frame(nav_card, bg=BG_PANEL)
        voice_row1.pack(fill=tk.X, pady=2)
        self._make_check(voice_row1, 'Voice & Semantic Navigator', self.voice_control_var).pack(
            side=tk.LEFT
        )
        tk.Label(voice_row1, text='Backend:', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(10, 4)
        )
        self.backend_combo = ttk.Combobox(
            voice_row1,
            textvariable=self.voice_backend_var,
            values=('auto', 'vosk', 'faster_whisper', 'whisper', 'google', 'sphinx', 'none'),
            state='readonly',
            width=13,
        )
        self.backend_combo.pack(side=tk.LEFT)

        voice_row2 = tk.Frame(nav_card, bg=BG_PANEL)
        voice_row2.pack(fill=tk.X, pady=(4, 0))
        self.mic_cb = self._make_check(voice_row2, 'Microphone', self.enable_mic_var)
        self.mic_cb.pack(side=tk.LEFT, padx=(0, 10))
        self.tts_cb = self._make_check(voice_row2, 'TTS Speech', self.enable_tts_var)
        self.tts_cb.pack(side=tk.LEFT, padx=(0, 10))
        tk.Label(voice_row2, text='Wake word:', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT)
        self.wake_entry = tk.Entry(
            voice_row2,
            textvariable=self.wake_word_var,
            width=10,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.wake_entry.pack(side=tk.LEFT, padx=(4, 0), ipady=1)

        # Full-width card: ESP32 CYD Wi-Fi HUD Bridge
        cyd_card = tk.LabelFrame(
            self,
            text=' CYD Display HUD (Wi-Fi — Thoughts, Heading & Perception) ',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 9, 'bold'),
            padx=10,
            pady=6,
            relief=tk.GROOVE,
            bd=1,
        )
        cyd_card.pack(fill=tk.X, padx=14, pady=(0, 6))

        cyd_row = tk.Frame(cyd_card, bg=BG_PANEL)
        cyd_row.pack(fill=tk.X)

        self.cyd_cb = self._make_check(cyd_row, 'Stream to CYD HUD', self.enable_cyd_var)
        self.cyd_cb.pack(side=tk.LEFT, padx=(0, 12))

        tk.Label(cyd_row, text='CYD IP (blank=auto):', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 4)
        )
        self.cyd_ip_entry = tk.Entry(
            cyd_row,
            textvariable=self.cyd_ip_var,
            width=15,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.cyd_ip_entry.pack(side=tk.LEFT, padx=(0, 12), ipady=1)

        tk.Label(cyd_row, text='Camera Topic:', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 4)
        )
        self.cyd_cam_entry = tk.Entry(
            cyd_row,
            textvariable=self.cyd_cam_topic_var,
            width=20,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.cyd_cam_entry.pack(side=tk.LEFT, padx=(0, 10), ipady=1)

        self.cyd_status_lbl = tk.Label(
            cyd_row,
            text='',
            bg=BG_PANEL,
            fg=FG_MUTED,
            font=('TkDefaultFont', 9),
        )
        self.cyd_status_lbl.pack(side=tk.RIGHT)

        # ROS 2 setup & command preview bar
        cmd_box = tk.Frame(self, bg=BG_PANEL, padx=10, pady=6)
        cmd_box.pack(fill=tk.X, padx=14, pady=(0, 6))

        ros_row = tk.Frame(cmd_box, bg=BG_PANEL)
        ros_row.pack(fill=tk.X, pady=(0, 4))
        tk.Label(ros_row, text='ROS Setup:', bg=BG_PANEL, fg=FG_MUTED, width=10, anchor='w').pack(
            side=tk.LEFT
        )
        tk.Entry(
            ros_row,
            textvariable=self.ros_setup_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 10), ipady=1)
        tk.Label(ros_row, text='WS Setup:', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT, padx=(0, 4))
        tk.Entry(
            ros_row,
            textvariable=self.ws_setup_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=1)

        preview_row = tk.Frame(cmd_box, bg=BG_PANEL)
        preview_row.pack(fill=tk.X)
        tk.Label(preview_row, text='Command:', bg=BG_PANEL, fg=FG_MUTED, width=10, anchor='w').pack(
            side=tk.LEFT
        )
        tk.Entry(
            preview_row,
            textvariable=self.cmd_preview_var,
            state='readonly',
            readonlybackground=BG_INPUT,
            fg='#93c5fd',
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            font=('TkFixedFont', 9),
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2)
        tk.Button(
            preview_row,
            text='Copy',
            command=self._copy_command,
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=8,
            pady=2,
            cursor='hand2',
        ).pack(side=tk.LEFT, padx=(6, 0))

        # Start / Stop bar
        ctrl_bar = tk.Frame(self, bg=BG_DARK, pady=4)
        ctrl_bar.pack(fill=tk.X, padx=14)

        self.start_btn = tk.Button(
            ctrl_bar,
            text='▶  Start Navigation',
            command=self.start_navigation,
            bg=GREEN,
            fg='#ffffff',
            activebackground='#166534',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=20,
            pady=9,
            font=('TkDefaultFont', 11, 'bold'),
            cursor='hand2',
        )
        self.start_btn.pack(side=tk.LEFT, padx=(0, 8))

        self.stop_btn = tk.Button(
            ctrl_bar,
            text='■  Stop Navigation',
            command=self.stop_navigation,
            bg=RED,
            fg='#ffffff',
            activebackground='#991b1b',
            activeforeground='#ffffff',
            disabledforeground='#94a3b8',
            relief=tk.FLAT,
            padx=16,
            pady=9,
            font=('TkDefaultFont', 10, 'bold'),
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.stop_btn.pack(side=tk.LEFT, padx=(0, 12))

        self.status_badge = tk.Label(
            ctrl_bar,
            text='● Idle — ready to launch',
            bg=BG_DARK,
            fg=FG_MUTED,
            font=('TkDefaultFont', 10, 'bold'),
        )
        self.status_badge.pack(side=tk.LEFT)

        tk.Button(
            ctrl_bar,
            text='Clear Log',
            command=self._clear_log,
            bg=BG_PANEL,
            fg=FG_MUTED,
            activebackground=BG_HOVER,
            activeforeground=FG_TEXT,
            relief=tk.FLAT,
            padx=10,
            pady=5,
            cursor='hand2',
        ).pack(side=tk.RIGHT)

        # Quick Navigate Areas bar
        self.quick_bar = tk.LabelFrame(
            self,
            text=' Quick Send Commands (while navigation is running) ',
            bg=BG_PANEL,
            fg=ACCENT_LIGHT,
            font=('TkDefaultFont', 9, 'bold'),
            padx=10,
            pady=6,
            relief=tk.GROOVE,
            bd=1,
        )
        self.quick_bar.pack(fill=tk.X, padx=14, pady=(2, 6))

        self.zones_btn_row = tk.Frame(self.quick_bar, bg=BG_PANEL)
        self.zones_btn_row.pack(fill=tk.X, pady=(0, 4))

        custom_cmd_row = tk.Frame(self.quick_bar, bg=BG_PANEL)
        custom_cmd_row.pack(fill=tk.X)
        tk.Label(custom_cmd_row, text='Voice/Text Command:', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        self.quick_cmd_entry = tk.Entry(
            custom_cmd_row,
            textvariable=self.quick_cmd_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.quick_cmd_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2)
        self.quick_cmd_entry.bind('<Return>', lambda _e: self._send_custom_command())

        self.send_cmd_btn = tk.Button(
            custom_cmd_row,
            text='Send',
            command=self._send_custom_command,
            bg=ACCENT,
            fg='#ffffff',
            activebackground='#0369a1',
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=12,
            pady=3,
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.send_cmd_btn.pack(side=tk.LEFT, padx=(6, 6))

        self.patrol_all_btn = tk.Button(
            custom_cmd_row,
            text='Patrol All',
            command=lambda: self._publish_ros_topic('/kerfus/voice_command', 'start patrol'),
            bg=BG_HOVER,
            fg=FG_TEXT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=10,
            pady=3,
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.patrol_all_btn.pack(side=tk.LEFT, padx=(0, 4))

        self.stop_robot_btn = tk.Button(
            custom_cmd_row,
            text='Stop Robot',
            command=lambda: self._publish_ros_topic('/kerfus/voice_command', 'stop'),
            bg=AMBER,
            fg='#ffffff',
            activebackground='#b45309',
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=10,
            pady=3,
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.stop_robot_btn.pack(side=tk.LEFT)

        thought_row = tk.Frame(self.quick_bar, bg=BG_PANEL)
        thought_row.pack(fill=tk.X, pady=(6, 0))
        tk.Label(thought_row, text='CYD Thought:', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        self.quick_thought_entry = tk.Entry(
            thought_row,
            textvariable=self.quick_thought_var,
            bg=BG_INPUT,
            fg=FG_TEXT,
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.quick_thought_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2)
        self.quick_thought_entry.bind('<Return>', lambda _e: self._send_thought())

        tk.Label(thought_row, text='Mood:', bg=BG_PANEL, fg=FG_MUTED).pack(
            side=tk.LEFT, padx=(8, 4)
        )
        self.quick_mood_combo = ttk.Combobox(
            thought_row,
            textvariable=self.quick_mood_var,
            values=('thinking', 'happy', 'curious', 'alert', 'idle', 'sleepy'),
            state='readonly',
            width=10,
        )
        self.quick_mood_combo.pack(side=tk.LEFT, padx=(0, 6))

        self.send_thought_btn = tk.Button(
            thought_row,
            text='Send Thought',
            command=self._send_thought,
            bg=BG_HOVER,
            fg=ACCENT_LIGHT,
            activebackground=ACCENT,
            activeforeground='#ffffff',
            relief=tk.FLAT,
            padx=10,
            pady=3,
            state=tk.DISABLED,
            cursor='hand2',
        )
        self.send_thought_btn.pack(side=tk.LEFT)

        # Live log console
        self.log_text = scrolledtext.ScrolledText(
            self,
            bg=BG_INPUT,
            fg='#cbd5e1',
            insertbackground=FG_TEXT,
            relief=tk.FLAT,
            highlightthickness=1,
            highlightbackground=BORDER,
            font=('TkFixedFont', 9),
            height=11,
            state=tk.DISABLED,
        )
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=14, pady=(0, 12))

    def _make_check(self, parent: tk.Misc, text: str, var: tk.BooleanVar) -> tk.Checkbutton:
        """Create a dark-themed checkbox bound to `var`."""
        return tk.Checkbutton(
            parent,
            text=text,
            variable=var,
            bg=BG_PANEL,
            fg=FG_TEXT,
            selectcolor=BG_INPUT,
            activebackground=BG_PANEL,
            activeforeground=FG_TEXT,
            disabledforeground='#64748b',
            cursor='hand2',
        )

    def _browse_world(self):
        """Prompt the user to choose an optional Gazebo `.world` / `.sdf` / 3D mesh file."""
        cur = self.world_var.get().strip()
        default_worlds = os.path.join(
            find_repo_root(), 'ros2_ws', 'src', 'kerfus_nav', 'worlds'
        )
        if cur and os.path.isdir(os.path.dirname(os.path.abspath(os.path.expanduser(cur)))):
            initial = os.path.dirname(os.path.abspath(os.path.expanduser(cur)))
        elif os.path.isdir(default_worlds):
            initial = default_worlds
        else:
            initial = os.getcwd()
        chosen = filedialog.askopenfilename(
            parent=self,
            initialdir=initial,
            title='Select Gazebo World or 3D Map File',
            filetypes=WORLD_FILETYPES,
        )
        if chosen:
            self.world_var.set(os.path.abspath(chosen))

    def load_map(self, map_info: SavedMapInfo):
        """Bind `map_info` to this screen, reload latest `.zones.yaml`, and refresh buttons/preview."""
        self.map_info = map_info
        # Reload latest zones from disk in case they were just edited
        if os.path.isfile(map_info.zones_path):
            map_info.zones = load_zones(map_info.zones_path)
            map_info.has_zones_file = True

        # Restore linked Gazebo world & spawn pose saved alongside this map (if any)
        world_meta = load_map_world_meta(map_info.yaml_path)
        self.world_var.set(world_meta['world'])
        self.x_pose_var.set(f'{world_meta["x_pose"]:g}')
        self.y_pose_var.set(f'{world_meta["y_pose"]:g}')
        self.z_pose_var.set(f'{world_meta["z_pose"]:g}')

        self.summary_title.configure(text=f'Selected Map: {map_info.name}  ({map_info.world_size_str})')
        if map_info.has_areas:
            names = ', '.join(z.name for z in map_info.zones)
            self.summary_sub.configure(
                text=f'Semantic Areas ({map_info.zone_count}): {names}',
                fg=GREEN_LIGHT,
            )
        else:
            self.summary_sub.configure(
                text='No semantic areas defined — Nav2 will traverse the whole mapped area.',
                fg=AMBER_LIGHT,
            )

        self._rebuild_zone_buttons()
        self._update_controls_and_preview()

    def _rebuild_zone_buttons(self):
        """Recreate one-click 'Go to <area>' buttons matching the map's defined zones."""
        for w in self.zones_btn_row.winfo_children():
            w.destroy()
        self._zone_buttons.clear()

        if self.map_info is None or not self.map_info.zones:
            tk.Label(
                self.zones_btn_row,
                text='No named areas defined for this map.',
                bg=BG_PANEL,
                fg=FG_MUTED,
                font=('TkDefaultFont', 9),
            ).pack(side=tk.LEFT)
            return

        running = self.is_running()
        for zone in self.map_info.zones:
            btn = tk.Button(
                self.zones_btn_row,
                text=f'Go to {zone.name}',
                command=lambda z=zone: self._navigate_to_zone(z),
                bg=BG_HOVER,
                fg=zone.color,
                activebackground=ACCENT,
                activeforeground='#ffffff',
                relief=tk.FLAT,
                padx=10,
                pady=3,
                font=('TkDefaultFont', 9, 'bold'),
                state=tk.NORMAL if running else tk.DISABLED,
                cursor='hand2',
            )
            btn.pack(side=tk.LEFT, padx=(0, 6), pady=2)
            self._zone_buttons.append(btn)

    def current_options(self) -> NavigationOptions:
        """Read all UI option widgets into a `NavigationOptions` dataclass."""
        try:
            spacing = float(self.waypoint_spacing_var.get())
        except ValueError:
            spacing = 1.6
        try:
            lidar_freq = float(self.lidar_odom_freq_var.get())
        except ValueError:
            lidar_freq = 10.0
        try:
            x_pose = float(self.x_pose_var.get())
        except ValueError:
            x_pose = 0.0
        try:
            y_pose = float(self.y_pose_var.get())
        except ValueError:
            y_pose = 0.0
        try:
            z_pose = float(self.z_pose_var.get())
        except ValueError:
            z_pose = 0.01

        return NavigationOptions(
            use_sim=bool(self.use_sim_var.get()),
            headless=bool(self.headless_var.get()),
            rviz=bool(self.rviz_var.get()),
            use_lidar_odom=bool(self.use_lidar_odom_var.get()),
            lidar_odom_freq=lidar_freq,
            world=self.world_var.get().strip(),
            x_pose=x_pose,
            y_pose=y_pose,
            z_pose=z_pose,
            auto_patrol=bool(self.auto_patrol_var.get()),
            loop_patrol=bool(self.loop_patrol_var.get()),
            waypoint_spacing_m=spacing,
            voice_control=bool(self.voice_control_var.get()),
            voice_backend=self.voice_backend_var.get(),
            enable_microphone=bool(self.enable_mic_var.get()),
            enable_tts=bool(self.enable_tts_var.get()),
            wake_word=self.wake_word_var.get().strip(),
            enable_cyd_hud=bool(self.enable_cyd_var.get()),
            cyd_ip=self.cyd_ip_var.get().strip(),
            cyd_camera_topic=self.cyd_cam_topic_var.get().strip() or '/camera/image_raw',
            cyd_bridge_script=self.cyd_bridge_script_var.get().strip(),
            ros_setup=self.ros_setup_var.get().strip(),
            ws_setup=self.ws_setup_var.get().strip(),
        )

    def _update_controls_and_preview(self):
        """Enable/disable dependent option widgets and refresh the shell command preview."""
        use_sim = bool(self.use_sim_var.get())
        sim_state = tk.NORMAL if use_sim else tk.DISABLED
        self.headless_cb.configure(state=sim_state)
        self.world_entry.configure(state=sim_state)
        self.world_browse_btn.configure(state=sim_state)
        self.x_pose_entry.configure(state=sim_state)
        self.y_pose_entry.configure(state=sim_state)
        self.z_pose_entry.configure(state=sim_state)
        self.lidar_odom_cb.configure(state=tk.DISABLED if use_sim else tk.NORMAL)
        lidar_freq_state = (
            tk.NORMAL if (not use_sim and self.use_lidar_odom_var.get()) else tk.DISABLED
        )
        self.lidar_freq_entry.configure(state=lidar_freq_state)

        patrol = bool(self.auto_patrol_var.get())
        self.loop_cb.configure(state=tk.NORMAL if patrol else tk.DISABLED)
        self.spacing_entry.configure(state=tk.NORMAL if patrol else tk.DISABLED)

        voice = bool(self.voice_control_var.get())
        self.backend_combo.configure(state='readonly' if voice else tk.DISABLED)
        self.mic_cb.configure(state=tk.NORMAL if voice else tk.DISABLED)
        self.tts_cb.configure(state=tk.NORMAL if voice else tk.DISABLED)
        self.wake_entry.configure(state=tk.NORMAL if voice else tk.DISABLED)

        cyd_on = bool(self.enable_cyd_var.get())
        self.cyd_ip_entry.configure(state=tk.NORMAL if cyd_on else tk.DISABLED)
        self.cyd_cam_entry.configure(state=tk.NORMAL if cyd_on else tk.DISABLED)
        bridge_path = self.cyd_bridge_script_var.get().strip()
        if not cyd_on:
            self.cyd_status_lbl.configure(text='Disabled', fg=FG_MUTED)
        elif self.cyd_process is not None and self.cyd_process.poll() is None:
            self.cyd_status_lbl.configure(text='● Streaming', fg=GREEN_LIGHT)
        elif os.path.isfile(bridge_path):
            self.cyd_status_lbl.configure(text='Bridge ready', fg=GREEN_LIGHT)
        else:
            self.cyd_status_lbl.configure(text='Bridge script not found', fg=AMBER_LIGHT)

        if self.map_info is not None:
            args = build_traverse_launch_args(
                self.map_info.yaml_path,
                self.map_info.zones_path if self.map_info.has_zones_file else '',
                self.current_options(),
            )
            self.cmd_preview_var.set(' '.join(shlex.quote(a) for a in args))

    def _copy_command(self):
        """Copy the generated `ros2 launch ...` command string to the system clipboard."""
        cmd = self.cmd_preview_var.get()
        if cmd:
            self.clipboard_clear()
            self.clipboard_append(cmd)
            self._append_log('[QuickStart] Launch command copied to clipboard.\n')

    # --- Process execution & logging ---

    def is_running(self) -> bool:
        """Return True if the ROS 2 navigation subprocess is currently alive."""
        return self.process is not None and self.process.poll() is None

    def _set_running_ui(self, running: bool, status_text: str, status_color: str):
        """Toggle Start/Stop buttons, status badge, and live quick-command buttons."""
        self.start_btn.configure(state=tk.DISABLED if running else tk.NORMAL)
        self.stop_btn.configure(state=tk.NORMAL if running else tk.DISABLED)
        self.status_badge.configure(text=status_text, fg=status_color)

        cmd_state = tk.NORMAL if running else tk.DISABLED
        self.send_cmd_btn.configure(state=cmd_state)
        self.send_thought_btn.configure(state=cmd_state)
        self.patrol_all_btn.configure(state=cmd_state)
        self.stop_robot_btn.configure(state=cmd_state)
        for btn in self._zone_buttons:
            btn.configure(state=cmd_state)

    def start_navigation(self):
        """Spawn `ros2 launch kerfus_nav traverse.launch.py` and start streaming its logs."""
        if self.map_info is None or self.is_running():
            return

        opts = self.current_options()
        if opts.use_sim and opts.world:
            abs_world = os.path.abspath(os.path.expanduser(opts.world))
            if not os.path.isfile(abs_world):
                messagebox.showerror(
                    'World File Not Found',
                    f'Selected Gazebo world file does not exist:\n{abs_world}',
                    parent=self,
                )
                return
        if opts.use_sim:
            save_map_world_meta(
                self.map_info.yaml_path, opts.world, opts.x_pose, opts.y_pose, opts.z_pose
            )

        launch_args = build_traverse_launch_args(
            self.map_info.yaml_path,
            self.map_info.zones_path if self.map_info.has_zones_file else '',
            opts,
        )
        shell_cmd = build_ros_shell_command(launch_args, opts.ros_setup, opts.ws_setup)

        self._append_log(f'\n=== Starting Kerfus Navigation ({self.map_info.name}) ===\n')
        self._append_log(f'$ {shell_cmd}\n\n')

        try:
            # `start_new_session=True` places `ros2 launch` and all child nodes
            # into a dedicated process group so Stop can signal the entire tree.
            self.process = subprocess.Popen(
                ['bash', '-c', shell_cmd],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except Exception as exc:
            messagebox.showerror('Launch Error', f'Failed to start navigation:\n{exc}', parent=self)
            self._append_log(f'[ERROR] {exc}\n')
            return

        self._set_running_ui(True, f'● Running (PID {self.process.pid})', GREEN_LIGHT)

        # Read blocking subprocess stdout in a daemon thread; UI updates happen via `_schedule_log_poll`.
        reader = threading.Thread(target=self._read_process_output, args=(self.process,), daemon=True)
        reader.start()

        # Optionally launch the Wi-Fi CYD HUD bridge alongside navigation
        if opts.enable_cyd_hud:
            self._start_cyd_bridge(opts)

        self._update_controls_and_preview()
        self._schedule_log_poll()

    def _start_cyd_bridge(self, opts: NavigationOptions):
        """Spawn `kerfus_cyd_bridge.py` in a sourced ROS 2 shell to feed the ESP32 CYD HUD."""
        bridge_script = opts.cyd_bridge_script
        if not bridge_script or not os.path.isfile(bridge_script):
            self._append_log(
                f'[CYD] Bridge script not found at {bridge_script!r} — skipping CYD HUD stream.\n'
            )
            return

        zones_yaml = (
            self.map_info.zones_path
            if (self.map_info is not None and self.map_info.has_zones_file)
            else ''
        )
        bridge_args = build_cyd_bridge_args(bridge_script, zones_yaml, opts)
        bridge_shell = build_ros_shell_command(bridge_args, opts.ros_setup, opts.ws_setup)
        self._append_log(f'[CYD] Starting HUD bridge: {" ".join(shlex.quote(a) for a in bridge_args)}\n')
        try:
            self.cyd_process = subprocess.Popen(
                ['bash', '-c', bridge_shell],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except Exception as exc:
            self._append_log(f'[CYD ERROR] Failed to start CYD bridge: {exc}\n')
            self.cyd_process = None
            return

        threading.Thread(
            target=self._read_cyd_output,
            args=(self.cyd_process,),
            daemon=True,
        ).start()

    def _read_cyd_output(self, proc: subprocess.Popen):
        """Worker thread: forward CYD bridge output lines into the shared UI log queue."""
        try:
            if proc.stdout is not None:
                for line in proc.stdout:
                    self._log_queue.put(f'[CYD] {line}')
        except Exception as exc:
            self._log_queue.put(f'[CYD reader error] {exc}\n')
        finally:
            code = proc.wait()
            self._log_queue.put(f'[CYD] Bridge exited (code {code})\n')

    def _terminate_process_group(self, proc: Optional[subprocess.Popen]):
        """Gracefully terminate a process group (SIGINT -> SIGTERM -> SIGKILL)."""
        terminate_process_group(proc)

    def _read_process_output(self, proc: subprocess.Popen):
        """Worker thread: read combined stdout/stderr lines and enqueue them for the UI."""
        try:
            if proc.stdout is not None:
                for line in proc.stdout:
                    self._log_queue.put(line)
        except Exception as exc:
            self._log_queue.put(f'[Reader error] {exc}\n')
        finally:
            code = proc.wait()
            self._log_queue.put(f'\n=== Navigation exited (code {code}) ===\n')

    def _schedule_log_poll(self):
        """Main-thread timer (`after`) that drains queued log output and detects process exit."""
        # Tkinter widgets must only be touched from the main thread, so we poll at ~8 Hz.
        self._drain_log_queue()
        if self.is_running():
            self._poll_job = self.after(120, self._schedule_log_poll)
        else:
            if self.process is not None:
                rc = self.process.poll()
                if rc is not None:
                    self._drain_log_queue()
                    # Treat 0, -2 (SIGINT), and 130 (128+SIGINT) as clean user-requested stops.
                    color = FG_MUTED if rc in (0, -2, 130) else RED_LIGHT
                    self._set_running_ui(False, f'● Stopped (exit {rc})', color)
                    self.process = None
                    if self.cyd_process is not None and self.cyd_process.poll() is None:
                        cyd_proc = self.cyd_process
                        self.cyd_process = None
                        threading.Thread(
                            target=self._terminate_process_group, args=(cyd_proc,), daemon=True
                        ).start()
                    else:
                        self.cyd_process = None
                    self._update_controls_and_preview()

    def _drain_log_queue(self):
        """Flush all currently queued log lines into the scrolled text widget in one batch."""
        chunks: List[str] = []
        try:
            while True:
                chunks.append(self._log_queue.get_nowait())
        except queue.Empty:
            pass
        if chunks:
            self._append_log(''.join(chunks))

    def _append_log(self, text: str):
        """Append `text` to the read-only log console and auto-scroll to the bottom."""
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, text)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _clear_log(self):
        """Clear all text from the live log console."""
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete('1.0', tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def stop_navigation(self, blocking: bool = False):
        """Gracefully shut down the navigation and CYD bridge process groups."""
        if not self.is_running() or self.process is None:
            return
        proc = self.process
        cyd_proc = self.cyd_process
        self.cyd_process = None
        self._append_log('\n[QuickStart] Stopping navigation (SIGINT)...\n')
        self.status_badge.configure(text='● Stopping…', fg=AMBER_LIGHT)

        def _terminate():
            # Send signals to the whole process group (via `os.killpg`) so Gazebo,
            # RViz2, the CYD bridge, and all Nav2 nodes shut down cleanly.
            self._terminate_process_group(cyd_proc)
            self._terminate_process_group(proc)

        if blocking:
            _terminate()
        else:
            # Run the wait/escalation off the main thread so the UI stays responsive while stopping.
            threading.Thread(target=_terminate, daemon=True).start()

    # --- Quick ROS 2 command publishing ---

    def _navigate_to_zone(self, zone: MapZone):
        """Send Kerfus to `zone` via `/kerfus/voice_command`, or directly via `/goal_pose`."""
        if not self.is_running():
            return
        if self.voice_control_var.get():
            self._publish_ros_topic('/kerfus/voice_command', f'go to {zone.name}')
            return
        # Fallback when voice_navigator is disabled: convert 2D yaw to a Z-axis
        # quaternion (x=0, y=0, z=sin(yaw/2), w=cos(yaw/2)) and publish to `/goal_pose`.
        opts = self.current_options()
        qz = math.sin(float(zone.goal_yaw) / 2.0)
        qw = math.cos(float(zone.goal_yaw) / 2.0)
        pose_payload = yaml.safe_dump(
            {
                'header': {'frame_id': 'map'},
                'pose': {
                    'position': {'x': float(zone.goal_x), 'y': float(zone.goal_y), 'z': 0.0},
                    'orientation': {'x': 0.0, 'y': 0.0, 'z': qz, 'w': qw},
                },
            },
            default_flow_style=True,
        ).strip()
        cmd = ['ros2', 'topic', 'pub', '--once', '/goal_pose', 'geometry_msgs/msg/PoseStamped', pose_payload]
        shell_cmd = build_ros_shell_command(cmd, opts.ros_setup, opts.ws_setup)
        self._append_log(
            f'[Command] /goal_pose -> {zone.name} ({zone.goal_x:.2f}, {zone.goal_y:.2f})\n'
        )
        threading.Thread(
            target=lambda: subprocess.run(['bash', '-c', shell_cmd], capture_output=True, text=True, timeout=10.0),
            daemon=True,
        ).start()

    def _send_custom_command(self):
        """Publish the user's typed text command to `/kerfus/voice_command`."""
        text = self.quick_cmd_var.get().strip()
        if not text:
            return
        self.quick_cmd_var.set('')
        self._publish_ros_topic('/kerfus/voice_command', text)

    def _send_thought(self):
        """Publish a thought + mood JSON payload to `/kerfus/thought` for the CYD HUD."""
        text = self.quick_thought_var.get().strip()
        if not text:
            return
        mood = self.quick_mood_var.get().strip() or 'thinking'
        self.quick_thought_var.set('')
        payload = json.dumps({'thought': text, 'mood': mood})
        self._publish_ros_topic('/kerfus/thought', payload)

    def _publish_ros_topic(self, topic: str, data: str):
        """Publish a one-shot `std_msgs/msg/String` message using `ros2 topic pub` in a worker thread."""
        if not self.is_running():
            return
        opts = self.current_options()
        yaml_payload = yaml.safe_dump({'data': data}, default_flow_style=True).strip()
        cmd = [
            'ros2',
            'topic',
            'pub',
            '--once',
            topic,
            'std_msgs/msg/String',
            yaml_payload,
        ]
        shell_cmd = build_ros_shell_command(cmd, opts.ros_setup, opts.ws_setup)
        self._append_log(f'[Command] {topic} -> "{data}"\n')

        def _run():
            try:
                res = subprocess.run(
                    ['bash', '-c', shell_cmd],
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                )
                if res.returncode != 0 and res.stderr.strip():
                    self._log_queue.put(f'[Command error] {res.stderr.strip()}\n')
            except Exception as exc:
                self._log_queue.put(f'[Command error] {exc}\n')

        threading.Thread(target=_run, daemon=True).start()

    def _confirm_if_running(self, action_label: str) -> bool:
        """Ask before leaving Step 3 while navigation is running; stop it if confirmed."""
        if not self.is_running():
            return True
        ans = messagebox.askyesno(
            'Navigation Running',
            f'Navigation is currently running. Stop navigation and {action_label}?',
            parent=self,
        )
        if ans:
            self.stop_navigation(blocking=True)
            return True
        return False

    def _change_map_clicked(self):
        """Return to Step 1 (stopping navigation first if running)."""
        if self._confirm_if_running('select another map'):
            self.on_change_map()

    def _edit_areas_clicked(self):
        """Open Step 2 to edit areas for the active map (stopping navigation first if running)."""
        if self._confirm_if_running('edit areas'):
            self.on_edit_areas()


# --- Main Wizard Window & CLI Entrypoint ---


class KerfusQuickStartApp:
    """Main Tkinter window coordinating the 3-step Kerfus Quick Start flow."""

    def __init__(self, root: tk.Tk, maps_dir: Optional[str] = None):
        """Configure the window, build all 3 wizard screens, and display Step 1."""
        self.root = root
        self.maps_dir = os.path.abspath(maps_dir) if maps_dir else find_default_maps_dir()
        self.current_step: int = 1
        self.active_map: Optional[SavedMapInfo] = None

        self.root.title('Kerfus Quick Start — Map, Areas & Navigation')
        self.root.geometry('1120x740')
        self.root.minsize(920, 620)
        self.root.configure(bg=BG_DARK)

        self._configure_ttk_styles()
        self._build_layout()
        self._bind_shortcuts()
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        self.show_step(1)

    def _configure_ttk_styles(self):
        """Apply dark theme colors to ttk widgets (`Treeview` and `Combobox`)."""
        style = ttk.Style(self.root)
        try:
            style.theme_use('clam')
        except tk.TclError:
            pass
        style.configure(
            'Kerfus.Treeview',
            background=BG_INPUT,
            foreground=FG_TEXT,
            fieldbackground=BG_INPUT,
            rowheight=28,
            borderwidth=0,
        )
        style.configure(
            'Kerfus.Treeview.Heading',
            background=BG_HOVER,
            foreground=FG_TEXT,
            relief='flat',
            font=('TkDefaultFont', 9, 'bold'),
        )
        style.map(
            'Kerfus.Treeview',
            background=[('selected', ACCENT)],
            foreground=[('selected', '#ffffff')],
        )
        style.configure(
            'TCombobox',
            fieldbackground=BG_INPUT,
            background=BG_HOVER,
            foreground=FG_TEXT,
        )

    def _build_layout(self):
        """Create the top step-indicator header and stack all three wizard frames."""
        # Header with title & 3-step indicator
        header = tk.Frame(self.root, bg=BG_PANEL, padx=16, pady=10)
        header.pack(fill=tk.X)

        tk.Label(
            header,
            text='Kerfus Quick Start',
            bg=BG_PANEL,
            fg='#ffffff',
            font=('TkDefaultFont', 13, 'bold'),
        ).pack(side=tk.LEFT)

        steps_box = tk.Frame(header, bg=BG_PANEL)
        steps_box.pack(side=tk.RIGHT)

        self._step_labels: Dict[int, tk.Label] = {}
        step_defs = [
            (1, '1. Select Map'),
            (2, '2. Define Areas'),
            (3, '3. Start Navigation'),
        ]
        for idx, (step_num, text) in enumerate(step_defs):
            if idx > 0:
                tk.Label(steps_box, text='  →  ', bg=BG_PANEL, fg=FG_MUTED).pack(side=tk.LEFT)
            lbl = tk.Label(
                steps_box,
                text=text,
                bg=BG_PANEL,
                fg=FG_MUTED,
                padx=10,
                pady=4,
                font=('TkDefaultFont', 9, 'bold'),
            )
            lbl.pack(side=tk.LEFT)
            self._step_labels[step_num] = lbl

        tk.Frame(self.root, bg=BORDER, height=1).pack(fill=tk.X)

        # Page container: all screens occupy the same geometry and switch via `tkraise()`.
        self.container = tk.Frame(self.root, bg=BG_DARK)
        self.container.pack(fill=tk.BOTH, expand=True)

        self.map_select_frame = MapSelectFrame(
            self.container,
            maps_dir=self.maps_dir,
            on_continue=self._handle_map_selected,
            on_create_map=self._open_create_map,
        )
        self.create_map_frame = CreateMapFrame(
            self.container,
            maps_dir=self.maps_dir,
            on_back=self._go_back_from_create_map,
            on_map_created=self._handle_map_created,
        )
        self.area_editor_frame = AreaEditorFrame(
            self.container,
            on_back=self._go_back_to_maps,
            on_continue=self._handle_areas_ready,
        )
        self.nav_frame = NavigationFrame(
            self.container,
            on_change_map=self._go_back_to_maps,
            on_edit_areas=self._go_edit_areas,
        )

        for frame in (
            self.map_select_frame,
            self.create_map_frame,
            self.area_editor_frame,
            self.nav_frame,
        ):
            frame.place(relx=0, rely=0, relwidth=1, relheight=1)

    def _bind_shortcuts(self):
        """Register global keyboard shortcuts (forwarded to Step 2 when active)."""
        self.root.bind('<Control-z>', self._on_ctrl_z)
        self.root.bind('<Control-s>', self._on_ctrl_s)
        self.root.bind('<Escape>', self._on_escape)
        self.root.bind('<Return>', self._on_return)

    def _on_ctrl_z(self, _event=None):
        """Undo the last area edit when on Step 2."""
        if self.current_step == 2:
            self.area_editor_frame.undo()

    def _on_ctrl_s(self, _event=None):
        """Save the active map's areas when on Step 2."""
        if self.current_step == 2:
            self.area_editor_frame.save_current_zones()

    def _on_escape(self, _event=None):
        """Cancel an in-progress shape draft when on Step 2."""
        if self.current_step == 2:
            self.area_editor_frame.handle_key_escape()

    def _on_return(self, event=None):
        """Finish an in-progress polygon on Enter unless focus is inside a text widget."""
        if self.current_step == 2:
            if event is not None and isinstance(event.widget, (tk.Entry, tk.Text)):
                return
            self.area_editor_frame.handle_key_return()

    def show_step(self, step: int):
        """Bring wizard step `1`, `2`, or `3` to the front and update header badges."""
        self.current_step = step
        self._step_labels[1].configure(text='1. Select Map')
        for s_num, lbl in self._step_labels.items():
            if s_num == step:
                lbl.configure(bg=ACCENT, fg='#ffffff')
            elif s_num < step:
                lbl.configure(bg=BG_HOVER, fg=GREEN_LIGHT)
            else:
                lbl.configure(bg=BG_PANEL, fg=FG_MUTED)

        frames = {
            1: self.map_select_frame,
            2: self.area_editor_frame,
            3: self.nav_frame,
        }
        frames[step].tkraise()

    def show_create_map(self):
        """Bring the Create New Map (SLAM) screen to the front and update header badges."""
        self.current_step = 0
        self._step_labels[1].configure(text='1. Create Map', bg=GREEN, fg='#ffffff')
        for s_num in (2, 3):
            self._step_labels[s_num].configure(bg=BG_PANEL, fg=FG_MUTED)
        self.create_map_frame.tkraise()

    def _open_create_map(self, maps_dir: str):
        """Open the SLAM map creator pre-populated with `maps_dir`."""
        self.create_map_frame.prepare(maps_dir)
        self.show_create_map()

    def _go_back_from_create_map(self, created_yaml: Optional[str] = None):
        """Return from Create New Map to Step 1, selecting the new map if one was saved."""
        if created_yaml and os.path.isfile(created_yaml):
            parent_dir = os.path.dirname(os.path.abspath(created_yaml))
            self.map_select_frame.maps_dir = parent_dir
            self.map_select_frame.dir_var.set(parent_dir)
            self.map_select_frame.refresh_maps(select_yaml=created_yaml)
        else:
            self.map_select_frame.refresh_maps()
        self.show_step(1)

    def _handle_map_created(self, map_info: SavedMapInfo):
        """Refresh Step 1 with the newly created map and advance directly to Step 2 (Area Editor)."""
        parent_dir = os.path.dirname(os.path.abspath(map_info.yaml_path))
        self.map_select_frame.maps_dir = parent_dir
        self.map_select_frame.dir_var.set(parent_dir)
        self.map_select_frame.refresh_maps(select_yaml=map_info.yaml_path)
        self.active_map = map_info
        self.area_editor_frame.load_map(map_info)
        self.show_step(2)

    def _handle_map_selected(self, map_info: SavedMapInfo):
        """Route Step 1 selection to Step 2 (editor) or Step 3 (navigation) based on existing areas."""
        self.active_map = map_info
        if map_info.has_areas:
            choice = ask_edit_existing_areas(self.root, map_info)
            if choice == 'cancel':
                return
            if choice == 'edit':
                self.area_editor_frame.load_map(map_info)
                self.show_step(2)
                return
            # choice == 'navigate'
            self.nav_frame.load_map(map_info)
            self.show_step(3)
        else:
            self.area_editor_frame.load_map(map_info)
            self.show_step(2)

    def _handle_areas_ready(self, map_info: SavedMapInfo):
        """Transition from Step 2 (editor) to Step 3 (navigation) after saving areas."""
        self.active_map = map_info
        self.nav_frame.load_map(map_info)
        self.show_step(3)

    def _go_back_to_maps(self):
        """Return to Step 1 and re-select the previously active map."""
        prev_yaml = self.active_map.yaml_path if self.active_map else None
        self.map_select_frame.refresh_maps(select_yaml=prev_yaml)
        self.show_step(1)

    def _go_edit_areas(self):
        """Jump from Step 3 back to Step 2 to modify the active map's areas."""
        if self.active_map is not None:
            self.area_editor_frame.load_map(self.active_map)
            self.show_step(2)

    def _on_close(self):
        """Prompt before closing if navigation or mapping is still running, stopping on confirm."""
        running_nav = self.nav_frame.is_running()
        running_map = self.create_map_frame.is_running()
        if running_nav or running_map:
            active_label = (
                'SLAM mapping' if running_map and not running_nav else 'Navigation'
            )
            if running_nav and running_map:
                active_label = 'Navigation and SLAM mapping'
            ans = messagebox.askyesno(
                'Exit Quick Start',
                f'{active_label} is currently running. Stop and close?',
                parent=self.root,
            )
            if not ans:
                return
            if running_nav:
                self.nav_frame.stop_navigation(blocking=True)
            if running_map:
                self.create_map_frame.stop_mapping(blocking=True)
        self.root.destroy()


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Parse CLI arguments and launch the Tkinter Quick Start Wizard."""
    parser = argparse.ArgumentParser(
        description='Kerfus Tkinter Quick Start: select or create map, define/edit areas, start navigation.'
    )
    parser.add_argument(
        '--maps-dir',
        default='',
        help='Directory containing saved ROS 2 map .yaml files (default: auto-detected maps/)',
    )
    args = parser.parse_args(argv)

    root = tk.Tk()
    KerfusQuickStartApp(root, maps_dir=args.maps_dir or None)
    root.mainloop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
