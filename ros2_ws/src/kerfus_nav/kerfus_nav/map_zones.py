#!/usr/bin/env python3
"""Semantic map areas (zones), occupancy-map coordinate utilities, and voice command matching.

Each ROS 2 map (`<name>.yaml` + `<name>.pgm`) can have a companion semantic zones
file (`<name>.zones.yaml`) describing named rooms/areas, aliases, free-text
descriptions, polygon boundaries, and Nav2 target goal poses.

How this script works:
1. Map & Zone I/O: Loads ROS 2 occupancy maps (`.yaml` + `.pgm`/`.png`) and
   companion `.zones.yaml` files into `OccupancyMapData` and `MapZone` objects,
   and converts between image pixels and ROS `map`-frame world meters.
2. Geometry & Safe Goals: Provides 2D polygon utilities (point-in-polygon,
   area, centroid) and a clearance-aware breadth-first search to pick an
   obstacle-free Nav2 goal inside a zone.
3. Natural-Language Matching: Normalizes spoken or typed text, enforces an
   optional wake word, classifies control/patrol/navigation intents, and
   scores candidate zones by name, alias, and description keywords to return
   a structured `VoiceCommandResult`.
"""

from collections import deque
from dataclasses import dataclass, field
import difflib
import math
import os
import re
from typing import Any, Dict, List, Optional, Sequence, Tuple
import yaml

import numpy as np
from PIL import Image


# --- Constants & Text-Normalization Patterns ---

DEFAULT_ZONE_COLORS = [
    '#38bdf8',  # sky blue
    '#4ade80',  # green
    '#fb923c',  # orange
    '#c084fc',  # purple
    '#f472b6',  # pink
    '#facc15',  # yellow
    '#2dd4bf',  # teal
    '#f87171',  # coral red
]

# Filler words ignored when comparing descriptive tokens so matching focuses on meaningful nouns/adjectives.
STOP_WORDS = {
    'a', 'an', 'the', 'to', 'at', 'in', 'on', 'into', 'over', 'by', 'near',
    'for', 'of', 'with', 'from', 'that', 'this', 'there', 'here', 'where',
    'is', 'are', 'my', 'our', 'your', 'me', 'us', 'you', 'it', 'please',
    'hey', 'hi', 'hello', 'ok', 'okay', 'robot', 'kerfus', 'can', 'could',
    'would', 'will', 'just', 'now', 'right', 'area', 'zone', 'room', 'place',
    'spot', 'location', 'point', 'section', 'way', 'back',
}

# Leading conversational / navigation phrases stripped before matching a destination name.
NAV_PREFIX_PATTERNS = [
    r'^(?:hey|hi|ok|okay)\s+',
    r'^(?:kerfus|robot)\s+',
    r'^(?:please\s+)?(?:can\s+you\s+|could\s+you\s+)?',
    r'^(?:go|drive|move|head|navigate|travel|walk|roll|come|return|get)\s+(?:back\s+)?(?:over\s+)?(?:to|into|toward|towards|at)?\s*',
    r'^(?:take|bring|lead|guide)\s+(?:me|us|this|it)\s+(?:over\s+)?(?:to|into)?\s*',
    r'^(?:send|move)\s+(?:the\s+)?(?:robot|kerfus)\s+(?:to|into)?\s*',
    r'^(?:visit|enter|reach|find)\s+',
    r'^(?:the|a|an|my|our)\s+',
]


# --- Path & Identifier Helpers ---

def slugify(text: str) -> str:
    """Convert a human-readable zone name into a lowercase snake_case identifier."""
    slug = re.sub(r'[^a-z0-9]+', '_', (text or '').strip().lower()).strip('_')
    return slug or 'area'


def default_zones_path_for_map(map_yaml_path: str) -> str:
    """Return `<prefix>.zones.yaml` next to `<prefix>.yaml`."""
    base, ext = os.path.splitext(map_yaml_path)
    if ext.lower() in ('.yaml', '.yml'):
        return f'{base}.zones.yaml'
    return f'{map_yaml_path}.zones.yaml'


# --- Data Models: Semantic Zones & Occupancy Maps ---

@dataclass
class MapZone:
    """Describes a labeled area on a ROS 2 occupancy map."""

    id: str
    name: str
    description: str = ''
    aliases: List[str] = field(default_factory=list)
    color: str = '#38bdf8'
    polygon: List[Tuple[float, float]] = field(default_factory=list)
    goal_x: float = 0.0
    goal_y: float = 0.0
    goal_yaw: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        """Serialize this zone into a plain dictionary suitable for YAML export."""
        return {
            'id': self.id,
            'name': self.name,
            'aliases': [a for a in self.aliases if a.strip()],
            'description': self.description,
            'color': self.color,
            'goal': {
                'x': round(float(self.goal_x), 4),
                'y': round(float(self.goal_y), 4),
                'yaw': round(float(self.goal_yaw), 4),
            },
            'polygon': [[round(float(x), 4), round(float(y), 4)] for x, y in self.polygon],
        }

    @classmethod
    def from_dict(cls, raw: Dict[str, Any], fallback_idx: int = 0) -> 'MapZone':
        """Construct a `MapZone` from a parsed YAML dictionary, applying safe defaults."""
        name = str(raw.get('name') or f'Area {fallback_idx + 1}').strip()
        zone_id = str(raw.get('id') or slugify(name)).strip()

        # Accept aliases as either a comma-separated string or a YAML list.
        aliases_raw = raw.get('aliases') or []
        if isinstance(aliases_raw, str):
            aliases = [a.strip() for a in aliases_raw.split(',') if a.strip()]
        else:
            aliases = [str(a).strip() for a in aliases_raw if str(a).strip()]

        # Accept polygon vertices as either [x, y] pairs or {'x': ..., 'y': ...} mappings.
        poly_raw = raw.get('polygon') or []
        polygon: List[Tuple[float, float]] = []
        for pt in poly_raw:
            if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                polygon.append((float(pt[0]), float(pt[1])))
            elif isinstance(pt, dict) and 'x' in pt and 'y' in pt:
                polygon.append((float(pt['x']), float(pt['y'])))

        # Fall back to the polygon centroid if no explicit goal pose was saved.
        goal_raw = raw.get('goal') or {}
        if 'x' in goal_raw and 'y' in goal_raw:
            gx = float(goal_raw['x'])
            gy = float(goal_raw['y'])
            gyaw = float(goal_raw.get('yaw', 0.0))
        elif polygon:
            gx, gy = polygon_centroid(polygon)
            gyaw = 0.0
        else:
            gx, gy, gyaw = 0.0, 0.0, 0.0

        color = str(
            raw.get('color') or DEFAULT_ZONE_COLORS[fallback_idx % len(DEFAULT_ZONE_COLORS)]
        )
        return cls(
            id=zone_id,
            name=name,
            description=str(raw.get('description') or '').strip(),
            aliases=aliases,
            color=color,
            polygon=polygon,
            goal_x=gx,
            goal_y=gy,
            goal_yaw=gyaw,
        )

    def copy(self) -> 'MapZone':
        """Return an independent deep-enough copy of this zone (useful for undo stacks)."""
        return MapZone(
            id=self.id,
            name=self.name,
            description=self.description,
            aliases=list(self.aliases),
            color=self.color,
            polygon=list(self.polygon),
            goal_x=self.goal_x,
            goal_y=self.goal_y,
            goal_yaw=self.goal_yaw,
        )


@dataclass
class OccupancyMapData:
    """Loaded ROS 2 map (.yaml metadata + grayscale image pixels)."""

    yaml_path: str
    image_path: str
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    negate: int
    occupied_thresh: float
    free_thresh: float
    mode: str
    pixels: np.ndarray  # uint8 (height, width), row 0 = top (max Y)

    @property
    def height(self) -> int:
        """Map image height in pixels (number of rows)."""
        return int(self.pixels.shape[0])

    @property
    def width(self) -> int:
        """Map image width in pixels (number of columns)."""
        return int(self.pixels.shape[1])

    def pixel_to_world(self, px: float, py: float) -> Tuple[float, float]:
        """Convert image pixel coordinates (col, row) to ROS `map` world (x, y) meters."""
        # Image row 0 is at the top (max world Y), whereas ROS world Y points upward from
        # `origin_y` at the bottom edge. The +0.5 offset maps each pixel index to its cell center.
        wx = self.origin_x + (px + 0.5) * self.resolution
        wy = self.origin_y + ((self.height - 1.0 - py) + 0.5) * self.resolution
        return wx, wy

    def world_to_pixel(self, wx: float, wy: float) -> Tuple[float, float]:
        """Convert ROS `map` world (x, y) meters to image pixel coordinates (col, row)."""
        # Exact inverse of `pixel_to_world`: flips the Y axis back into top-down image rows.
        px = (wx - self.origin_x) / self.resolution - 0.5
        py = (self.height - 1.0) - ((wy - self.origin_y) / self.resolution - 0.5)
        return px, py

    def cell_state(self, px: int, py: int) -> str:
        """Return 'free', 'occupied', or 'unknown' matching ROS nav2_map_server trinary rules."""
        if px < 0 or px >= self.width or py < 0 or py >= self.height:
            return 'unknown'
        val = float(self.pixels[py, px])
        # By default (negate == 0), bright pixels (255) are free space and dark pixels (0) are walls.
        occ = (val / 255.0) if self.negate else ((255.0 - val) / 255.0)
        if occ > self.occupied_thresh:
            return 'occupied'
        if occ < self.free_thresh:
            return 'free'
        return 'unknown'

    def is_free_pixel(self, px: int, py: int) -> bool:
        """Return True if the pixel at `(px, py)` is classified as free space."""
        return self.cell_state(px, py) == 'free'

    def save_image(self, output_path: Optional[str] = None) -> str:
        """Write the grayscale occupancy grid back to disk (binary P5 PGM or Pillow format)."""
        target = output_path or self.image_path
        os.makedirs(os.path.dirname(os.path.abspath(target)), exist_ok=True)
        img = Image.fromarray(self.pixels.astype(np.uint8), mode='L')
        if target.lower().endswith('.pgm'):
            # Write a clean binary PGM (magic "P5") directly so nav2_map_server loads it without issues.
            with open(target, 'wb') as f:
                f.write(f'P5\n{self.width} {self.height}\n255\n'.encode('ascii'))
                f.write(self.pixels.astype(np.uint8).tobytes())
        else:
            img.save(target)
        self.image_path = target
        return target


# --- Map & Zone File I/O ---

def load_ros_map(yaml_path: str) -> OccupancyMapData:
    """Load a standard ROS 2 / Nav2 map `.yaml` and its referenced `.pgm`/`.png` image."""
    abs_yaml = os.path.abspath(os.path.expanduser(yaml_path))
    with open(abs_yaml, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f) or {}

    # Relative image paths in ROS map YAML files are resolved relative to the YAML file's folder.
    image_rel = str(meta['image'])
    image_path = (
        image_rel
        if os.path.isabs(image_rel)
        else os.path.normpath(os.path.join(os.path.dirname(abs_yaml), image_rel))
    )
    img = Image.open(image_path).convert('L')
    pixels = np.array(img, dtype=np.uint8)

    origin = meta.get('origin', [0.0, 0.0, 0.0])
    return OccupancyMapData(
        yaml_path=abs_yaml,
        image_path=image_path,
        resolution=float(meta.get('resolution', 0.05)),
        origin_x=float(origin[0]),
        origin_y=float(origin[1]),
        origin_yaw=float(origin[2]) if len(origin) > 2 else 0.0,
        negate=int(meta.get('negate', 0)),
        occupied_thresh=float(meta.get('occupied_thresh', 0.65)),
        free_thresh=float(meta.get('free_thresh', 0.25)),
        mode=str(meta.get('mode', 'trinary')),
        pixels=pixels,
    )


def load_zones(zones_yaml_path: str) -> List[MapZone]:
    """Load semantic map areas from a `.zones.yaml` file (returns empty list if missing)."""
    abs_path = os.path.abspath(os.path.expanduser(zones_yaml_path))
    if not os.path.isfile(abs_path):
        return []
    with open(abs_path, 'r', encoding='utf-8') as f:
        raw = yaml.safe_load(f) or {}
    items = raw.get('zones') or raw.get('areas') or []
    return [MapZone.from_dict(item, idx) for idx, item in enumerate(items)]


def save_zones(
    zones_yaml_path: str,
    zones: Sequence[MapZone],
    map_yaml_path: Optional[str] = None,
    frame_id: str = 'map',
) -> str:
    """Save semantic map areas to a `.zones.yaml` file and return its absolute path."""
    abs_path = os.path.abspath(os.path.expanduser(zones_yaml_path))
    os.makedirs(os.path.dirname(abs_path) or '.', exist_ok=True)
    payload: Dict[str, Any] = {
        'version': 1,
        'frame_id': frame_id,
    }
    if map_yaml_path:
        try:
            payload['map'] = os.path.relpath(
                os.path.abspath(map_yaml_path), os.path.dirname(abs_path)
            )
        except ValueError:
            payload['map'] = os.path.abspath(map_yaml_path)
    payload['zones'] = [z.to_dict() for z in zones]

    with open(abs_path, 'w', encoding='utf-8') as f:
        f.write('# Kerfus semantic map areas — editable with `ros2 run kerfus_nav map_editor`\n')
        yaml.safe_dump(payload, f, sort_keys=False, allow_unicode=True)
    return abs_path


# --- 2D Polygon Geometry & Safe Goal Placement ---

def point_in_polygon(x: float, y: float, polygon: Sequence[Tuple[float, float]]) -> bool:
    """Ray-casting point-in-polygon test in 2D world coordinates."""
    n = len(polygon)
    if n < 3:
        return False
    # Cast a horizontal ray to the right from (x, y) and toggle `inside` each time it crosses
    # a polygon edge. An odd number of crossings means the point lies inside the polygon.
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        # Edge spans y iff one endpoint is strictly above y and the other is at or below y;
        # the 1e-12 term prevents division by zero on near-horizontal edges.
        intersects = ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi
        )
        if intersects:
            inside = not inside
        j = i
    return inside


def polygon_area(polygon: Sequence[Tuple[float, float]]) -> float:
    """Compute unsigned polygon area in m^2 using the shoelace formula."""
    n = len(polygon)
    if n < 3:
        return 0.0
    # Sum the 2D cross products of consecutive edges: Area = 0.5 * |sum(x_i*y_{i+1} - x_{i+1}*y_i)|.
    acc = 0.0
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        acc += x1 * y2 - x2 * y1
    return abs(acc) * 0.5


def polygon_centroid(polygon: Sequence[Tuple[float, float]]) -> Tuple[float, float]:
    """Compute polygon centroid (area-weighted shoelace centroid, with vertex-mean fallback)."""
    n = len(polygon)
    if n == 0:
        return 0.0, 0.0
    if n < 3:
        return (
            sum(p[0] for p in polygon) / n,
            sum(p[1] for p in polygon) / n,
        )
    # Accumulate twice the signed area (`signed_area`) and weighted edge midpoints.
    signed_area = 0.0
    cx = 0.0
    cy = 0.0
    for i in range(n):
        x0, y0 = polygon[i]
        x1, y1 = polygon[(i + 1) % n]
        cross = x0 * y1 - x1 * y0
        signed_area += cross
        cx += (x0 + x1) * cross
        cy += (y0 + y1) * cross
    # Degenerate (zero-area / collinear) polygons fall back to the simple average of vertices.
    if abs(signed_area) < 1e-9:
        return (
            sum(p[0] for p in polygon) / n,
            sum(p[1] for p in polygon) / n,
        )
    # Since `signed_area` is 2*A, dividing by 3*signed_area equals dividing by 6*A.
    factor = 1.0 / (3.0 * signed_area)
    return cx * factor, cy * factor


def find_safe_goal_in_polygon(
    polygon: Sequence[Tuple[float, float]],
    map_data: Optional[OccupancyMapData] = None,
    clearance_m: float = 0.30,
    preferred_point: Optional[Tuple[float, float]] = None,
) -> Tuple[float, float]:
    """Pick an obstacle-free world point near the polygon centroid (or `preferred_point`).

    Uses a 4-connected BFS outward in pixel space across progressively relaxed
    constraints (inside polygon with full clearance -> half clearance -> single
    free cell -> outside polygon if necessary) so Nav2 receives a reachable pose.
    """
    cx, cy = preferred_point if preferred_point is not None else polygon_centroid(polygon)
    if map_data is None:
        return cx, cy

    clearance_px = max(1, int(math.ceil(clearance_m / map_data.resolution)))

    def has_clearance(px: int, py: int, radius: int) -> bool:
        """Return True if every pixel in the `(2*radius+1)` square around `(px, py)` is free."""
        if px < radius or px >= map_data.width - radius:
            return False
        if py < radius or py >= map_data.height - radius:
            return False
        patch = map_data.pixels[py - radius : py + radius + 1, px - radius : px + radius + 1]
        if map_data.negate:
            occ = patch.astype(np.float32) / 255.0
        else:
            occ = (255.0 - patch.astype(np.float32)) / 255.0
        return bool(np.all(occ < map_data.free_thresh))

    start_px_f, start_py_f = map_data.world_to_pixel(cx, cy)
    start_px = max(0, min(map_data.width - 1, int(round(start_px_f))))
    start_py = max(0, min(map_data.height - 1, int(round(start_py_f))))

    # Fast path: keep the exact centroid / preferred point if it is already safe.
    if (not polygon or point_in_polygon(cx, cy, polygon)) and has_clearance(
        start_px, start_py, clearance_px
    ):
        return cx, cy

    # Run BFS outward from the starting pixel, relaxing containment and clearance only if needed.
    for req_inside, req_radius in (
        (True, clearance_px),
        (True, max(1, clearance_px // 2)),
        (True, 0),
        (False, clearance_px),
        (False, 0),
    ):
        if req_inside and len(polygon) < 3:
            continue
        visited = {(start_px, start_py)}
        queue = deque([(start_px, start_py, 0)])
        max_steps = 80  # Cap Manhattan search radius to keep interactive editing responsive.
        while queue:
            px, py, dist = queue.popleft()
            if dist > max_steps:
                continue
            wx, wy = map_data.pixel_to_world(px, py)
            in_ok = (not req_inside) or point_in_polygon(wx, wy, polygon)
            if in_ok:
                ok = (
                    map_data.is_free_pixel(px, py)
                    if req_radius == 0
                    else has_clearance(px, py, req_radius)
                )
                if ok:
                    return wx, wy
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = px + dx, py + dy
                if 0 <= nx < map_data.width and 0 <= ny < map_data.height and (nx, ny) not in visited:
                    visited.add((nx, ny))
                    queue.append((nx, ny, dist + 1))

    return cx, cy


def find_zone_containing_point(
    x: float, y: float, zones: Sequence[MapZone]
) -> Optional[MapZone]:
    """Return the smallest polygon zone containing `(x, y)`, or None."""
    matches = [z for z in zones if len(z.polygon) >= 3 and point_in_polygon(x, y, z.polygon)]
    if not matches:
        return None
    # Prefer the smallest area so nested zones (e.g., a desk inside an office) win over enclosing rooms.
    matches.sort(key=lambda z: polygon_area(z.polygon))
    return matches[0]


# --- Voice & Natural-Language Command Parsing ---

@dataclass
class VoiceCommandResult:
    """Result of interpreting a spoken or typed command against defined map zones."""

    intent: str  # navigate | navigate_sequence | patrol_zone | patrol_all | stop | where_am_i | list_zones | unknown | ignored
    raw_text: str
    cleaned_text: str
    zone: Optional[MapZone] = None
    zones_sequence: List[MapZone] = field(default_factory=list)
    confidence: float = 0.0
    matched_on: str = ''
    message: str = ''


def _normalize_text(text: str) -> str:
    """Lowercase text, drop apostrophes/punctuation, and collapse whitespace."""
    text = (text or '').lower().strip()
    text = re.sub(r"['’`]", '', text)
    text = re.sub(r'[^a-z0-9\s]+', ' ', text)
    text = re.sub(r'\s+', ' ', text).strip()
    return text


def _content_tokens(text: str) -> List[str]:
    """Split normalized text into meaningful words, excluding `STOP_WORDS`."""
    return [tok for tok in _normalize_text(text).split() if tok and tok not in STOP_WORDS]


def _strip_nav_prefixes(text: str) -> str:
    """Remove conversational/navigation boilerplate around a destination phrase."""
    cur = text.strip()
    # Up to 3 passes handle stacked prefixes like "hey kerfus please go to the kitchen".
    for _ in range(3):
        prev = cur
        for pat in NAV_PREFIX_PATTERNS:
            cur = re.sub(pat, '', cur).strip()
        if cur == prev:
            break
    # Strip trailing polite words
    cur = re.sub(r'\s+(?:please|now|right now|thanks|thank you)$', '', cur).strip()
    return cur


def _score_phrase_against_target(query: str, target: str) -> float:
    """Compute a similarity score in `[0.0, 1.0]` between a user phrase and a zone name/alias."""
    q = _normalize_text(query)
    t = _normalize_text(target)
    if not q or not t:
        return 0.0
    if q == t:
        return 1.0
    # Whole-word containment handles extra context words (e.g., "the kitchen area" vs "kitchen").
    if re.search(rf'\b{re.escape(t)}\b', q):
        return 0.94
    if re.search(rf'\b{re.escape(q)}\b', t) and len(q) >= 3:
        return 0.88

    q_toks = _content_tokens(q)
    t_toks = _content_tokens(t)
    if q_toks and t_toks:
        # Score token-level fuzzy overlap (tolerates STT typos like "offis" -> "office")
        # and blend precision (55%) with recall (45%) so short stray matches do not dominate.
        matched = 0.0
        for qt in q_toks:
            best_tok = max(difflib.SequenceMatcher(None, qt, tt).ratio() for tt in t_toks)
            if best_tok >= 0.72:
                matched += best_tok
        precision = matched / len(q_toks)
        recall = min(1.0, matched / len(t_toks))
        tok_score = 0.55 * precision + 0.45 * recall
        clean_seq = difflib.SequenceMatcher(None, ' '.join(q_toks), ' '.join(t_toks)).ratio()
    else:
        tok_score = 0.0
        clean_seq = 0.0

    seq_score = difflib.SequenceMatcher(None, q, t).ratio()
    return max(seq_score, clean_seq, tok_score)


def _score_zone_match(query: str, zone: MapZone) -> Tuple[float, str]:
    """Return `(score, matched_on)` between a cleaned query and a `MapZone`."""
    best_score = 0.0
    best_reason = ''

    # 1. Primary name
    s = _score_phrase_against_target(query, zone.name)
    if s > best_score:
        best_score = s
        best_reason = f'name "{zone.name}"'

    # 2. Aliases
    for alias in zone.aliases:
        sa = _score_phrase_against_target(query, alias)
        if sa > best_score:
            best_score = sa
            best_reason = f'alias "{alias}"'

    # 3. Description semantic keyword matching
    if zone.description:
        q_toks = _content_tokens(query)
        d_toks = _content_tokens(zone.description)
        if q_toks and d_toks:
            hits = 0.0
            matched_words = []
            for qt in q_toks:
                best_tok = 0.0
                best_dt = ''
                for dt in d_toks:
                    if qt == dt:
                        r = 1.0
                    elif len(qt) >= 4 and (qt in dt or dt in qt):
                        # Substring match catches simple inflections (e.g., "charge" / "charging").
                        r = 0.9
                    else:
                        r = difflib.SequenceMatcher(None, qt, dt).ratio()
                    if r > best_tok:
                        best_tok = r
                        best_dt = dt
                if best_tok >= 0.80:
                    hits += best_tok
                    matched_words.append(best_dt)
            if hits > 0:
                # Cap description scores at 0.91 so direct name/alias matches (>= 0.94) always win ties.
                desc_score = min(0.91, 0.52 + 0.39 * (hits / len(q_toks)))
                if desc_score > best_score:
                    best_score = desc_score
                    best_reason = f'description ({", ".join(matched_words[:3])})'

    return best_score, best_reason


def match_best_zone(
    query: str, zones: Sequence[MapZone], min_confidence: float = 0.55
) -> Tuple[Optional[MapZone], float, str]:
    """Find the highest-scoring `MapZone` for a phrase if it meets `min_confidence`."""
    if not zones or not _normalize_text(query):
        return None, 0.0, ''

    best_zone: Optional[MapZone] = None
    best_score = 0.0
    best_reason = ''

    for zone in zones:
        score, reason = _score_zone_match(query, zone)
        if score > best_score:
            best_score = score
            best_zone = zone
            best_reason = reason

    if best_zone is not None and best_score >= min_confidence:
        return best_zone, best_score, best_reason
    return None, best_score, best_reason


def parse_voice_command(
    raw_text: str,
    zones: Sequence[MapZone],
    wake_word: str = '',
    min_confidence: float = 0.55,
) -> VoiceCommandResult:
    """Interpret a spoken or typed command into a structured navigation intent.

    Evaluation order:
      wake-word gate -> stop -> where_am_i -> list_zones -> patrol ->
      multi-stop sequence -> single-area navigation -> unknown.
    """
    norm = _normalize_text(raw_text)
    if not norm:
        return VoiceCommandResult(
            intent='ignored',
            raw_text=raw_text,
            cleaned_text='',
            message='Empty command.',
        )

    # Optional wake-word gating: discard ambient speech that does not address the robot.
    wake_norm = _normalize_text(wake_word)
    if wake_norm:
        wake_re = rf'\b{re.escape(wake_norm)}\b'
        m = re.search(wake_re, norm)
        if not m:
            # Fuzzy wake word check (e.g. "careful", "kerfuss", "curfew" -> "kerfus")
            words = norm.split()
            wake_idx = -1
            for idx, w in enumerate(words):
                if difflib.SequenceMatcher(None, w, wake_norm).ratio() >= 0.72:
                    wake_idx = idx
                    break
            if wake_idx < 0:
                return VoiceCommandResult(
                    intent='ignored',
                    raw_text=raw_text,
                    cleaned_text=norm,
                    message=f'Ignored (wake word "{wake_word}" not heard).',
                )
            norm = ' '.join(words[wake_idx + 1 :]).strip()
        else:
            norm = norm[m.end() :].strip()

    if not norm:
        return VoiceCommandResult(
            intent='ignored',
            raw_text=raw_text,
            cleaned_text='',
            message='Wake word heard — waiting for destination.',
        )

    # 1. Stop / cancel commands (checked first for safety)
    stop_phrases = {
        'stop', 'halt', 'cancel', 'abort', 'freeze', 'wait', 'hold on',
        'stop moving', 'stop robot', 'stop navigation', 'cancel goal', 'pause',
        'pause patrol', 'stop patrol',
    }
    if norm in stop_phrases or re.match(r'^(?:please\s+)?(?:stop|halt|cancel|freeze|abort)\b', norm):
        return VoiceCommandResult(
            intent='stop',
            raw_text=raw_text,
            cleaned_text=norm,
            confidence=1.0,
            matched_on='command',
            message='Stopping robot.',
        )

    # 2. Status / location query
    if re.search(r'\b(?:where am i|where are you|current location|which room|which area)\b', norm):
        return VoiceCommandResult(
            intent='where_am_i',
            raw_text=raw_text,
            cleaned_text=norm,
            confidence=1.0,
            matched_on='command',
            message='Reporting current area.',
        )

    # 3. List areas query
    if re.search(r'\b(?:list areas|list zones|list rooms|what areas|what rooms|where can you go|available areas)\b', norm):
        return VoiceCommandResult(
            intent='list_zones',
            raw_text=raw_text,
            cleaned_text=norm,
            confidence=1.0,
            matched_on='command',
            message='Listing defined areas.',
        )

    # 4. Patrol commands (whole map or specific area)
    patrol_match = re.match(
        r'^(?:please\s+)?(?:start\s+|resume\s+|begin\s+)?(?:patrol|explore|cover|sweep)(?:\s+(?:the\s+|around\s+|in\s+)?(.*))?$',
        norm,
    )
    if patrol_match:
        remainder = (patrol_match.group(1) or '').strip()
        if not remainder or remainder in {'area', 'map', 'everything', 'all', 'around', 'mode'}:
            return VoiceCommandResult(
                intent='patrol_all',
                raw_text=raw_text,
                cleaned_text=norm,
                confidence=1.0,
                matched_on='command',
                message='Starting full-map patrol.',
            )
        z, conf, reason = match_best_zone(remainder, zones, min_confidence=min_confidence)
        if z is not None:
            return VoiceCommandResult(
                intent='patrol_zone',
                raw_text=raw_text,
                cleaned_text=remainder,
                zone=z,
                zones_sequence=[z],
                confidence=conf,
                matched_on=reason,
                message=f'Patrolling {z.name}.',
            )

    # 5. Multi-destination sequence (e.g., "go to kitchen then living room")
    seq_parts = re.split(r'\s+(?:and\s+then|then|after\s+that)\s+', norm)
    if len(seq_parts) > 1:
        matched_zones: List[MapZone] = []
        min_conf = 1.0
        reasons: List[str] = []
        for part in seq_parts:
            cleaned_part = _strip_nav_prefixes(part)
            z, conf, reason = match_best_zone(cleaned_part, zones, min_confidence=min_confidence)
            if z is not None:
                matched_zones.append(z)
                min_conf = min(min_conf, conf)
                reasons.append(f'{z.name} ({reason})')
        if len(matched_zones) >= 2:
            names = ' -> '.join(z.name for z in matched_zones)
            return VoiceCommandResult(
                intent='navigate_sequence',
                raw_text=raw_text,
                cleaned_text=norm,
                zone=matched_zones[0],
                zones_sequence=matched_zones,
                confidence=min_conf,
                matched_on=', '.join(reasons),
                message=f'Navigating route: {names}.',
            )

    # 6. Single-area navigation (try stripped phrase first, then full text if stripping removed a keyword)
    cleaned = _strip_nav_prefixes(norm)
    z, conf, reason = match_best_zone(cleaned, zones, min_confidence=min_confidence)
    if z is None and cleaned != norm:
        z, conf, reason = match_best_zone(norm, zones, min_confidence=min_confidence)

    if z is not None:
        return VoiceCommandResult(
            intent='navigate',
            raw_text=raw_text,
            cleaned_text=cleaned,
            zone=z,
            zones_sequence=[z],
            confidence=conf,
            matched_on=reason,
            message=f'Heading to {z.name}.',
        )

    return VoiceCommandResult(
        intent='unknown',
        raw_text=raw_text,
        cleaned_text=cleaned,
        confidence=conf,
        matched_on=reason,
        message=f'Could not match "{raw_text}" to any defined map area.',
    )
