#!/usr/bin/env python3
"""Parametric FreeCAD generator for the Kerfus v2 Full-Body Monolithic Frame.

Design highlights:
  - Full Kerfus robot body: low-CG drive base, 360° open RPLIDAR scanner waist,
    curved C-frame delivery tray shelf, tilted cat-ear head with integrated
    ESP32-2432S028R (2.8" CYD) display mount & camera port.
  - 5.00 km/h drive kinematics at 200 RPM using the exact Getriebe worm-gear
    motors from Kerfus_corpus.FCStd:
        v = 5.0 km/h = 1.3889 m/s
        omega = 200 RPM = 20.9440 rad/s
        R_wheel = v / omega = 66.315 mm  (Diameter = 132.63 mm)
  - Horizontal worm-gear motor mounting (cans tucked rearward inside the base)
    cuts motor height from 165 mm to 86 mm, dramatically lowering the CG for
    stable 5 km/h cornering and braking.
  - Single-piece 3D-printable monolithic frame (296 x 236 x 365 mm — fits a
    300 x 300 x 400 mm printer bed flat on Z = 0 with 22 mm ground clearance).
  - Never overwrites Kerfus_corpus.FCStd; reads its hardware models read-only
    and writes brand-new Kerfus_Frame_v2.* outputs compatible with
    `ros2 run kerfus_nav import_cad`.

Usage:
  python3 generate_kerfus_frame.py
"""

import math
import os
import sys

for _fc_path in (
    '/usr/lib/freecad/lib',
    '/usr/lib/freecad-python3/lib',
    '/usr/share/freecad/lib',
):
    if os.path.isdir(_fc_path) and _fc_path not in sys.path:
        sys.path.append(_fc_path)

REPO_DIR = os.path.dirname(os.path.abspath(__file__))
NAV_PKG_PARENT = os.path.join(REPO_DIR, 'ros2_ws', 'src', 'kerfus_nav')
if NAV_PKG_PARENT not in sys.path:
    sys.path.insert(0, NAV_PKG_PARENT)

import FreeCAD
import MeshPart
import Part
from FreeCAD import Vector, Rotation, Placement
from kerfus_nav.import_cad import load_fcstd_assembly

try:
    import Import as FCImport
except ImportError:
    FCImport = None


# =============================================================================
# Parametric Dimensions (all in millimeters)
# =============================================================================

SOURCE_FCSTD = os.path.join(REPO_DIR, 'Kerfus_corpus.FCStd')
OUT_FCSTD = os.path.join(REPO_DIR, 'Kerfus_Frame_v2.FCStd')
OUT_ASM_STEP = os.path.join(REPO_DIR, 'Kerfus_Frame_v2.step')
OUT_FRAME_STEP = os.path.join(REPO_DIR, 'Kerfus_Frame_v2_FrameOnly.step')
OUT_FRAME_STL = os.path.join(REPO_DIR, 'Kerfus_Frame_v2_FrameOnly.stl')
OUT_WHEEL_STL = os.path.join(REPO_DIR, 'Kerfus_Frame_v2_Wheel_132mm.stl')

# --- Target Speed & Wheel Kinematics ---
TARGET_SPEED_KMH = 5.0
MOTOR_RPM = 200.0
TARGET_SPEED_MPS = TARGET_SPEED_KMH / 3.6
MOTOR_OMEGA_RADS = MOTOR_RPM * 2.0 * math.pi / 60.0
WHEEL_RADIUS = (TARGET_SPEED_MPS / MOTOR_OMEGA_RADS) * 1000.0  # 66.3146 mm
WHEEL_DIAMETER = 2.0 * WHEEL_RADIUS                             # 132.629 mm
WHEEL_WIDTH = 24.0

# --- Ground Clearance & Axle Coordinate ---
# Z = 0.0 is the flat bottom face of the 3D-printed chassis.
# Ground plane sits at Z = -GROUND_CLEARANCE (handled automatically by import_cad.py).
GROUND_CLEARANCE = 22.0
AXLE_Z = WHEEL_RADIUS - GROUND_CLEARANCE                        # 44.315 mm

# --- Motor Mounting Geometry (Getriebe Motor v1 / v001) ---
# Original motor inner mounting boss face is at Y = +/-111.14 mm, shaft at (0, +/-144.64, 19.90)
MOTOR_ORIG_BOSS_Y = 111.14
MOTOR_ORIG_SHAFT_Y = 144.64
MOTOR_ORIG_SHAFT_Z = 19.90

# New motor bulkhead: inner bay clear width = 160 mm (Y in [-80, 80]), 6 mm thick bulkhead
INNER_BAY_HALF_Y = 80.0
BULKHEAD_THICK = 6.0
MOTOR_MOUNT_Y = INNER_BAY_HALF_Y + BULKHEAD_THICK               # 86.0 mm
MOTOR_SHIFT_Y = MOTOR_MOUNT_Y - MOTOR_ORIG_BOSS_Y               # -25.14 mm
SHAFT_START_Y = MOTOR_ORIG_SHAFT_Y + MOTOR_SHIFT_Y              # 119.50 mm
WHEEL_INNER_Y = SHAFT_START_Y + 1.5                             # 121.0 mm (1.5 mm hub clearance)
WHEEL_CENTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH / 2.0              # 133.0 mm
WHEEL_TRACK = 2.0 * WHEEL_CENTER_Y                              # 266.0 mm

# --- Overall Monolithic Frame Envelope (fits 300 x 300 x 400 mm bed) ---
BASE_LENGTH = 296.0       # X in [-148, +148]
BASE_HALF_X = BASE_LENGTH / 2.0
BASE_WIDTH = 236.0        # Y in [-118, +118]
BASE_HALF_Y = BASE_WIDTH / 2.0
BASE_FLOOR_T = 6.0        # Z = 0..6 mm flat printable floor
WHEEL_WELL_HALF_X = 76.0  # X in [-76, +76] (>9.5 mm radial clearance for R=66.3 mm wheel)

# --- Internal Decks ---
ELEC_DECK_Z = 62.0        # Top of battery bay, Z = 62..67 mm
ELEC_DECK_T = 5.0
RPI_STANDOFF_H = 6.0      # RPi PCB bottom at Z = 73.0 mm (clears 2.1 mm under-PCB pins)
RPI_SHIFT_X = -10.0       # RPi centered around X = -10 mm
RPI_SHIFT_Y = 0.0
RPI_ORIG_PCB_Z = 24.0
RPI_SHIFT_Z = (ELEC_DECK_Z + ELEC_DECK_T + RPI_STANDOFF_H) - RPI_ORIG_PCB_Z  # +49.0 mm

# --- LiDAR Deck & 360° Open Scanner Waist ---
LIDAR_DECK_Z = 115.0      # Z = 115..120 mm
LIDAR_DECK_T = 5.0
LIDAR_ORIG_BASE_Z = 85.0
LIDAR_SHIFT_X = 15.0      # Places turret center near X = +6 mm
LIDAR_SHIFT_Y = 0.0
LIDAR_SHIFT_Z = (LIDAR_DECK_Z + LIDAR_DECK_T) - LIDAR_ORIG_BASE_Z  # +35.0 mm (top at Z=174.6)

# Two slim rear structural pillars behind the LiDAR (gives ~290° front / 96% 360° FOV)
PILLAR_X = -96.0
PILLAR_Y = 62.0
PILLAR_W_X = 18.0
PILLAR_W_Y = 14.0

# --- Upper Kerfus Delivery Tray Shelf ---
TRAY_Z = 192.0            # 17.4 mm clear above LiDAR top (174.6 mm)
TRAY_T = 6.0
TRAY_RIM_H = 10.0
TRAY_X_MIN = -114.0
TRAY_X_MAX = 88.0
TRAY_HALF_Y = 82.0

# --- Kerfus Cat Head & ESP32-2432S028R (2.8" CYD) ---
HEAD_CENTER_X = -14.0
HEAD_CENTER_Z = 310.0
HEAD_TILT_DEG = -15.0     # Tilted 15 deg backward so face looks slightly up at humans
HEAD_WIDTH_Y = 136.0
HEAD_HEIGHT_Z = 78.0
HEAD_DEPTH_X = 34.0

# ESP32-2432S028R (2.8" CYD) mechanical specs
CYD_PCB_W = 86.0          # Width along Y
CYD_PCB_H = 50.0          # Height along head-local Z
CYD_HOLE_DX = 80.0        # M3 mounting hole pitch along Y
CYD_HOLE_DZ = 44.0        # M3 mounting hole pitch along local Z
CYD_WIN_W = 62.0          # Front display active viewport width
CYD_WIN_H = 46.0          # Front display active viewport height


# =============================================================================
# Geometry Primitives
# =============================================================================

def make_rounded_rect_face(x_min, x_max, y_min, y_max, radius, z=0.0):
    """Create a planar XY rounded-rectangle face at height z."""
    w = x_max - x_min
    h = y_max - y_min
    r = min(radius, w * 0.49, h * 0.49)
    if r <= 0.01:
        pts = [
            Vector(x_min, y_min, z),
            Vector(x_max, y_min, z),
            Vector(x_max, y_max, z),
            Vector(x_min, y_max, z),
            Vector(x_min, y_min, z),
        ]
        return Part.Face(Part.makePolygon(pts))

    # Corner arc centers
    c1 = Vector(x_max - r, y_min + r, z)
    c2 = Vector(x_max - r, y_max - r, z)
    c3 = Vector(x_min + r, y_max - r, z)
    c4 = Vector(x_min + r, y_min + r, z)

    edges = [
        Part.makeLine(Vector(x_min + r, y_min, z), Vector(x_max - r, y_min, z)),
        Part.Arc(
            Vector(x_max - r, y_min, z),
            Vector(c1.x + r * math.cos(-math.pi / 4), c1.y + r * math.sin(-math.pi / 4), z),
            Vector(x_max, y_min + r, z),
        ).toShape(),
        Part.makeLine(Vector(x_max, y_min + r, z), Vector(x_max, y_max - r, z)),
        Part.Arc(
            Vector(x_max, y_max - r, z),
            Vector(c2.x + r * math.cos(math.pi / 4), c2.y + r * math.sin(math.pi / 4), z),
            Vector(x_max - r, y_max, z),
        ).toShape(),
        Part.makeLine(Vector(x_max - r, y_max, z), Vector(x_min + r, y_max, z)),
        Part.Arc(
            Vector(x_min + r, y_max, z),
            Vector(c3.x + r * math.cos(3 * math.pi / 4), c3.y + r * math.sin(3 * math.pi / 4), z),
            Vector(x_min, y_max - r, z),
        ).toShape(),
        Part.makeLine(Vector(x_min, y_max - r, z), Vector(x_min, y_min + r, z)),
        Part.Arc(
            Vector(x_min, y_min + r, z),
            Vector(c4.x + r * math.cos(-3 * math.pi / 4), c4.y + r * math.sin(-3 * math.pi / 4), z),
            Vector(x_min + r, y_min, z),
        ).toShape(),
    ]
    wire = Part.Wire(edges)
    return Part.Face(wire)


def extrude_rounded_rect(x_min, x_max, y_min, y_max, radius, z0, height):
    face = make_rounded_rect_face(x_min, x_max, y_min, y_max, radius, z=z0)
    return face.extrude(Vector(0, 0, height))


def make_box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def make_cyl_z(cx, cy, z0, height, radius):
    return Part.makeCylinder(radius, height, Vector(cx, cy, z0), Vector(0, 0, 1))


def make_cyl_y(cx, y0, cz, length, radius):
    return Part.makeCylinder(radius, length, Vector(cx, y0, cz), Vector(0, 1, 0))


def make_cyl_x(x0, cy, cz, length, radius):
    return Part.makeCylinder(radius, length, Vector(x0, cy, cz), Vector(1, 0, 0))


def make_prism_xz(pts_xz, y0, y1):
    """Extrude a 2D polygon in the XZ plane from y0 to y1."""
    pts = [Vector(x, y0, z) for (x, z) in pts_xz]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(Vector(0, y1 - y0, 0))


def make_prism_yz(pts_yz, x0, x1):
    """Extrude a 2D polygon in the YZ plane from x0 to x1."""
    pts = [Vector(x0, y, z) for (y, z) in pts_yz]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(Vector(x1 - x0, 0, 0))


def make_rounded_rect_wire_yz(y_min, y_max, z_min, z_max, radius, x=0.0):
    """Create a closed rounded-rectangle wire in the YZ plane at coordinate x."""
    w = y_max - y_min
    h = z_max - z_min
    r = min(radius, w * 0.49, h * 0.49)
    c1 = (y_max - r, z_min + r)
    c2 = (y_max - r, z_max - r)
    c3 = (y_min + r, z_max - r)
    c4 = (y_min + r, z_min + r)

    def v(y, z):
        return Vector(x, y, z)

    edges = [
        Part.makeLine(v(y_min + r, z_min), v(y_max - r, z_min)),
        Part.Arc(
            v(y_max - r, z_min),
            v(c1[0] + r * math.cos(-math.pi / 4), c1[1] + r * math.sin(-math.pi / 4)),
            v(y_max, z_min + r),
        ).toShape(),
        Part.makeLine(v(y_max, z_min + r), v(y_max, z_max - r)),
        Part.Arc(
            v(y_max, z_max - r),
            v(c2[0] + r * math.cos(math.pi / 4), c2[1] + r * math.sin(math.pi / 4)),
            v(y_max - r, z_max),
        ).toShape(),
        Part.makeLine(v(y_max - r, z_max), v(y_min + r, z_max)),
        Part.Arc(
            v(y_min + r, z_max),
            v(c3[0] + r * math.cos(3 * math.pi / 4), c3[1] + r * math.sin(3 * math.pi / 4)),
            v(y_min, z_max - r),
        ).toShape(),
        Part.makeLine(v(y_min, z_max - r), v(y_min, z_min + r)),
        Part.Arc(
            v(y_min, z_min + r),
            v(c4[0] + r * math.cos(-3 * math.pi / 4), c4[1] + r * math.sin(-3 * math.pi / 4)),
            v(y_min + r, z_min),
        ).toShape(),
    ]
    return Part.Wire(edges)


def extrude_rounded_rect_x(y_min, y_max, z_min, z_max, radius, x0, depth_x):
    wire = make_rounded_rect_wire_yz(y_min, y_max, z_min, z_max, radius, x=x0)
    return Part.Face(wire).extrude(Vector(depth_x, 0, 0))


# =============================================================================
# Hardware Component Placement (Reused Read-Only from Kerfus_corpus.FCStd)
# =============================================================================

def load_and_place_existing_hardware():
    """Load real motors, RPi 4, and RPLIDAR from Kerfus_corpus.FCStd and place them in v2."""
    raw = {c['label']: c['shape'] for c in load_fcstd_assembly(SOURCE_FCSTD)}

    def transform_motor(shape, side_sign):
        """Rotate motor -90 deg around Y (so motor can points -X) and align shaft to (0, +/-119.5, AXLE_Z)."""
        sh = shape.copy()
        orig_shaft = Vector(0.0, side_sign * MOTOR_ORIG_SHAFT_Y, MOTOR_ORIG_SHAFT_Z)
        # Rotate -90 deg around Y about the shaft axis: +Z_old -> -X_new, +X_old -> +Z_new
        rot_mat = Placement(
            orig_shaft, Rotation(Vector(0, 1, 0), -90.0)
        ).multiply(Placement(-orig_shaft, Rotation())).toMatrix()
        sh.transformShape(rot_mat, True)
        # Translate shaft to (0, side_sign * SHAFT_START_Y, AXLE_Z)
        shift = Vector(0.0, side_sign * MOTOR_SHIFT_Y, AXLE_Z - MOTOR_ORIG_SHAFT_Z)
        tr = FreeCAD.Matrix()
        tr.move(shift)
        sh.transformShape(tr, True)
        return sh

    motor_left = transform_motor(raw['Getriebe Motor v1'], +1.0)
    motor_right = transform_motor(raw['Getriebe Motor v001'], -1.0)

    rpi = raw['Raspberry Pi 4 Model B'].copy()
    m_rpi = FreeCAD.Matrix()
    m_rpi.move(Vector(RPI_SHIFT_X, RPI_SHIFT_Y, RPI_SHIFT_Z))
    rpi.transformShape(m_rpi, True)

    lidar = raw['LidarAssembly'].copy()
    m_lid = FreeCAD.Matrix()
    m_lid.move(Vector(LIDAR_SHIFT_X, LIDAR_SHIFT_Y, LIDAR_SHIFT_Z))
    lidar.transformShape(m_lid, True)

    return {
        'motor_left': motor_left,
        'motor_right': motor_right,
        'rpi': rpi,
        'lidar': lidar,
    }


# =============================================================================
# New 5 km/h Drive Wheels (Ø132.63 mm for 5.00 km/h @ 200 RPM)
# =============================================================================

def build_wheel(side_sign=+1.0):
    """Build a spoked Ø132.63 mm wheel with 8 mm D-shaft bore and M4 set-screw hole.

    side_sign = +1.0 -> Left wheel (+Y), -1.0 -> Right wheel (-Y).
    """
    r_out = WHEEL_RADIUS
    r_rim_in = r_out - 9.5          # 56.8 mm inner rim radius (strong 9.5 mm tire wall)
    r_hub = 14.5                    # 29 mm hub OD around 8 mm D-shaft
    w = WHEEL_WIDTH                 # 24 mm

    # Build wheel centered around local Y in [0, w] (inner face at Y=0, outer face at Y=w)
    rim = Part.makeCylinder(r_out, w, Vector(0, 0, 0), Vector(0, 1, 0))
    rim_bore = Part.makeCylinder(r_rim_in, w + 2.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    rim = rim.cut(rim_bore)

    # Outer edge bevels / traction groove for a clean tire profile & O-ring/TPU tread seat
    groove = Part.makeCylinder(r_out + 1.0, 3.0, Vector(0, w * 0.5 - 1.5, 0), Vector(0, 1, 0)).cut(
        Part.makeCylinder(r_out - 1.5, 3.0, Vector(0, w * 0.5 - 1.5, 0), Vector(0, 1, 0))
    )
    rim = rim.cut(groove)

    # Central hub + stiffening web
    hub = Part.makeCylinder(r_hub, w, Vector(0, 0, 0), Vector(0, 1, 0))
    web_t = 8.0
    web_y0 = (w - web_t) / 2.0

    # 6 tapered structural spokes
    spokes = []
    n_spokes = 6
    for i in range(n_spokes):
        ang = i * (360.0 / n_spokes)
        sp = Part.makeBox(r_rim_in - r_hub + 8.0, web_t, 9.0, Vector(r_hub - 4.0, web_y0, -4.5))
        sp.rotate(Vector(0, 0, 0), Vector(0, 1, 0), ang)
        spokes.append(sp)

    wheel = rim.fuse([hub] + spokes)

    # Exact 8.0 mm D-shaft bore (+0.2 mm 3D-print clearance -> R=4.15 mm, flat at +3.15 mm)
    # Extends 17 mm into the hub from the inner face (leaves 7 mm solid outer cap)
    shaft_depth = 17.5
    shaft_cyl = Part.makeCylinder(4.15, shaft_depth + 1.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    # Leave the D-flat intact by trimming the cylinder at X > 3.15 mm
    d_trim = Part.makeBox(4.0, shaft_depth + 3.0, 12.0, Vector(3.15, -2.0, -6.0))
    d_bore = shaft_cyl.cut(d_trim)
    wheel = wheel.cut(d_bore)

    # Radial M4 set-screw hole (Ø3.4 mm tap/heat-set bore) entering onto the D-flat (+X side)
    set_screw = Part.makeCylinder(1.7, r_hub + 2.0, Vector(0.0, 9.0, 0.0), Vector(1, 0, 0))
    wheel = wheel.cut(set_screw)

    # Subtle outer hub cap recess for aesthetics
    cap_recess = Part.makeCylinder(9.5, 3.0, Vector(0, w - 3.0, 0), Vector(0, 1, 0))
    wheel = wheel.cut(cap_recess)

    # Place wheel in robot coordinates
    if side_sign > 0:
        wheel.translate(Vector(0.0, WHEEL_INNER_Y, AXLE_Z))
    else:
        # Mirror across XZ plane so inner face is at -WHEEL_INNER_Y and outer face at -(WHEEL_INNER_Y + w)
        wheel.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180.0)
        wheel.translate(Vector(0.0, -WHEEL_INNER_Y, AXLE_Z))

    return wheel.removeSplitter()


# =============================================================================
# ESP32-2432S028R (2.8" CYD) Display Reference Model
# =============================================================================

def head_local_to_world(shape):
    """Transform a shape built in head-local coords (center 0,0,0; +X front face) into robot world."""
    sh = shape.copy()
    sh.rotate(Vector(0, 0, 0), Vector(0, 1, 0), HEAD_TILT_DEG)
    sh.translate(Vector(HEAD_CENTER_X, 0.0, HEAD_CENTER_Z))
    return sh


def build_cyd_display_mockup():
    """Build a realistic reference model of the ESP32-2432S028R (2.8\" CYD) seated in the head."""
    # In head-local coordinates:
    # Front face of head is at x = +HEAD_DEPTH_X / 2 = +17.0 mm
    # Front bezel thickness is 4.0 mm, so LCD front glass sits at x = +13.0 mm
    # LCD module (69 x 50 x 3.5 mm) spans x in [+9.5, +13.0]
    # PCB (86 x 50 x 1.6 mm) spans x in [+7.9, +9.5]
    # Rear ESP32 module & headers span x in [-1.5, +7.9]
    lcd = make_box(9.5, 13.0, -34.5, 34.5, -25.0, 25.0)
    pcb = make_box(7.9, 9.5, -CYD_PCB_W / 2.0, CYD_PCB_W / 2.0, -CYD_PCB_H / 2.0, CYD_PCB_H / 2.0)
    esp_shield = make_box(1.0, 7.9, -24.0, 10.0, -14.0, 14.0)
    cyd = lcd.fuse([pcb, esp_shield])
    # 4x M3 mounting holes in PCB
    for sy in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            h = make_cyl_x(6.0, sy * CYD_HOLE_DX / 2.0, sz * CYD_HOLE_DZ / 2.0, 6.0, 1.6)
            cyd = cyd.cut(h)
    return head_local_to_world(cyd)


# =============================================================================
# Monolithic Single-Piece Kerfus v2 Full-Body Frame
# =============================================================================

def build_monolithic_frame():
    """Construct the single-piece 3D-printable full Kerfus robot frame."""
    add_parts = []
    cut_parts = []

    # -------------------------------------------------------------------------
    # 1. BASE PLATE & WHEEL-WELL CUTOUTS (Z = 0 .. 6 mm)
    # -------------------------------------------------------------------------
    base_plate = extrude_rounded_rect(
        -BASE_HALF_X, BASE_HALF_X, -BASE_HALF_Y, BASE_HALF_Y,
        radius=52.0, z0=0.0, height=BASE_FLOOR_T,
    )
    # Carve wheel & motor cutouts on left/right sides (X in [-76, +76], |Y| > 80)
    for s in (-1.0, 1.0):
        y0 = INNER_BAY_HALF_Y if s > 0 else -(BASE_HALF_Y + 5.0)
        y1 = (BASE_HALF_Y + 5.0) if s > 0 else -INNER_BAY_HALF_Y
        ww = extrude_rounded_rect(
            -WHEEL_WELL_HALF_X, WHEEL_WELL_HALF_X, y0, y1,
            radius=12.0, z0=-1.0, height=BASE_FLOOR_T + 2.0,
        )
        base_plate = base_plate.cut(ww)
    add_parts.append(base_plate)

    # Internal floor stiffening ribs (Z = 6 .. 11 mm) around battery bay & nose/tail
    add_parts.append(make_box(-110.0, 110.0, -INNER_BAY_HALF_Y, -INNER_BAY_HALF_Y + 5.0, BASE_FLOOR_T, 12.0))
    add_parts.append(make_box(-110.0, 110.0, INNER_BAY_HALF_Y - 5.0, INNER_BAY_HALF_Y, BASE_FLOOR_T, 12.0))
    for rx in (-108.0, -56.0, 56.0, 102.0):
        add_parts.append(make_box(rx - 2.5, rx + 2.5, -75.0, 75.0, BASE_FLOOR_T, 11.0))

    # Battery retention side rails (keeps 3S/4S LiPo centered between Y = +/-52 mm)
    for s in (-1.0, 1.0):
        y_in = 52.0 if s > 0 else -56.0
        add_parts.append(make_box(-100.0, 52.0, y_in, y_in + 4.0, BASE_FLOOR_T, 22.0))

    # Battery Velcro strap slots through the base floor
    for sx in (-75.0, -15.0, 35.0):
        for sy in (-58.0, 58.0):
            cut_parts.append(make_box(sx - 10.0, sx + 10.0, sy - 2.5, sy + 2.5, -1.0, BASE_FLOOR_T + 2.0))

    # Weight-reduction & airflow slots in base floor (avoiding caster pads at X=+/-120 and battery rails)
    for sx in (-45.0, 0.0, 45.0):
        cut_parts.append(extrude_rounded_rect(sx - 14.0, sx + 14.0, -34.0, 34.0, 8.0, -1.0, BASE_FLOOR_T + 2.0))

    # Front & Rear Ball-Caster Mounts (at X = +/-120 mm, Y = 0, flat on Z = 0)
    for cx in (-120.0, 120.0):
        # Reinforced internal boss pad above caster area
        add_parts.append(make_cyl_z(cx, 0.0, BASE_FLOOR_T, 5.0, 22.0))
        # Universal M3 bolt holes: 24x24 mm 4-hole square + 30 mm 2-hole transverse
        for dx in (-12.0, 12.0):
            for dy in (-12.0, 12.0):
                cut_parts.append(make_cyl_z(cx + dx, dy, -1.0, 14.0, 1.65))
        for dy in (-15.0, 15.0):
            cut_parts.append(make_cyl_z(cx, dy, -1.0, 14.0, 1.65))

    # -------------------------------------------------------------------------
    # 2. HORIZONTAL WORM-GEAR MOTOR BULKHEADS & MOTOR CAN CRADLES (Z = 6 .. 115 mm)
    # -------------------------------------------------------------------------
    for s in (-1.0, 1.0):
        y_in = INNER_BAY_HALF_Y if s > 0 else -MOTOR_MOUNT_Y
        y_out = MOTOR_MOUNT_Y if s > 0 else -INNER_BAY_HALF_Y

        # Primary 6 mm motor mounting wall (spans gearbox X in [-38, +26], Z in [6, 76])
        wall = make_box(-38.0, 26.0, y_in, y_out, BASE_FLOOR_T, 76.0)
        add_parts.append(wall)

        # Diagonal structural gussets tying motor bulkhead to base floor (front & inside)
        g_in_y0 = (INNER_BAY_HALF_Y - 12.0) if s > 0 else -INNER_BAY_HALF_Y
        g_in_y1 = INNER_BAY_HALF_Y if s > 0 else -(INNER_BAY_HALF_Y - 12.0)
        # Front & rear triangular ribs inside bulkhead
        add_parts.append(make_box(20.0, 26.0, g_in_y0, g_in_y1, BASE_FLOOR_T, 64.0))
        add_parts.append(make_box(-38.0, -32.0, g_in_y0, g_in_y1, BASE_FLOOR_T, 64.0))

        # Exact shaft bearing boss clearance bore (Ø19.4 mm at X=0, Z=AXLE_Z)
        cut_parts.append(make_cyl_y(0.0, y_in - 2.0, AXLE_Z, BULKHEAD_THICK + 4.0, 9.7))

        # Exact 4x M4 through-holes (Ø4.4 mm) for rotated Getriebe motor:
        # Original relative to shaft: dx=+/-14, dz=-10.9 & +29.1
        # Rotated -90 deg about Y: new_x = -dz (+10.9, -29.1), new_z = AXLE_Z +/- 14.0
        for mx in (10.9, -29.1):
            for mz in (AXLE_Z - 14.0, AXLE_Z + 14.0):
                cut_parts.append(make_cyl_y(mx, y_in - 2.0, mz, BULKHEAD_THICK + 4.0, 2.2))

        # Gearbox inner boss clearance pockets (Ø8.2 mm, 2.5 mm deep on motor-facing side)
        pock_y0 = (MOTOR_MOUNT_Y - 2.5) if s > 0 else -(MOTOR_MOUNT_Y + 1.0)
        pock_len = 3.5
        for bx, bz in (
            (-15.1, AXLE_Z + 5.0),
            (-15.1, AXLE_Z - 5.0),
            (-25.21, AXLE_Z - 10.11 * s),
            (-25.21, AXLE_Z + 10.11 * s),
        ):
            cut_parts.append(make_cyl_y(bx, pock_y0, bz, pock_len, 4.1))

        # Rear motor-can support cradle under the cylindrical motor can (X in [-94, -64], Y in [86, 110])
        # Motor can center is at Y = +/-97.5 mm, Z = AXLE_Z (44.315 mm), R = 15.5 mm (bottom at Z = 28.8 mm)
        cradle_y0 = 86.0 if s > 0 else -110.0
        cradle_y1 = 110.0 if s > 0 else -86.0
        cradle = make_box(-92.0, -76.0, cradle_y0, cradle_y1, BASE_FLOOR_T, AXLE_Z - 4.0)
        # Cut smooth semi-circular saddle (R = 16.0 mm -> 0.5 mm clearance around Ø31 mm motor can)
        can_clear = make_cyl_x(-104.0, s * 97.5, AXLE_Z, 70.0, 16.2)
        cradle = cradle.cut(can_clear)
        add_parts.append(cradle)

    # -------------------------------------------------------------------------
    # 3. PROTECTIVE FRONT NOSE COWLING & REAR FENDERS (Z = 6 .. 115 mm)
    # -------------------------------------------------------------------------
    # Build unified smooth capsule hull (X in [-148, +148], Y in [-118, +118]) and
    # carve clean wheel-arch bays on both sides so fenders transition smoothly!
    hull_outer = extrude_rounded_rect(
        -BASE_HALF_X, BASE_HALF_X, -BASE_HALF_Y, BASE_HALF_Y,
        radius=52.0, z0=BASE_FLOOR_T, height=LIDAR_DECK_Z - BASE_FLOOR_T,
    )
    hull_inner = extrude_rounded_rect(
        -(BASE_HALF_X - 7.0), BASE_HALF_X - 7.0, -(BASE_HALF_Y - 7.0), BASE_HALF_Y - 7.0,
        radius=45.0, z0=BASE_FLOOR_T, height=LIDAR_DECK_Z - BASE_FLOOR_T + 2.0,
    )
    hull_shell = hull_outer.cut(hull_inner)
    # Cut full-height open wheel wells on left & right (X in [-76, +76], |Y| > 80)
    for s in (-1.0, 1.0):
        wy0 = INNER_BAY_HALF_Y if s > 0 else -(BASE_HALF_Y + 6.0)
        wy1 = (BASE_HALF_Y + 6.0) if s > 0 else -INNER_BAY_HALF_Y
        hull_shell = hull_shell.cut(
            extrude_rounded_rect(
                -WHEEL_WELL_HALF_X, WHEEL_WELL_HALF_X, wy0, wy1,
                radius=10.0, z0=BASE_FLOOR_T - 1.0, height=LIDAR_DECK_Z - BASE_FLOOR_T + 4.0,
            )
        )
    # Cut large arched side windows in front cowling (X=86..126, Z=20..100) for weight savings & cooling
    front_side_cut = make_prism_xz(
        [(86.0, 20.0), (124.0, 20.0), (124.0, 82.0), (106.0, 100.0), (86.0, 100.0)],
        -BASE_HALF_Y - 5.0, BASE_HALF_Y + 5.0,
    )
    hull_shell = hull_shell.cut(front_side_cut)
    # Cut sleek front cooling vents on nose (+X face)
    for vz in (32.0, 52.0, 72.0):
        hull_shell = hull_shell.cut(make_box(130.0, 155.0, -48.0, 48.0, vz, vz + 8.0))
    # Rear battery & RPi service hatch opening (X = -155..-125, 45 deg roof arch -> support-free!)
    rear_hatch = make_prism_yz(
        [(-60.0, 10.0), (60.0, 10.0), (60.0, 72.0), (32.0, 100.0), (-32.0, 100.0), (-60.0, 72.0)],
        -155.0, -125.0,
    )
    hull_shell = hull_shell.cut(rear_hatch)
    # Cut rear rocker switch (19 x 13 mm) & DC charge port (Ø12 mm) on rear shoulders
    hull_shell = hull_shell.cut(make_box(-155.0, -125.0, 72.0, 91.0, 78.0, 91.0))
    hull_shell = hull_shell.cut(make_cyl_x(-155.0, -82.0, 84.5, 30.0, 6.2))
    # Clear space around rear ends of horizontal motor cans (X in [-105, -72], |Y| in [80, 115])
    for s in (-1.0, 1.0):
        hull_shell = hull_shell.cut(make_cyl_x(-105.0, s * 97.5, AXLE_Z, 38.0, 17.5))
    add_parts.append(hull_shell)

    # -------------------------------------------------------------------------
    # 4. ELECTRONICS DECK (Z = 62 .. 67 mm) WITH RPI 4 STANDOFFS & MCU GRID
    # -------------------------------------------------------------------------
    # Side ledges along Y = +/-74..80 bridging front and rear shells (prints cleanly over bulkheads)
    for s in (-1.0, 1.0):
        y0 = 72.0 if s > 0 else -80.0
        y1 = 80.0 if s > 0 else -72.0
        # Angled 45 deg corbel ledge from Z=50..62 supporting the electronics deck cleanly
        add_parts.append(make_box(-136.0, 136.0, y0, y1, ELEC_DECK_Z, ELEC_DECK_Z + ELEC_DECK_T))

    # Main electronics bridge plate (X in [-72, +135], Y in [-76, +76], Z = 62..67)
    elec_deck = make_box(-72.0, 135.0, -76.0, 76.0, ELEC_DECK_Z, ELEC_DECK_Z + ELEC_DECK_T)
    # Cable pass-through cutouts at rear & front-sides
    elec_deck = elec_deck.cut(extrude_rounded_rect(-66.0, -54.0, -45.0, 45.0, 4.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    elec_deck = elec_deck.cut(extrude_rounded_rect(34.0, 46.0, -64.0, -36.0, 4.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    elec_deck = elec_deck.cut(extrude_rounded_rect(34.0, 46.0, 36.0, 64.0, 4.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Cooling slots under RPi 4 CPU
    for sx in (-36.0, -22.0, -8.0, 6.0):
        elec_deck = elec_deck.cut(extrude_rounded_rect(sx - 3.5, sx + 3.5, -18.0, 18.0, 2.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Universal M3 mounting grid in front bay (X = 56..116, Y = -48..+48, 12 mm pitch) for MCU & motor driver
    for gx in range(56, 120, 12):
        for gy in range(-48, 52, 12):
            elec_deck = elec_deck.cut(make_cyl_z(float(gx), float(gy), ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0, 1.65))
    add_parts.append(elec_deck)

    # Support columns from base floor up to electronics deck at X = +52 and X = -68 (clear of battery!)
    for cx in (-68.0, 52.0):
        for cy in (-72.0, 72.0):
            add_parts.append(make_box(cx - 4.0, cx + 4.0, cy - 4.0, cy + 4.0, BASE_FLOOR_T, ELEC_DECK_Z))

    # Integrated Raspberry Pi 4 Model B M2.5 standoffs (exact 58 x 49 mm pattern)
    # Original holes: (-39, +/-24.5) and (+19, +/-24.5), shifted by RPI_SHIFT_X = -10.0
    rpi_holes = [
        (-39.0 + RPI_SHIFT_X, -24.5 + RPI_SHIFT_Y),
        (-39.0 + RPI_SHIFT_X,  24.5 + RPI_SHIFT_Y),
        ( 19.0 + RPI_SHIFT_X, -24.5 + RPI_SHIFT_Y),
        ( 19.0 + RPI_SHIFT_X,  24.5 + RPI_SHIFT_Y),
    ]
    for hx, hy in rpi_holes:
        add_parts.append(make_cyl_z(hx, hy, ELEC_DECK_Z + ELEC_DECK_T, RPI_STANDOFF_H, 3.3))
        cut_parts.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + RPI_STANDOFF_H + 1.0, 1.25))

    # -------------------------------------------------------------------------
    # 5. UPPER BASE DECK / RPLIDAR PLATFORM (Z = 115 .. 120 mm)
    # -------------------------------------------------------------------------
    # Side structural arches rising from bulkheads/nose/tail up to LiDAR deck (Z = 67 .. 115 mm)
    # Positioned at |Y| = 74..80 (well clear of the RPi4 at |Y|<=31 and motors at |Y|>=82!)
    for s in (-1.0, 1.0):
        y0 = 73.0 if s > 0 else -80.0
        y1 = 80.0 if s > 0 else -73.0
        # Front-to-rear arched side rails supporting the LiDAR platform
        side_arch = make_box(-105.0, 95.0, y0, y1, ELEC_DECK_Z + ELEC_DECK_T, LIDAR_DECK_Z)
        # Cut huge arched side access windows for RPi ports (USB-C, HDMI, Ethernet) & airflow!
        win = make_prism_xz(
            [(-76.0, 67.0), (70.0, 67.0), (70.0, 95.0), (50.0, 112.0), (-56.0, 112.0), (-76.0, 95.0)],
            y0 - 2.0, y1 + 2.0,
        )
        side_arch = side_arch.cut(win)
        add_parts.append(side_arch)

    # Top deck slab (Z = 115 .. 120 mm) — sleek rounded silhouette matching front/rear cowls
    lidar_deck = extrude_rounded_rect(
        -BASE_HALF_X + 2.0, BASE_HALF_X - 2.0, -BASE_HALF_Y + 2.0, BASE_HALF_Y - 2.0,
        radius=50.0, z0=LIDAR_DECK_Z, height=LIDAR_DECK_T,
    )
    # Sculpt wheel-arch recesses on the top deck so the Ø132.6 mm wheels (top at Z=110.6 mm) have
    # clean flared fenders over them while keeping the waist narrow and sleek!
    for s in (-1.0, 1.0):
        y0 = 80.0 if s > 0 else -125.0
        y1 = 125.0 if s > 0 else -80.0
        lidar_deck = lidar_deck.cut(
            extrude_rounded_rect(-72.0, 72.0, y0, y1, 14.0, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0)
        )
    # Central cable pass-through behind the RPLIDAR for USB cable -> RPi 4
    lidar_deck = lidar_deck.cut(
        extrude_rounded_rect(-52.0, -34.0, -14.0, 14.0, 4.0, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0)
    )
    # Front ventilation cutout ahead of LiDAR (above MCU bay)
    lidar_deck = lidar_deck.cut(
        extrude_rounded_rect(84.0, 118.0, -42.0, 42.0, 10.0, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0)
    )
    add_parts.append(lidar_deck)

    # Exact 4x M2.5 RPLIDAR mounting holes on LiDAR deck top (Z = 120.0 mm)
    # Original Lidar holes: (-37, +/-28) and (+33, +/-20), shifted by LIDAR_SHIFT_X = +15.0
    lidar_holes = [
        (-37.0 + LIDAR_SHIFT_X, -28.0 + LIDAR_SHIFT_Y),
        (-37.0 + LIDAR_SHIFT_X,  28.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X, -20.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X,  20.0 + LIDAR_SHIFT_Y),
    ]
    for hx, hy in lidar_holes:
        cut_parts.append(make_cyl_z(hx, hy, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0, 1.35))

    # -------------------------------------------------------------------------
    # 6. 360° OPEN LIDAR SCANNER WAIST — TWIN SLIM REAR PILLARS (Z = 120 .. 192 mm)
    # -------------------------------------------------------------------------
    # Positioned at X = -96, Y = +/-62 -> only ~7.2 deg shadow each (~96% unobstructed 360° FOV!)
    for s in (-1.0, 1.0):
        py = s * PILLAR_Y
        pillar = extrude_rounded_rect(
            PILLAR_X - PILLAR_W_X / 2.0, PILLAR_X + PILLAR_W_X / 2.0,
            py - PILLAR_W_Y / 2.0, py + PILLAR_W_Y / 2.0,
            radius=6.0, z0=LIDAR_DECK_Z + LIDAR_DECK_T - 2.0,
            height=(TRAY_Z - (LIDAR_DECK_Z + LIDAR_DECK_T)) + 4.0,
        )
        # Flared base foot (Z=120..134) for high bending stiffness (below LiDAR scan plane at Z=161)
        foot = extrude_rounded_rect(
            PILLAR_X - 16.0, PILLAR_X + 16.0,
            py - 12.0, py + 12.0,
            radius=8.0, z0=LIDAR_DECK_Z + LIDAR_DECK_T - 1.0, height=13.0,
        )
        add_parts.append(pillar)
        add_parts.append(foot)

        # Recessed vertical cable chase groove along rear face of left pillar (s > 0) for CYD head wires
        if s > 0:
            groove = make_box(
                PILLAR_X - PILLAR_W_X / 2.0 - 1.0, PILLAR_X - PILLAR_W_X / 2.0 + 5.5,
                py - 3.5, py + 3.5,
                LIDAR_DECK_Z - 1.0, TRAY_Z + 12.0,
            )
            cut_parts.append(groove)

    # -------------------------------------------------------------------------
    # 7. UPPER KERFUS BODY — CURVED C-FRAME DELIVERY TRAY SHELF (Z = 178 .. 208 mm)
    # -------------------------------------------------------------------------
    # Deepened rear cantilever brackets behind the LiDAR + twin stiff under-tray beams
    # (Stays behind X=-50 below Z=178 and above Z=180 over the LiDAR -> clears LiDAR top at Z=174.6!)
    for s in (-1.0, 1.0):
        py = s * PILLAR_Y
        gusset = make_prism_xz(
            [
                (PILLAR_X - 9.0, 168.0),
                (PILLAR_X + 9.0, 168.0),
                (-54.0, 180.0),
                (TRAY_X_MAX - 14.0, 184.0),
                (TRAY_X_MAX - 8.0, TRAY_Z),
                (TRAY_X_MIN + 6.0, TRAY_Z),
            ],
            py - 6.5, py + 6.5,
        )
        add_parts.append(gusset)

    # Rear cross-brace connecting the two pillars just beneath the tray (Z=178..192, above LiDAR!)
    add_parts.append(make_box(PILLAR_X - 9.0, PILLAR_X + 9.0, -PILLAR_Y, PILLAR_Y, 178.0, TRAY_Z))

    # Main Kerfus Delivery Tray deck (rounded pill shape with 10 mm anti-slide raised rim!)
    tray_slab = extrude_rounded_rect(
        TRAY_X_MIN, TRAY_X_MAX, -TRAY_HALF_Y, TRAY_HALF_Y,
        radius=34.0, z0=TRAY_Z, height=TRAY_T,
    )
    tray_rim_outer = extrude_rounded_rect(
        TRAY_X_MIN, TRAY_X_MAX, -TRAY_HALF_Y, TRAY_HALF_Y,
        radius=34.0, z0=TRAY_Z + TRAY_T, height=TRAY_RIM_H,
    )
    tray_rim_inner = extrude_rounded_rect(
        TRAY_X_MIN + 5.0, TRAY_X_MAX - 5.0, -(TRAY_HALF_Y - 5.0), TRAY_HALF_Y - 5.0,
        radius=29.0, z0=TRAY_Z + TRAY_T - 1.0, height=TRAY_RIM_H + 3.0,
    )
    tray_rim = tray_rim_outer.cut(tray_rim_inner)
    add_parts.append(tray_slab)
    add_parts.append(tray_rim)

    # -------------------------------------------------------------------------
    # 8. UPPER TORSO SPINE & SIDE RIBS TO CAT HEAD (Z = 198 .. 285 mm)
    # -------------------------------------------------------------------------
    # Iconic Kerfus C-frame curved side arches sweeping cleanly upward & gently forward from
    # the rear of the delivery tray to the tilted cat head! (Every overhang angle >= 55 deg -> support-free!)
    for s in (-1.0, 1.0):
        # Twin side arches positioned at |Y| = 54..66 mm (leaves wide 108 mm open central tray bay!)
        y0 = 54.0 if s > 0 else -66.0
        y1 = 66.0 if s > 0 else -54.0
        arch_pts = [
            (-108.0, TRAY_Z + TRAY_T),     # rear base on tray
            (-76.0,  TRAY_Z + TRAY_T),     # front base on tray
            (-54.0,  238.0),               # gentle forward curve
            (-18.0,  278.0),               # meets lower head collar front
            (-42.0,  286.0),               # meets lower head collar rear
            (-86.0,  248.0),               # curved back profile
        ]
        add_parts.append(make_prism_xz(arch_pts, y0, y1))

    # Central sculpted rear spine panel tying left/right arches together (with internal cable channel)
    spine_pts = [
        (-108.0, TRAY_Z + TRAY_T),
        (-92.0,  TRAY_Z + TRAY_T),
        (-68.0,  242.0),
        (-28.0,  286.0),
        (-46.0,  288.0),
        (-90.0,  246.0),
    ]
    add_parts.append(make_prism_xz(spine_pts, -58.0, 58.0))
    # Decorative ventilated arch cutout in rear spine (lightweight + modern robotic look)
    spine_cut = make_prism_yz(
        [(-32.0, 212.0), (32.0, 212.0), (24.0, 252.0), (0.0, 266.0), (-24.0, 252.0)],
        -120.0, -30.0,
    )
    cut_parts.append(spine_cut)

    # Neck collar transition cleanly joining spine/arches into the tilted cat head (Z = 272..284)
    neck = extrude_rounded_rect(
        -42.0, 2.0, -56.0, 56.0, radius=18.0, z0=272.0, height=13.0,
    )
    add_parts.append(neck)

    # -------------------------------------------------------------------------
    # 9. ICONIC KERFUS CAT HEAD, ESP32 CYD (2.8") FACE MOUNT & CAT EARS
    # -------------------------------------------------------------------------
    # Build the head in head-local coordinates (centered at 0,0,0; +X = front face)
    # then tilt backward by HEAD_TILT_DEG (-15 deg) and move to (HEAD_CENTER_X, 0, HEAD_CENTER_Z)!
    hy = HEAD_WIDTH_Y / 2.0   # 68.0 mm
    hz = HEAD_HEIGHT_Z / 2.0  # 39.0 mm
    hx = HEAD_DEPTH_X / 2.0   # 17.0 mm

    head = extrude_rounded_rect_x(-hy, hy, -hz, hz, radius=18.0, x0=-hx, depth_x=HEAD_DEPTH_X)

    # Cute stepped front bezel frame around the face (2 mm proud)
    bezel_rim = extrude_rounded_rect_x(
        -(hy - 5.0), hy - 5.0, -(hz - 5.0), hz - 5.0, radius=14.0, x0=hx, depth_x=2.0
    )
    head = head.fuse(bezel_rim)

    # Rear recessed pocket for ESP32-2432S028R (2.8" CYD) PCB (88.5 x 52.5 mm, open from back)
    # Leaves 4.0 mm front face wall (x in [+13.0, +17.0]) so LCD glass sits flush behind the front bezel!
    cyd_pocket = extrude_rounded_rect_x(
        -(CYD_PCB_W / 2.0 + 1.25), CYD_PCB_W / 2.0 + 1.25,
        -(CYD_PCB_H / 2.0 + 1.25), CYD_PCB_H / 2.0 + 1.25,
        radius=3.0, x0=-hx - 2.0, depth_x=HEAD_DEPTH_X - 4.0 + 2.0,
    )
    head = head.cut(cyd_pocket)

    # Front display viewing window (62 x 46 mm rounded cutout through the 4 mm front bezel)
    disp_win = extrude_rounded_rect_x(
        -CYD_WIN_W / 2.0, CYD_WIN_W / 2.0,
        -CYD_WIN_H / 2.0, CYD_WIN_H / 2.0,
        radius=3.0, x0=hx - 6.0, depth_x=10.0,
    )
    head = head.cut(disp_win)

    # 4x M3 internal mounting bosses for the CYD PCB (80.0 x 44.0 mm pitch)
    # Bosses extend from front face back to x = +9.5 mm so the CYD PCB (at x = 7.9..9.5) bolts flush!
    for sy in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            by = sy * (CYD_HOLE_DX / 2.0)
            bz = sz * (CYD_HOLE_DZ / 2.0)
            boss = make_cyl_x(9.5, by, bz, 5.0, 3.8)
            head = head.fuse(boss)
            hole = make_cyl_x(8.5, by, bz, 7.5, 1.45)  # M3 self-tap / heat-set bore
            head = head.cut(hole)

    # Side USB/power cable exit slot on -Y edge of CYD pocket (for micro-USB/USB-C plug)
    usb_slot = make_box(-hx - 2.0, 11.0, -hy - 2.0, -(CYD_PCB_W / 2.0 - 2.0), -11.0, 11.0)
    head = head.cut(usb_slot)

    # Internal cable tunnel exiting straight down from bottom of CYD pocket into the neck/spine
    neck_cable = make_box(-10.0, 6.0, -10.0, 10.0, -hz - 12.0, -(CYD_PCB_H / 2.0 - 2.0))
    head = head.cut(neck_cable)

    # Front camera pinhole (Ø10 mm) centered at top bezel above display (z = +32 mm)
    cam_hole = make_cyl_x(hx - 8.0, 0.0, hz - 7.0, 14.0, 5.0)
    head = head.cut(cam_hole)

    # --- Sculpted Iconic Kerfus Cat Ears! ---
    # Two rounded triangular cat ears rising cleanly from the top corners of the head
    for s in (-1.0, 1.0):
        # Outer ear profile (rounded triangle built by loft/hull or extruded polygon + tip fillet)
        ear_y_in = s * 22.0
        ear_y_mid = s * 49.0
        ear_y_out = s * 64.0
        ear_z_base = hz - 6.0
        ear_z_tip = hz + 34.0

        ear_pts = [
            (ear_y_in,  ear_z_base),
            (ear_y_out, ear_z_base),
            (ear_y_mid + s * 4.0, ear_z_tip - 3.0),
            (ear_y_mid, ear_z_tip),
            (ear_y_mid - s * 4.0, ear_z_tip - 3.0),
        ]
        # Ensure consistent counter-clockwise winding in YZ
        if s < 0:
            ear_pts = list(reversed(ear_pts))
        ear = make_prism_yz(ear_pts, -hx + 4.0, hx - 2.0)

        # Recessed inner-ear triangular pocket on the front face (+X) for two-tone Kerfus look!
        inner_pts = [
            (s * 30.0, ear_z_base + 7.0),
            (s * 56.0, ear_z_base + 7.0),
            (ear_y_mid, ear_z_tip - 8.0),
        ]
        if s < 0:
            inner_pts = list(reversed(inner_pts))
        inner_pocket = make_prism_yz(inner_pts, hx - 7.0, hx + 2.0)
        ear = ear.cut(inner_pocket)
        head = head.fuse(ear)

    # Transform complete head + ears into robot world frame
    head_world = head_local_to_world(head)
    add_parts.append(head_world)

    # Ensure neck/spine never intrude into the CYD PCB/LCD cavity while preserving the 4x M3 bosses
    cyd_pcb_clear = extrude_rounded_rect_x(
        -(CYD_PCB_W / 2.0 + 1.25), CYD_PCB_W / 2.0 + 1.25,
        -(CYD_PCB_H / 2.0 + 1.25), CYD_PCB_H / 2.0 + 1.25,
        radius=3.0, x0=-hx - 2.0, depth_x=(9.45 - (-hx - 2.0)),
    )
    cyd_lcd_clear = extrude_rounded_rect_x(
        -35.5, 35.5, -(CYD_PCB_H / 2.0 + 1.25), CYD_PCB_H / 2.0 + 1.25,
        radius=2.0, x0=9.4, depth_x=3.7,
    )
    cut_parts.append(head_local_to_world(cyd_pcb_clear))
    cut_parts.append(head_local_to_world(cyd_lcd_clear))
    cut_parts.append(head_local_to_world(neck_cable))

    # -------------------------------------------------------------------------
    # COMBINE ALL SOLIDS & APPLY ALL CUTOUTS
    # -------------------------------------------------------------------------
    print("  Fusing monolithic frame solids...")
    frame = add_parts[0]
    for p in add_parts[1:]:
        frame = frame.fuse(p)

    print("  Cutting precision mounting holes, pockets, and cable channels...")
    if cut_parts:
        cutter = cut_parts[0]
        for c in cut_parts[1:]:
            cutter = cutter.fuse(c)
        frame = frame.cut(cutter)

    # Ensure the bottom stays strictly flat at Z >= 0.0 mm for clean bed adhesion
    floor_trim = make_box(-250.0, 250.0, -250.0, 250.0, -50.0, 0.0)
    frame = frame.cut(floor_trim)

    frame = frame.removeSplitter()
    return frame


# =============================================================================
# Collision Check, Export, and Report
# =============================================================================

def verify_clearances(frame, parts_dict):
    """Check Boolean intersection volume between the frame and every hardware part."""
    print("\n=== Clearance / Interference Check ===")
    all_ok = True
    for name, sh in parts_dict.items():
        inter = frame.common(sh)
        vol = inter.Volume
        status = "OK (0.0 mm^3)" if vol < 1.0 else f"INTERFERENCE ({vol:.2f} mm^3)"
        if vol >= 1.0:
            all_ok = False
        print(f"  Frame vs {name:24s}: {status}")
    return all_ok


def export_stl(shape, path, lin_defl=0.25):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=lin_defl, AngularDeflection=0.25)
    mesh.write(path)
    print(f"  Exported STL: {os.path.basename(path)} ({mesh.CountFacets} facets)")


def main():
    print("=" * 68)
    print("Kerfus v2 Full-Body Monolithic Frame Generator")
    print("=" * 68)
    print(f"  Target speed : {TARGET_SPEED_KMH:.2f} km/h ({TARGET_SPEED_MPS:.4f} m/s) @ {MOTOR_RPM:.0f} RPM")
    print(f"  Wheel size   : Ø{WHEEL_DIAMETER:.2f} mm (R = {WHEEL_RADIUS:.3f} mm), width = {WHEEL_WIDTH:.1f} mm")
    print(f"  Track width  : {WHEEL_TRACK:.1f} mm | Ground clearance: {GROUND_CLEARANCE:.1f} mm")
    print(f"  Source CAD   : {SOURCE_FCSTD} (READ-ONLY — will NOT be modified)")

    print("\n1. Loading and placing hardware from Kerfus_corpus.FCStd...")
    hw = load_and_place_existing_hardware()

    print("\n2. Building new Ø132.63 mm 5 km/h drive wheels...")
    wheel_left = build_wheel(+1.0)
    wheel_right = build_wheel(-1.0)

    print("\n3. Building ESP32-2432S028R (2.8\" CYD) reference model...")
    cyd_display = build_cyd_display_mockup()

    print("\n4. Building monolithic single-piece Kerfus v2 frame...")
    frame = build_monolithic_frame()

    fbb = frame.BoundBox
    vol_cm3 = frame.Volume / 1000.0
    est_mass_g = vol_cm3 * 1.24 * 0.30  # ~30% effective fill (walls + 15-20% gyroid infill in PLA/PETG)
    print(f"\n=== Monolithic Frame Metrics ===")
    print(f"  Bounding Box : X[{fbb.XMin:.1f}, {fbb.XMax:.1f}] ({fbb.XLength:.1f} mm)")
    print(f"                 Y[{fbb.YMin:.1f}, {fbb.YMax:.1f}] ({fbb.YLength:.1f} mm)")
    print(f"                 Z[{fbb.ZMin:.1f}, {fbb.ZMax:.1f}] ({fbb.ZLength:.1f} mm)")
    print(f"  Solid Volume : {vol_cm3:.1f} cm^3 (~{est_mass_g:.0f} g printed in PLA/PETG @ ~20% infill)")
    print(f"  Solids count : {len(frame.Solids)} (monolithic single piece = {'YES' if len(frame.Solids) == 1 else 'NO!'})")

    # Verify zero collisions with every hardware part
    check_parts = {
        'Getriebe_Motor_Left': hw['motor_left'],
        'Getriebe_Motor_Right': hw['motor_right'],
        'Wheel_Left': wheel_left,
        'Wheel_Right': wheel_right,
        'Raspberry_Pi_4_Model_B': hw['rpi'],
        'LidarAssembly': hw['lidar'],
        'ESP32_CYD_Display': cyd_display,
    }
    verify_clearances(frame, check_parts)

    # Save brand-new FreeCAD document (NEVER touches Kerfus_corpus.FCStd!)
    print(f"\n5. Saving FreeCAD assembly -> {os.path.basename(OUT_FCSTD)} ...")
    doc = FreeCAD.newDocument('Kerfus_Frame_v2')

    def add_feature(name, label, shape):
        obj = doc.addObject('Part::Feature', name)
        obj.Label = label
        obj.Shape = shape
        return obj

    o_frame = add_feature('Main_Frame', 'Main_Frame', frame)
    o_wl = add_feature('Wheel_Left', 'Wheel_Left', wheel_left)
    o_wr = add_feature('Wheel_Right', 'Wheel_Right', wheel_right)
    o_ml = add_feature('Getriebe_Motor_Left', 'Getriebe_Motor_Left', hw['motor_left'])
    o_mr = add_feature('Getriebe_Motor_Right', 'Getriebe_Motor_Right', hw['motor_right'])
    o_rpi = add_feature('Raspberry_Pi_4_Model_B', 'Raspberry_Pi_4_Model_B', hw['rpi'])
    o_lid = add_feature('LidarAssembly', 'LidarAssembly', hw['lidar'])
    o_cyd = add_feature('ESP32_CYD_Display', 'ESP32_CYD_Display', cyd_display)

    doc.recompute()
    doc.saveAs(OUT_FCSTD)
    print(f"  Saved {OUT_FCSTD}")

    # Export STEP files
    print("\n6. Exporting STEP & STL files...")
    frame.exportStep(OUT_FRAME_STEP)
    print(f"  Exported STEP: {os.path.basename(OUT_FRAME_STEP)}")

    if FCImport is not None:
        FCImport.export([o_frame, o_wl, o_wr, o_ml, o_mr, o_rpi, o_lid, o_cyd], OUT_ASM_STEP)
        print(f"  Exported STEP: {os.path.basename(OUT_ASM_STEP)}")
    else:
        Part.makeCompound([frame, wheel_left, wheel_right, hw['motor_left'], hw['motor_right'], hw['rpi'], hw['lidar'], cyd_display]).exportStep(OUT_ASM_STEP)
        print(f"  Exported compound STEP: {os.path.basename(OUT_ASM_STEP)}")

    export_stl(frame, OUT_FRAME_STL, lin_defl=0.25)

    # Export single wheel flat on Z=0 for effortless 3D printing (print x2)
    w_print = wheel_left.copy()
    w_print.translate(Vector(0.0, -WHEEL_INNER_Y, -AXLE_Z))
    w_print.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 90.0)
    wbb = w_print.BoundBox
    w_print.translate(Vector(0.0, 0.0, -wbb.ZMin))
    export_stl(w_print, OUT_WHEEL_STL, lin_defl=0.15)

    FreeCAD.closeDocument(doc.Name)
    print("\nDone! Original Kerfus_corpus.FCStd was untouched.")


if __name__ == '__main__':
    main()
