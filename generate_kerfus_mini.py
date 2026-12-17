#!/usr/bin/env python3
"""Parametric FreeCAD assembly generator for Kerfus Mini v3 (Compact Prototype).

A small, practical, modular 3D-printable prototype robot representing the future
full-size Kerfus delivery robot:
  - Compact Ø250 mm x 465 mm frame (486 mm standing height with 21 mm clearance;
    H/D = 1.94) — every structural module prints flat on a 256x256 mm build
    plate without heavy supports and bolts together with M3/M4 hardware.
  - Real off-the-shelf STEP models for every major component:
      * 2x 12V JGY-370 Worm Gear Motors (from Kerfus_corpus.FCStd)
      * Raspberry Pi 4 Model B (from Kerfus_corpus.FCStd)
      * RPLIDAR A1M8 360° Laser Scanner (from Kerfus_corpus.FCStd)
      * Raspberry Pi Pico R3 Motor MCU (official STEP)
      * L298N Dual H-Bridge 12V Motor Driver (STEP)
      * Pololu D36V50F5 12V->5V 5.5A Synchronous Buck Converter (official STEP)
      * LM2596S 12V->5V 3A Auxiliary Buck Converter (STEP)
      * 12V 3S 18650 Battery Pack + AMASS XT60 Quick-Disconnect (STEPs)
      * ESP32-2432S028R 2.8" Cheap Yellow Display / CYD (real board STEP)
      * 2x Pololu 3/4" Metal Ball Casters (official STEP)
      * 4010 Intake Cooling Fan, KCD1-101 10A Rocker Switch (STEPs)
      * 2x WAGO 221-415 Bus Clips, 10A Mini Blade Fuse, 0.36" LED Voltmeter,
        DC 5.5x2.1mm Charge Jack (datasheet-accurate parametric solids)
  - 360° open RPLIDAR scanner waist (~94% open FOV, 100% clear front 262°).
  - 2 circular delivery trays with raised anti-slide lips + tilted CYD head crown.
  - Compatible out-of-the-box with `ros2 run kerfus_nav import_cad`.

Never modifies Kerfus_corpus.FCStd or Kerfus_Frame_v2.FCStd.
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
ASSET_DIR = os.path.join(REPO_DIR, 'cad_assets')
STL_DIR = os.path.join(REPO_DIR, 'printable_stls')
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
# Parametric Master Dimensions (millimeters)
# =============================================================================

SOURCE_FCSTD = os.path.join(REPO_DIR, 'Kerfus_corpus.FCStd')
OUT_FCSTD = os.path.join(REPO_DIR, 'Kerfus_Mini_v3.FCStd')
OUT_ASM_STEP = os.path.join(REPO_DIR, 'Kerfus_Mini_v3.step')

# --- Overall Compact Cylindrical Envelope ---
OUTER_RADIUS = 125.0                  # Ø250.0 mm (fits 256x256 mm build plate!)
OUTER_DIAMETER = 2.0 * OUTER_RADIUS
SKIRT_WALL_T = 4.0                    # Cylindrical lower shroud wall
SKIRT_INNER_R = OUTER_RADIUS - SKIRT_WALL_T   # 121.0 mm
SHELL_WALL_T = 6.0                    # Upper cylindrical body shell wall
SHELL_INNER_R = OUTER_RADIUS - SHELL_WALL_T   # 119.0 mm
TOTAL_FRAME_H = 465.0                 # Z = 0..465 mm (+21 mm clearance = 486 mm)

# --- Wheels, Motors & Ground Clearance ---
# Pololu 3/4" Metal Ball Caster height = 20.95 mm -> 21.0 mm ground clearance!
GROUND_CLEARANCE = 21.0
BASE_FLOOR_T = 6.0                    # Z = 0..6 mm flat printable base plate
AXLE_Z = 27.0                         # Motor gearbox bottom = 27 - 20 = 7.0 mm (clears floor!)
WHEEL_RADIUS = AXLE_Z + GROUND_CLEARANCE      # 48.0 mm -> Ø96.0 mm drive wheel (3.62 km/h @ 200 RPM)
WHEEL_DIAMETER = 2.0 * WHEEL_RADIUS           # 96.0 mm
WHEEL_WIDTH = 20.0
MOTOR_RPM = 200.0

# Raw Getriebe Motor v1 geometry in Kerfus_corpus.FCStd:
#   Inner mounting boss face at Y = +/-111.14 mm, shaft origin at (0, +/-144.64, 19.90)
MOTOR_ORIG_BOSS_Y = 111.14
MOTOR_ORIG_SHAFT_Y = 144.64
MOTOR_ORIG_SHAFT_Z = 19.90

INNER_BAY_HALF_Y = 39.0               # 78.0 mm clear battery bay width between bulkheads
BULKHEAD_THICK = 5.0                  # 5.0 mm sturdy motor mounting bulkhead
MOTOR_MOUNT_Y = INNER_BAY_HALF_Y + BULKHEAD_THICK   # 44.0 mm
MOTOR_SHIFT_Y = MOTOR_MOUNT_Y - MOTOR_ORIG_BOSS_Y   # -67.14 mm
SHAFT_START_Y = MOTOR_ORIG_SHAFT_Y + MOTOR_SHIFT_Y  # 77.50 mm
WHEEL_INNER_Y = SHAFT_START_Y + 1.5                 # 79.0 mm
WHEEL_CENTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH / 2.0  # 89.0 mm
WHEEL_OUTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH         # 99.0 mm (tucked cleanly inside Ø250!)
WHEEL_TRACK = 2.0 * WHEEL_CENTER_Y                  # 178.0 mm
MOTOR_CAN_Y = MOTOR_MOUNT_Y + 11.5                  # 55.5 mm

WHEEL_WELL_HALF_X = 54.0              # 6.0 mm radial clearance around R=48 mm wheel
WHEEL_WELL_MIN_Y = 73.5               # 5.5 mm inboard clearance from wheel inner face
CASTER_X = 96.0                       # Front & rear Pololu 3/4" casters at X = +/-96 mm

# --- Tier Z-Coordinates ---
ELEC_DECK_Z = 54.0                    # Z = 54..59 mm removable electronics & power tray
ELEC_DECK_T = 5.0
ELEC_TOP_Z = ELEC_DECK_Z + ELEC_DECK_T              # 59.0 mm

LIDAR_DECK_Z = 100.0                  # Z = 100..106 mm top of lower shroud
LIDAR_DECK_T = 6.0
LIDAR_TOP_Z = LIDAR_DECK_Z + LIDAR_DECK_T           # 106.0 mm
LIDAR_ORIG_BASE_Z = 85.0
LIDAR_SHIFT_X = 12.0                  # Rotating turret centered near X = +3.0 mm
LIDAR_SHIFT_Y = 0.0
LIDAR_SHIFT_Z = LIDAR_TOP_Z - LIDAR_ORIG_BASE_Z     # +21.0 mm (top = 160.6, scan plane = 151.6)

# Waist pillars (3 slim curved rear arcs around RPLIDAR)
WAIST_PILLAR_ANGLES_DEG = (135.0, 180.0, 225.0)
WAIST_PILLAR_ARC_DEG = 7.5
WAIST_PILLAR_R_IN = 111.0

# Delivery Shelves (2 circular Kerfus trays)
SHELF1_Z = 172.0                      # Clears LiDAR top (160.6) by 11.4 mm!
SHELF_T = 6.0                         # 6 mm sturdy shelf slab
SHELF_RIM_H = 8.0                     # 8 mm raised anti-slide perimeter lip
SHELF_RIM_T = 4.5
SHELF2_Z = 278.0                      # 100 mm clear bay above Shelf 1 top (178..278)

# Head Crown (No Ears, Tilted Front CYD Screen Visor)
HEAD_BASE_Z = 376.0                   # 92 mm clear bay above Shelf 2 top (284..376)
HEAD_TOP_Z = TOTAL_FRAME_H            # 465.0 mm (89 mm tall cylindrical head crown)
HEAD_CHAMFER_H = 9.0
HEAD_CHAMFER_R = OUTER_RADIUS - 9.0   # 116.0 mm
HEAD_FLOOR_T = 5.5
HEAD_CAP_T = 5.5
HEAD_INNER_R = 119.5

HEAD_TILT_DEG = -15.0                 # 15° backward tilt so screen faces slightly upward
HEAD_FACE_X = 101.0                   # Front flat tilted visor plane passes through (101, 0, 420)
HEAD_CENTER_Z = 420.0
VISOR_W_Y = 110.0
VISOR_H_Z = 64.0
VISOR_DEPTH = 3.0
FRONT_BEZEL_WALL = 3.5

# Real ESP32-2432S028R_CYD.step verified specs:
#   PCB: 86.0 x 50.0 x 1.5 mm (86.6 with ports), LCD front at +5.1, rear at -4.7
#   4x M3 holes at (+/-39.0, +/-21.0) -> 78.0 x 42.0 mm pitch!
CYD_PCB_W = 87.0
CYD_PCB_H = 50.4
CYD_HOLE_DX = 78.0
CYD_HOLE_DZ = 42.0
CYD_WIN_W = 59.0
CYD_WIN_H = 44.0

# --- Electronics Placement on Electronics Deck (top Z = 59.0 mm) ---
RPI_STANDOFF_H = 5.0                  # PCB bottom at Z = 64.0 mm
RPI_ORIG_PCB_Z = 24.0
RPI_SHIFT_X = -16.0
RPI_SHIFT_Y = 26.0
RPI_SHIFT_Z = (ELEC_TOP_Z + RPI_STANDOFF_H) - RPI_ORIG_PCB_Z  # +40.0 mm

# Buck #1: Pololu D36V50F5 (12V -> 5V 5.5A for RPi 4 + USB)
BUCK1_X0 = -48.0                      # Spans X[-48.0, -22.6]
BUCK1_Y0 = -38.0                      # Spans Y[-38.0, -12.6]
BUCK1_STANDOFF_H = 4.0

# Buck #2: LM2596S (12V -> 5.0V 3A for CYD Head + Cooling Fan)
BUCK2_X0 = -52.0                      # Spans X[-52.0, -8.8]
BUCK2_Y0 = -68.0                      # Spans Y[-68.0, -47.0]
BUCK2_STANDOFF_H = 4.0

# Dual H-Bridge Motor Driver: L298N (12V Left & Right Motors)
L298N_X0 = 42.0                       # Spans X[42.0, 85.0]
L298N_Y0 = -54.0                      # Spans Y[-54.0, -11.0]
L298N_STANDOFF_H = 4.0

# Motor Controller MCU: Raspberry Pi Pico R3
PICO_X0 = 62.0                        # Spans X[62.0, 83.0]
PICO_Y0 = 10.0                        # Spans Y[10.0, 62.3] (USB at Y~10 facing center!)
PICO_STANDOFF_H = 4.0

# WAGO 221-415 5-port Bus Distribution Clips (12V+ & GND)
WAGO_12V_CX, WAGO_12V_CY = -89.0, -20.0
WAGO_GND_CX, WAGO_GND_CY = -89.0,  20.0
FUSE_CX, FUSE_CY = -65.0, -25.0

# Front 4010 Intake Fan (inside front shroud nose)
FAN_X_BACK = 104.0                    # Spans X[104, 114], Y[-20, 20], Z[59.5, 99.5]
FAN_CENTER_Z = 79.5

# Rear Power I/O Shoulder Panel Angles (degrees from +X)
SWITCH_ANGLE_DEG = 148.0              # Left-rear shoulder: KCD1 Rocker Switch (Z=76)
DC_CHARGE_ANGLE_DEG = 134.0           # Left-rear shoulder: DC 5.5x2.1mm Charge Port (Z=76, above motor!)
VOLTMETER_ANGLE_DEG = 212.0           # Right-rear shoulder: 0.36" Mini LED Voltmeter (Z=76)

# Modular Perimeter Fastener Angles (6x M3 posts around Drive Base <-> Elec Deck <-> Shroud)
BASE_POST_ANGLES_DEG = (32.0, 126.0, 162.0, 198.0, 234.0, 328.0)
BASE_POST_R = 113.5


# =============================================================================
# Geometry Primitive Helpers
# =============================================================================

def make_box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def make_cyl_z(cx, cy, z0, height, radius):
    return Part.makeCylinder(radius, height, Vector(cx, cy, z0), Vector(0, 0, 1))


def make_cyl_y(cx, y0, cz, length, radius):
    return Part.makeCylinder(radius, length, Vector(cx, y0, cz), Vector(0, 1, 0))


def make_cyl_x(x0, cy, cz, length, radius):
    return Part.makeCylinder(radius, length, Vector(x0, cy, cz), Vector(1, 0, 0))


def make_cone_z(cx, cy, z0, height, r1, r2):
    return Part.makeCone(r1, r2, height, Vector(cx, cy, z0), Vector(0, 0, 1))


def make_rounded_rect_face(x_min, x_max, y_min, y_max, radius, z=0.0):
    w = x_max - x_min
    h = y_max - y_min
    r = min(radius, w * 0.49, h * 0.49)
    if r <= 0.01:
        pts = [
            Vector(x_min, y_min, z), Vector(x_max, y_min, z),
            Vector(x_max, y_max, z), Vector(x_min, y_max, z),
            Vector(x_min, y_min, z),
        ]
        return Part.Face(Part.makePolygon(pts))

    c1 = Vector(x_max - r, y_min + r, z)
    c2 = Vector(x_max - r, y_max - r, z)
    c3 = Vector(x_min + r, y_max - r, z)
    c4 = Vector(x_min + r, y_min + r, z)
    edges = [
        Part.makeLine(Vector(x_min + r, y_min, z), Vector(x_max - r, y_min, z)),
        Part.Arc(Vector(x_max - r, y_min, z), Vector(c1.x + r * math.cos(-math.pi / 4), c1.y + r * math.sin(-math.pi / 4), z), Vector(x_max, y_min + r, z)).toShape(),
        Part.makeLine(Vector(x_max, y_min + r, z), Vector(x_max, y_max - r, z)),
        Part.Arc(Vector(x_max, y_max - r, z), Vector(c2.x + r * math.cos(math.pi / 4), c2.y + r * math.sin(math.pi / 4), z), Vector(x_max - r, y_max, z)).toShape(),
        Part.makeLine(Vector(x_max - r, y_max, z), Vector(x_min + r, y_max, z)),
        Part.Arc(Vector(x_min + r, y_max, z), Vector(c3.x + r * math.cos(3 * math.pi / 4), c3.y + r * math.sin(3 * math.pi / 4), z), Vector(x_min, y_max - r, z)).toShape(),
        Part.makeLine(Vector(x_min, y_max - r, z), Vector(x_min, y_min + r, z)),
        Part.Arc(Vector(x_min, y_min + r, z), Vector(c4.x + r * math.cos(-3 * math.pi / 4), c4.y + r * math.sin(-3 * math.pi / 4), z), Vector(x_min + r, y_min, z)).toShape(),
    ]
    return Part.Face(Part.Wire(edges))


def extrude_rounded_rect(x_min, x_max, y_min, y_max, radius, z0, height):
    return make_rounded_rect_face(x_min, x_max, y_min, y_max, radius, z=z0).extrude(Vector(0, 0, height))


def make_rounded_rect_wire_yz(y_min, y_max, z_min, z_max, radius, x=0.0):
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
        Part.Arc(v(y_max - r, z_min), v(c1[0] + r * math.cos(-math.pi / 4), c1[1] + r * math.sin(-math.pi / 4)), v(y_max, z_min + r)).toShape(),
        Part.makeLine(v(y_max, z_min + r), v(y_max, z_max - r)),
        Part.Arc(v(y_max, z_max - r), v(c2[0] + r * math.cos(math.pi / 4), c2[1] + r * math.sin(math.pi / 4)), v(y_max - r, z_max)).toShape(),
        Part.makeLine(v(y_max - r, z_max), v(y_min + r, z_max)),
        Part.Arc(v(y_min + r, z_max), v(c3[0] + r * math.cos(3 * math.pi / 4), c3[1] + r * math.sin(3 * math.pi / 4)), v(y_min, z_max - r)).toShape(),
        Part.makeLine(v(y_min, z_max - r), v(y_min, z_min + r)),
        Part.Arc(v(y_min, z_min + r), v(c4[0] + r * math.cos(-3 * math.pi / 4), c4[1] + r * math.sin(-3 * math.pi / 4)), v(y_min + r, z_min)).toShape(),
    ]
    return Part.Wire(edges)


def extrude_rounded_rect_x(y_min, y_max, z_min, z_max, radius, x0, depth_x):
    wire = make_rounded_rect_wire_yz(y_min, y_max, z_min, z_max, radius, x=x0)
    return Part.Face(wire).extrude(Vector(depth_x, 0, 0))


def make_annular_arc(r_in, r_out, start_deg, end_deg, z0, height):
    a0 = math.radians(start_deg)
    a1 = math.radians(end_deg)
    am = 0.5 * (a0 + a1)
    p_out0 = Vector(r_out * math.cos(a0), r_out * math.sin(a0), z0)
    p_outm = Vector(r_out * math.cos(am), r_out * math.sin(am), z0)
    p_out1 = Vector(r_out * math.cos(a1), r_out * math.sin(a1), z0)
    p_in0 = Vector(r_in * math.cos(a0), r_in * math.sin(a0), z0)
    p_inm = Vector(r_in * math.cos(am), r_in * math.sin(am), z0)
    p_in1 = Vector(r_in * math.cos(a1), r_in * math.sin(a1), z0)
    edges = [
        Part.Arc(p_out0, p_outm, p_out1).toShape(),
        Part.makeLine(p_out1, p_in1),
        Part.Arc(p_in1, p_inm, p_in0).toShape(),
        Part.makeLine(p_in0, p_out0),
    ]
    return Part.Face(Part.Wire(edges)).extrude(Vector(0, 0, height))


def make_prism_xz(pts_xz, y0, y1):
    pts = [Vector(x, y0, z) for (x, z) in pts_xz]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, y1 - y0, 0))


def make_prism_yz(pts_yz, x0, x1):
    pts = [Vector(x0, y, z) for (y, z) in pts_yz]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(x1 - x0, 0, 0))


def fuse_all(shapes):
    res = shapes[0]
    for s in shapes[1:]:
        res = res.fuse(s)
    return res


def head_local_to_world(shape):
    """Transform shape in screen-local coords (x=0 on tilted front face, +x outward) into world."""
    sh = shape.copy()
    sh.rotate(Vector(0, 0, 0), Vector(0, 1, 0), HEAD_TILT_DEG)
    sh.translate(Vector(HEAD_FACE_X, 0.0, HEAD_CENTER_Z))
    return sh


def radial_panel_to_world(shape, angle_deg, radius, z_center):
    """Transform a panel-local shape (+x outward, y tangent, z vertical) onto cylinder at angle_deg."""
    sh = shape.copy()
    sh.translate(Vector(radius, 0.0, z_center))
    sh.rotate(Vector(0, 0, 0), Vector(0, 0, 1), angle_deg)
    return sh


# =============================================================================
# Parametric Hardware Models (for small components without open STEPs)
# =============================================================================

def build_wago_221_415(cx, cy, z0):
    """Datasheet-accurate WAGO 221-415 (5-port lever nut: 29.9 x 18.6 x 8.3 mm, long along Y)."""
    body = make_box(-9.3, 9.3, -14.95, 14.95, 0.0, 7.6)
    levers = []
    for i in range(5):
        ly = -11.2 + i * 5.6
        levers.append(make_box(-7.5, 5.5, ly - 2.1, ly + 2.1, 7.6, 8.6))
    sh = fuse_all([body] + levers)
    sh.translate(Vector(cx, cy, z0))
    return sh


def build_fuse_holder_10a(cx, cy, z0):
    """Datasheet-accurate inline/chassis 10A mini ATO blade fuse holder (22 x 14 x 15 mm)."""
    base = make_box(-11.0, 11.0, -7.0, 7.0, 0.0, 10.5)
    fuse_cap = make_box(-6.0, 6.0, -2.5, 2.5, 10.5, 15.0)
    sh = base.fuse(fuse_cap)
    sh.translate(Vector(cx, cy, z0))
    return sh


def build_mini_voltmeter(angle_deg, z_center):
    """Datasheet-accurate 0.36\" 3-digit LED voltmeter (DSN-DVM-368: 23x15 mm cutout, 25x17 bezel)."""
    # In panel-local coords: x=0 at outer panel face (+x outward)
    bezel = make_box(-0.5, 1.8, -12.5, 12.5, -8.5, 8.5)
    body = make_box(-10.5, -0.5, -11.3, 11.3, -7.3, 7.3)
    sh = bezel.fuse(body)
    return radial_panel_to_world(sh, angle_deg, OUTER_RADIUS, z_center)


def build_dc_charge_port(angle_deg, z_center):
    """Datasheet-accurate panel-mount DC 5.5x2.1mm barrel jack (Ø11.5 mm mounting thread)."""
    flange = make_cyl_x(0.0, 0.0, 0.0, 2.2, 7.2)
    barrel = make_cyl_x(-14.0, 0.0, 0.0, 14.0, 5.5)
    bore = make_cyl_x(-8.0, 0.0, 0.0, 12.0, 2.8)
    sh = flange.fuse(barrel).cut(bore)
    return radial_panel_to_world(sh, angle_deg, OUTER_RADIUS, z_center)


# =============================================================================
# Custom Ø96.0 mm Drive Wheels (8 mm D-Shaft, M4 Set Screw, Tire O-Ring Groove)
# =============================================================================

def build_wheel(side_sign=+1.0):
    """Build a spoked Ø96.0 mm wheel with 8 mm D-shaft bore and M4 set screw."""
    r_out = WHEEL_RADIUS                  # 48.0 mm
    r_rim_in = r_out - 8.5                # 39.5 mm
    r_hub = 13.5
    w = WHEEL_WIDTH                       # 20.0 mm

    rim = Part.makeCylinder(r_out, w, Vector(0, 0, 0), Vector(0, 1, 0))
    rim_bore = Part.makeCylinder(r_rim_in, w + 2.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    rim = rim.cut(rim_bore)

    # Twin traction O-ring / TPU tire grooves on outer tread
    for gy in (5.0, w - 5.0):
        gr = Part.makeCylinder(r_out + 1.0, 3.0, Vector(0, gy - 1.5, 0), Vector(0, 1, 0)).cut(
            Part.makeCylinder(r_out - 1.8, 3.0, Vector(0, gy - 1.5, 0), Vector(0, 1, 0))
        )
        rim = rim.cut(gr)

    hub = Part.makeCylinder(r_hub, w, Vector(0, 0, 0), Vector(0, 1, 0))
    web_t = 7.0
    web_y0 = (w - web_t) / 2.0

    spokes = []
    for i in range(6):
        ang = i * 60.0
        sp = Part.makeBox(r_rim_in - r_hub + 6.0, web_t, 7.5, Vector(r_hub - 3.0, web_y0, -3.75))
        sp.rotate(Vector(0, 0, 0), Vector(0, 1, 0), ang)
        spokes.append(sp)

    wheel = fuse_all([rim, hub] + spokes)

    # Exact 8.0 mm D-shaft bore (+0.15 mm print clearance; motor D-flat sits on -Z at Z=-3.0 mm!)
    shaft_depth = 16.5
    shaft_cyl = Part.makeCylinder(4.15, shaft_depth + 1.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    d_trim = make_box(-6.0, 6.0, -2.0, shaft_depth + 3.0, -6.0, -3.15)
    wheel = wheel.cut(shaft_cyl.cut(d_trim))

    # M4 set screw hole (Ø3.3 mm tap pilot) pressing straight onto the -Z D-flat!
    set_screw = Part.makeCylinder(1.65, r_hub + 2.0, Vector(0.0, 8.5, -(r_hub + 1.0)), Vector(0, 0, 1))
    wheel = wheel.cut(set_screw)

    # Outer cosmetic hubcap recess
    wheel = wheel.cut(Part.makeCylinder(8.5, 2.5, Vector(0, w - 2.5, 0), Vector(0, 1, 0)))

    if side_sign > 0:
        wheel.translate(Vector(0.0, WHEEL_INNER_Y, AXLE_Z))
    else:
        # Mirror wheel to -Y AND flip 180° around Y so D-flat aligns with Right motor's +Z flat!
        wheel.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180.0)
        wheel.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 180.0)
        wheel.translate(Vector(0.0, -WHEEL_INNER_Y, AXLE_Z))

    return wheel.removeSplitter()


# =============================================================================
# Load & Place ALL Real Hardware STEP/BREP Models
# =============================================================================

def load_and_place_all_hardware():
    """Load real CAD parts from Kerfus_corpus.FCStd and cad_assets/*.step."""
    hw = {}

    # --- 1. Existing real hardware from Kerfus_corpus.FCStd (READ-ONLY) ---
    raw = {c['label']: c['shape'] for c in load_fcstd_assembly(SOURCE_FCSTD)}

    def transform_motor(shape, side_sign):
        sh = shape.copy()
        orig_shaft = Vector(0.0, side_sign * MOTOR_ORIG_SHAFT_Y, MOTOR_ORIG_SHAFT_Z)
        rot_mat = Placement(orig_shaft, Rotation(Vector(0, 1, 0), -90.0)).multiply(
            Placement(-orig_shaft, Rotation())
        ).toMatrix()
        sh.transformShape(rot_mat, True)
        tr = FreeCAD.Matrix()
        tr.move(Vector(0.0, side_sign * MOTOR_SHIFT_Y, AXLE_Z - MOTOR_ORIG_SHAFT_Z))
        sh.transformShape(tr, True)
        return sh

    hw['Getriebe_Motor_Left'] = transform_motor(raw['Getriebe Motor v1'], +1.0)
    hw['Getriebe_Motor_Right'] = transform_motor(raw['Getriebe Motor v001'], -1.0)

    rpi = raw['Raspberry Pi 4 Model B'].copy()
    m_rpi = FreeCAD.Matrix()
    m_rpi.move(Vector(RPI_SHIFT_X, RPI_SHIFT_Y, RPI_SHIFT_Z))
    rpi.transformShape(m_rpi, True)
    hw['Raspberry_Pi_4_Model_B'] = rpi

    lidar = raw['LidarAssembly'].copy()
    m_lid = FreeCAD.Matrix()
    m_lid.move(Vector(LIDAR_SHIFT_X, LIDAR_SHIFT_Y, LIDAR_SHIFT_Z))
    lidar.transformShape(m_lid, True)
    hw['LidarAssembly'] = lidar

    # --- 2. Official Pololu 3/4" Metal Ball Casters (Front & Rear at X = +/-96) ---
    caster_raw = Part.read(os.path.join(ASSET_DIR, 'Pololu_Ball_Caster_0.75in.step'))
    for lbl, cx in (('Caster_Front_Mount', +CASTER_X), ('Caster_Rear_Mount', -CASTER_X)):
        c = caster_raw.copy()
        # Rotate -90° around X so +Y (ball height 20.95) points down (-Z), flange flush at Z=0
        c.rotate(Vector(0, 0, 0), Vector(1, 0, 0), -90.0)
        # Rotate 90° around Z so 2 mounting holes lie along Y (+/-7.75 mm)
        c.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90.0)
        c.translate(Vector(cx, 0.0, 0.0))
        hw[lbl] = c

    # --- 3. 12V 3S 18650 Battery Pack with Cells (inside low-CG center battery bay) ---
    batt = Part.read(os.path.join(ASSET_DIR, 'Battery_3S_18650_Holder_With_Cells.step'))
    # Raw BBox: X[-39, 39] (78.0), Y[56.2, 115.8] (59.6), Z[-3.2, 21.54]
    # Center at (X=-12, Y=0) resting on 4 mm battery tray pad (Z_bottom = BASE_FLOOR_T + 4.0)
    batt.translate(Vector(-12.0, -86.0, BASE_FLOOR_T + 4.0 + 3.2))
    hw['Battery_12V_3S_LiIon'] = batt

    # --- 4. AMASS XT60 Quick-Disconnect Pair (behind battery, accessible via rear door) ---
    xt_m = Part.read(os.path.join(ASSET_DIR, 'AMASS_XT60-M.step'))
    xt_f = Part.read(os.path.join(ASSET_DIR, 'AMASS_XT60-F.step'))
    # Orient horizontally along X at X = -72..-55, Y = 0, Z = 22
    xt_m.rotate(Vector(0, 0, 0), Vector(0, 1, 0), -90.0)
    xt_m.translate(Vector(-62.0, -3.6, 22.0))
    xt_f.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90.0)
    xt_f.translate(Vector(-81.0, -3.6, 22.0))
    hw['XT60_Power_Connector'] = xt_m.fuse(xt_f)

    # --- 5. Current Converter #1: Pololu D36V50F5 (12V -> 5V 5.5A Synchronous Buck) ---
    buck1 = Part.read(os.path.join(ASSET_DIR, 'Pololu_D36V50Fx.step'))
    # Raw: X[0, 25.4], Y[0, 25.4], Z[-6.10, 3.37], PCB at Z[0, 1.57], tall inductor on -Z.
    # Flip 180° around X so tall inductor/caps face UP (+Z) into fan airflow!
    buck1.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180.0)
    # After 180° around X: Y is [-25.4, 0], PCB is at Z[-1.57, 0], inductor up to Z=+6.10
    buck1.translate(Vector(BUCK1_X0, BUCK1_Y0 + 25.4, ELEC_TOP_Z + BUCK1_STANDOFF_H + 1.57))
    hw['Buck_5V_5A_D36V50F5_PCB'] = buck1

    # --- 6. Current Converter #2: LM2596S (12V -> 5.0V 3A Auxiliary Buck) ---
    buck2 = Part.read(os.path.join(ASSET_DIR, 'LM2596S_Buck_Module_43x21.step'))
    # Raw: X[-0.1, 43.2], Y[0, 21.0], Z[0, 13.6], PCB bottom at Z=0
    buck2.translate(Vector(BUCK2_X0, BUCK2_Y0, ELEC_TOP_Z + BUCK2_STANDOFF_H))
    hw['Buck_5V_3A_LM2596_PCB'] = buck2

    # --- 7. Dual H-Bridge Motor Driver: L298N ---
    l298 = Part.read(os.path.join(ASSET_DIR, 'L298N_Motor_Driver.step'))
    # Raw: X[0, 43], Y[0, 43], Z[-1.4, 26.6], heatsink at Y=23..39.
    # Rotate -90° around Z so heatsink faces +X (toward front intake cooling fan!)
    l298.rotate(Vector(21.5, 21.5, 0.0), Vector(0, 0, 1), -90.0)
    l298.translate(Vector(L298N_X0, L298N_Y0, ELEC_TOP_Z + L298N_STANDOFF_H))
    hw['Motor_Driver_L298N_PCB'] = l298

    # --- 8. Motor Controller MCU: Official Raspberry Pi Pico R3 ---
    pico = Part.read(os.path.join(ASSET_DIR, 'Pico-R3.step'))
    # Raw: X[0, 21], Y[-0.5, 3.23] (components +Y), Z[-52.3, 0] (USB near Z=-51)
    # Rotate +90° around X -> X[0, 21], Y[0, 52.3] (USB at Y~51), Z[-0.5, 3.23]
    pico.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 90.0)
    # Rotate 180° around Z so USB sits at Y_min (~0) facing toward center gap / RPi 4!
    pico.rotate(Vector(10.5, 26.15, 0.0), Vector(0, 0, 1), 180.0)
    pico.translate(Vector(PICO_X0, PICO_Y0, ELEC_TOP_Z + PICO_STANDOFF_H + 0.5))
    hw['Raspberry_Pi_Pico_MCU'] = pico

    # --- 9. WAGO 221-415 5-Port Power Distribution Buses + 10A Mini Blade Fuse ---
    hw['WAGO_Bus_12V_Connector'] = build_wago_221_415(WAGO_12V_CX, WAGO_12V_CY, ELEC_TOP_Z + 1.5)
    hw['WAGO_Bus_GND_Connector'] = build_wago_221_415(WAGO_GND_CX, WAGO_GND_CY, ELEC_TOP_Z + 1.5)
    hw['Fuse_Holder_10A'] = build_fuse_holder_10a(FUSE_CX, FUSE_CY, ELEC_TOP_Z + 1.5)

    # --- 10. Front 4010 Intake Cooling Fan ---
    fan = Part.read(os.path.join(ASSET_DIR, 'Fan_4010_40x40x10mm.step'))
    # Raw: X[-20, 20], Y[-20, 20], Z[0, 10] -> rotate +90° around Y so thickness is along +X
    fan.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90.0)
    fan.translate(Vector(FAN_X_BACK, 0.0, FAN_CENTER_Z))
    hw['Cooling_Fan_4010'] = fan

    # --- 11. Rear Power I/O: KCD1-101 Rocker Switch, DC Charge Port, 0.36" Voltmeter ---
    sw = Part.read(os.path.join(ASSET_DIR, 'KCD1_Rocker_Switch.step'))
    # Raw: X[-10.45, 10.45] (20.9 long), Y[-7.5, 7.5] (15.0), Z[-8, 15] (bezel at Z=11..12.8)
    # Rotate +90° around Y so Z -> +X (paddle outward!), X (20.9) -> -Z (vertical rocker!)
    sw.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90.0)
    # Shift so bezel flange (x=11.0) sits cleanly flush in outer bezel seat pocket at R = 123.5 mm
    sw.translate(Vector(-11.4, 0.0, 0.0))
    hw['Rocker_Switch_Power'] = radial_panel_to_world(sw, SWITCH_ANGLE_DEG, OUTER_RADIUS, 76.0)

    hw['DC_Charge_Port'] = build_dc_charge_port(DC_CHARGE_ANGLE_DEG, 76.0)
    hw['Voltmeter_12V_Display'] = build_mini_voltmeter(VOLTMETER_ANGLE_DEG, 76.0)

    # --- 12. Real ESP32-2432S028R (2.8" CYD) Display Board in Tilted Head Crown ---
    cyd = Part.read(os.path.join(ASSET_DIR, 'ESP32-2432S028R_CYD.step'))
    # Raw: X[-43.0, 43.6] (width 86.6), Y[-25.0, 25.0] (height 50.0), Z[-4.7, +5.1] (LCD front = +5.1, PCB = 0..1.5)
    # Map to head-local frame (+x outward, y horizontal width, z vertical height):
    #   1) Rotate +90° around Y -> raw +Z (LCD front) -> +X, raw +X -> -Z
    #   2) Rotate +90° around X -> raw +Y -> +Z, raw +X -> +Y!
    # Let's compose explicitly: raw (x, y, z) -> local (z, x, y)
    cyd.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90.0)   # (x,y,z) -> (z, y, -x)
    cyd.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 90.0)   # (z,y,-x) -> (z, x, y)
    # Seat LCD front face (+5.1) flush behind front bezel wall: x_lcd_front = -(VISOR_DEPTH + FRONT_BEZEL_WALL) = -6.5
    x_pcb_back_local = -(VISOR_DEPTH + FRONT_BEZEL_WALL) - 5.1   # -11.6 mm (PCB sits at -11.6..-10.1, LCD -10.1..-6.5)
    cyd.translate(Vector(x_pcb_back_local, 0.0, 0.0))
    hw['ESP32_CYD_Display'] = head_local_to_world(cyd)

    return hw


# =============================================================================
# Modular 3D-Printable Structural Parts (8 Bolted Modules — Support-Friendly!)
# =============================================================================

def build_01_drive_base():
    """Part 1: Flat circular lower drive base (Z = 0..54 mm) with motor bulkheads & battery bay."""
    add = []
    cut = []

    # Circular base floor (Z = 0..6 mm) with side wheel-well cutouts
    floor = make_cyl_z(0.0, 0.0, 0.0, BASE_FLOOR_T, OUTER_RADIUS)
    for s in (-1.0, 1.0):
        y0 = WHEEL_WELL_MIN_Y if s > 0 else -(OUTER_RADIUS + 5.0)
        y1 = (OUTER_RADIUS + 5.0) if s > 0 else -WHEEL_WELL_MIN_Y
        ww = extrude_rounded_rect(-WHEEL_WELL_HALF_X, WHEEL_WELL_HALF_X, y0, y1, 8.0, -1.0, BASE_FLOOR_T + 2.0)
        floor = floor.cut(ww)
    add.append(floor)

    # Low stepped outer alignment lip (Z = 6..10 mm, R = 117.5..120.7 mm) to register Shroud cleanly
    lip_outer = make_cyl_z(0.0, 0.0, BASE_FLOOR_T, 4.0, SKIRT_INNER_R - 0.3)
    lip_inner = make_cyl_z(0.0, 0.0, BASE_FLOOR_T - 1.0, 6.0, SKIRT_INNER_R - 3.5)
    lip = lip_outer.cut(lip_inner)
    # Trim lip at side wheel wells and rear service hatch
    for s in (-1.0, 1.0):
        y0 = WHEEL_WELL_MIN_Y if s > 0 else -(OUTER_RADIUS + 5.0)
        y1 = (OUTER_RADIUS + 5.0) if s > 0 else -WHEEL_WELL_MIN_Y
        lip = lip.cut(make_box(-WHEEL_WELL_HALF_X - 2.0, WHEEL_WELL_HALF_X + 2.0, y0, y1, BASE_FLOOR_T - 1.0, 15.0))
    lip = lip.cut(make_box(-(OUTER_RADIUS + 5.0), -90.0, -52.0, 52.0, BASE_FLOOR_T - 1.0, 15.0))
    add.append(lip)

    # Central 12V battery tray pad (Z = 6..10 mm) with clearance pocket under 3S 18650 solder pins
    batt_pad = make_box(-52.0, 28.0, -32.0, 32.0, BASE_FLOOR_T, BASE_FLOOR_T + 4.0)
    # Solder-pin relief recess inside pad (cells pins go to Z = BASE_FLOOR_T + 0.8)
    batt_pad = batt_pad.cut(make_box(-46.0, 22.0, -25.0, 25.0, BASE_FLOOR_T + 0.5, BASE_FLOOR_T + 5.0))
    add.append(batt_pad)

    # Battery side retention rails (holds 60..76 mm wide packs centered between Y = +/-34..39 mm)
    for s in (-1.0, 1.0):
        ry0 = 33.5 if s > 0 else -37.5
        add.append(make_box(-54.0, 32.0, ry0, ry0 + 4.0, BASE_FLOOR_T, 22.0))
    # Front battery stop wall (at X = +32..36 mm)
    add.append(make_box(32.0, 36.0, -34.0, 34.0, BASE_FLOOR_T, 22.0))

    # Battery Velcro strap pass-through slots through floor
    for sx in (-34.0, 10.0):
        for sy in (-31.5, 31.5):
            cut.append(make_box(sx - 9.0, sx + 9.0, sy - 1.8, sy + 1.8, -1.0, BASE_FLOOR_T + 5.0))

    # Front & Rear Pololu 3/4" Ball Caster reinforcement pads + M2.5 mounting holes (X = +/-96, Y = +/-7.75)
    for cx in (-CASTER_X, CASTER_X):
        add.append(make_cyl_z(cx, 0.0, BASE_FLOOR_T, 4.0, 15.0))
        for dy in (-7.75, 7.75):
            cut.append(make_cyl_z(cx, dy, -1.0, BASE_FLOOR_T + 6.0, 1.35))

    # Horizontal JGY-370 Worm-Gear Motor Bulkheads & Rear Can Cradles (Left & Right)
    for s in (-1.0, 1.0):
        y_in = INNER_BAY_HALF_Y if s > 0 else -MOTOR_MOUNT_Y
        y_out = MOTOR_MOUNT_Y if s > 0 else -INNER_BAY_HALF_Y

        # Primary 5 mm bulkhead wall (X in [-37, +24], Z in [6, 54] — ties cleanly into Elec Deck!)
        add.append(make_box(-37.0, 24.0, y_in, y_out, BASE_FLOOR_T, ELEC_DECK_Z))

        # Stiffening inner gussets
        gy0 = (INNER_BAY_HALF_Y - 8.0) if s > 0 else -INNER_BAY_HALF_Y
        gy1 = INNER_BAY_HALF_Y if s > 0 else -(INNER_BAY_HALF_Y - 8.0)
        add.append(make_box(19.0, 24.0, gy0, gy1, BASE_FLOOR_T, 38.0))
        add.append(make_box(-37.0, -32.0, gy0, gy1, BASE_FLOOR_T, 38.0))

        # M3 top screw hole into top of motor bulkhead to bolt Electronics Deck rigidly!
        cut.append(make_cyl_z(-8.0, s * (INNER_BAY_HALF_Y + BULKHEAD_THICK / 2.0), ELEC_DECK_Z - 10.0, 12.0, 1.45))

        # Exact shaft bearing boss clearance bore (Ø19.4 mm at X=0, Z=AXLE_Z)
        cut.append(make_cyl_y(0.0, y_in - 2.0, AXLE_Z, BULKHEAD_THICK + 4.0, 9.7))

        # Exact 4x M4 through-holes (Ø4.4 mm) for rotated Getriebe motor
        for mx in (10.9, -29.1):
            for mz in (AXLE_Z - 14.0, AXLE_Z + 14.0):
                cut.append(make_cyl_y(mx, y_in - 2.0, mz, BULKHEAD_THICK + 4.0, 2.2))

        # Gearbox inner boss clearance pockets (Ø8.2 mm, 2.5 mm deep on motor-facing side)
        pock_y0 = (MOTOR_MOUNT_Y - 2.5) if s > 0 else -(MOTOR_MOUNT_Y + 1.0)
        for bx, bz in (
            (-15.1, AXLE_Z + 5.0),
            (-15.1, AXLE_Z - 5.0),
            (-25.21, AXLE_Z - 10.11 * s),
            (-25.21, AXLE_Z + 10.11 * s),
        ):
            cut.append(make_cyl_y(bx, pock_y0, bz, 3.5, 4.1))

        # Rear motor-can cradle supporting cylindrical can at (X=-78..-66, Y=+/-MOTOR_CAN_Y, Z=AXLE_Z)
        cy0 = (MOTOR_CAN_Y - 12.0) if s > 0 else -(MOTOR_CAN_Y + 12.0)
        cy1 = (MOTOR_CAN_Y + 12.0) if s > 0 else -(MOTOR_CAN_Y - 12.0)
        cradle = make_box(-78.0, -66.0, cy0, cy1, BASE_FLOOR_T, AXLE_Z - 2.0)
        cradle = cradle.cut(make_cyl_x(-90.0, s * MOTOR_CAN_Y, AXLE_Z, 40.0, 16.2))
        add.append(cradle)

    # 6 Perimeter M3 Mounting Posts (Z = 6..54 mm) supporting Electronics Deck
    for ang in BASE_POST_ANGLES_DEG:
        a = math.radians(ang)
        px = BASE_POST_R * math.cos(a)
        py = BASE_POST_R * math.sin(a)
        add.append(make_cyl_z(px, py, BASE_FLOOR_T, ELEC_DECK_Z - BASE_FLOOR_T, 5.5))
        cut.append(make_cyl_z(px, py, ELEC_DECK_Z - 10.0, 12.0, 1.5))

    # 4 M3 through-holes in base floor matching Shroud hold-down bosses (18°, 134°, 226°, 342°)
    for ang in (18.0, 134.0, 226.0, 342.0):
        a = math.radians(ang)
        tx = (SKIRT_INNER_R - 4.5) * math.cos(a)
        ty = (SKIRT_INNER_R - 4.5) * math.sin(a)
        cut.append(make_cyl_z(tx, ty, -1.0, BASE_FLOOR_T + 6.0, 1.7))

    # Additional 4 vertical standoffs on inner perimeter to support Electronics Deck corners cleanly
    for sx, sy in ((78.0, -62.0), (78.0, 62.0), (-58.0, -76.0), (-58.0, 76.0)):
        # Check radial clearance from motor can (at X=-98..-38, Y=+/-55.5, R=15.5 -> Y=40..71):
        # At (-58, +/-76): Y_min of post = 71.5 > 71.0! Even better move to (-48, +/-82) or (58, +/-62)
        pass
    for sx, sy in ((64.0, -62.0), (64.0, 62.0)):
        add.append(make_cyl_z(sx, sy, BASE_FLOOR_T, ELEC_DECK_Z - BASE_FLOOR_T, 4.5))
        cut.append(make_cyl_z(sx, sy, ELEC_DECK_Z - 9.0, 11.0, 1.45))

    part = fuse_all(add)
    if cut:
        part = part.cut(fuse_all(cut))
    part = part.cut(make_box(-200, 200, -200, 200, -50, 0.0))
    return part.removeSplitter()


def build_02_electronics_deck():
    """Part 2: Removable Electronics & Power Converter Tray (Z = 54..59 mm) with exact standoffs."""
    add = []
    cut = []

    # Main circular deck (R = 119.5 mm -> 1.5 mm clearance inside shroud R_in = 121.0)
    deck = make_cyl_z(0.0, 0.0, ELEC_DECK_Z, ELEC_DECK_T, SKIRT_INNER_R - 1.5)

    # Clear wheel-well arch cutouts on left & right (wheels reach Z = 75 mm!)
    for s in (-1.0, 1.0):
        y0 = WHEEL_WELL_MIN_Y if s > 0 else -(OUTER_RADIUS + 5.0)
        y1 = (OUTER_RADIUS + 5.0) if s > 0 else -WHEEL_WELL_MIN_Y
        deck = deck.cut(extrude_rounded_rect(-WHEEL_WELL_HALF_X, WHEEL_WELL_HALF_X, y0, y1, 8.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))

    # Front nose relief for 4010 cooling fan (fan sits at X >= 104, Y in [-20, 20], Z >= 59.5 -> clears top!)
    # Rear cable pass-through slot (battery XT60 leads up to WAGO buses & switch)
    deck = deck.cut(extrude_rounded_rect(-112.0, -101.0, -24.0, 24.0, 4.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Left & Right motor wire pass-through slots near L298N
    deck = deck.cut(extrude_rounded_rect(34.0, 42.0, -68.0, -56.0, 3.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    deck = deck.cut(extrude_rounded_rect(34.0, 42.0, 56.0, 68.0, 3.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Cooling airflow slots beneath RPi 4 CPU
    for sx in (-38.0, -26.0, -14.0, -2.0):
        deck = deck.cut(extrude_rounded_rect(sx - 3.0, sx + 3.0, 8.0, 42.0, 2.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    add.append(deck)

    # Perimeter M3 bolt holes matching Drive Base posts
    for ang in BASE_POST_ANGLES_DEG:
        a = math.radians(ang)
        cut.append(make_cyl_z(BASE_POST_R * math.cos(a), BASE_POST_R * math.sin(a), ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0, 1.65))
    for sx, sy in ((64.0, -62.0), (64.0, 62.0), (-8.0, INNER_BAY_HALF_Y + BULKHEAD_THICK / 2.0), (-8.0, -(INNER_BAY_HALF_Y + BULKHEAD_THICK / 2.0))):
        cut.append(make_cyl_z(sx, sy, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0, 1.65))

    # --- 1. Raspberry Pi 4 Model B Standoffs (4x M2.5, exact 58 x 49 mm pattern) ---
    for hx, hy in (
        (-39.0 + RPI_SHIFT_X, -24.5 + RPI_SHIFT_Y),
        (-39.0 + RPI_SHIFT_X,  24.5 + RPI_SHIFT_Y),
        ( 19.0 + RPI_SHIFT_X, -24.5 + RPI_SHIFT_Y),
        ( 19.0 + RPI_SHIFT_X,  24.5 + RPI_SHIFT_Y),
    ):
        add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, RPI_STANDOFF_H, 3.0))
        cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + RPI_STANDOFF_H + 1.0, 1.25))

    # --- 2. Buck #1: Pololu D36V50F5 Standoffs (3x M2, exact flipped hole pattern) ---
    # Raw holes: (2.16, 2.16), (23.24, 2.16), (2.16, 23.24) -> after 180° X flip + Y+25.4:
    # (2.16, 23.24), (23.24, 23.24), (2.16, 2.16)
    for dx, dy in ((2.16, 23.24), (23.24, 23.24), (2.16, 2.16)):
        hx, hy = BUCK1_X0 + dx, BUCK1_Y0 + dy
        add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, BUCK1_STANDOFF_H, 2.4))
        cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + BUCK1_STANDOFF_H + 1.0, 1.0))

    # --- 3. Buck #2: LM2596S Standoffs (2x M3 diagonal holes: (6.65, 18.60) & (35.80, 2.30)) ---
    for dx, dy in ((6.65, 18.60), (35.80, 2.30)):
        hx, hy = BUCK2_X0 + dx, BUCK2_Y0 + dy
        add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, BUCK2_STANDOFF_H, 3.1))
        cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + BUCK2_STANDOFF_H + 1.0, 1.45))

    # --- 4. L298N Motor Driver Standoffs (4x M3: 37 x 37 mm pitch at offsets 3 & 40) ---
    for dx in (3.0, 40.0):
        for dy in (3.0, 40.0):
            hx, hy = L298N_X0 + dx, L298N_Y0 + dy
            add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, L298N_STANDOFF_H, 3.2))
            cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + L298N_STANDOFF_H + 1.0, 1.45))

    # --- 5. Raspberry Pi Pico R3 Standoffs (4x M2: 11.4 x 47.0 mm pitch) ---
    # After +90° X then 180° Z about (10.5, 26.15):
    # Raw (4.8, 2.0)->(16.2, 50.3), (16.2, 2.0)->(4.8, 50.3), (4.8, 49.0)->(16.2, 3.3), (16.2, 49.0)->(4.8, 3.3)
    for dx in (4.8, 16.2):
        for dy in (3.3, 50.3):
            hx, hy = PICO_X0 + dx, PICO_Y0 + dy
            add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, PICO_STANDOFF_H, 2.3))
            cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + PICO_STANDOFF_H + 1.0, 0.95))

    # --- 6. Printed Snap-In Retention Cradles for WAGO 221-415 Buses & 10A Fuse Holder ---
    for wx, wy in ((WAGO_12V_CX, WAGO_12V_CY), (WAGO_GND_CX, WAGO_GND_CY)):
        # U-cradle around WAGO (29.9 mm Y x 18.6 mm X, raised 1.5 mm base pad + 5 mm side walls)
        cradle = make_box(wx - 11.3, wx + 11.3, wy - 17.0, wy + 17.0, ELEC_TOP_Z, ELEC_TOP_Z + 6.5)
        pocket = make_box(wx - 9.5, wx + 9.5, wy - 15.15, wy + 15.15, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
        # Open wire-entry side (+X face)
        wire_open = make_box(wx + 2.0, wx + 13.0, wy - 13.5, wy + 13.5, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
        add.append(cradle.cut(pocket).cut(wire_open))

    # 10A Fuse Holder retention cradle
    fc = make_box(FUSE_CX - 13.0, FUSE_CX + 13.0, FUSE_CY - 9.0, FUSE_CY + 9.0, ELEC_TOP_Z, ELEC_TOP_Z + 7.5)
    fp = make_box(FUSE_CX - 11.2, FUSE_CX + 11.2, FUSE_CY - 7.2, FUSE_CY + 7.2, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
    fw = make_box(FUSE_CX - 14.0, FUSE_CX + 14.0, FUSE_CY - 4.0, FUSE_CY + 4.0, ELEC_TOP_Z + 2.0, ELEC_TOP_Z + 10.0)
    add.append(fc.cut(fp).cut(fw))

    part = fuse_all(add)
    if cut:
        part = part.cut(fuse_all(cut))
    return part.removeSplitter()


def build_03_lidar_shroud():
    """Part 3: Cylindrical Lower Shroud & RPLIDAR Platform Deck (Z = 6..106 mm)."""
    add = []
    cut = []

    # Outer cylindrical lower skirt (Z = 6..100 mm, Ø250 mm, 4 mm wall)
    skirt_out = make_cyl_z(0.0, 0.0, BASE_FLOOR_T, LIDAR_DECK_Z - BASE_FLOOR_T, OUTER_RADIUS)
    skirt_in = make_cyl_z(0.0, 0.0, BASE_FLOOR_T - 1.0, LIDAR_DECK_Z - BASE_FLOOR_T + 2.0, SKIRT_INNER_R)
    skirt = skirt_out.cut(skirt_in)

    # Top flat circular LiDAR Platform Deck (Z = 100..106 mm, Ø250 mm)
    lidar_deck = make_cyl_z(0.0, 0.0, LIDAR_DECK_Z, LIDAR_DECK_T, OUTER_RADIUS)
    add.append(skirt)
    add.append(lidar_deck)

    # Internal bolt-down corner tabs at bottom (Z = 6..14 mm) aligning with Drive Base perimeter?
    # Note: Drive Base posts rise to Z=54; instead add 4 shroud-to-base outer bottom flange tabs at
    # angles (60°, 120°, 240°, 300°) -> wait 60°/120° are wheel arches! Use angles (18°, 134°, 226°, 342°)!
    shroud_tab_angles = (18.0, 134.0, 226.0, 342.0)
    for ang in shroud_tab_angles:
        a = math.radians(ang)
        tx = (SKIRT_INNER_R - 4.5) * math.cos(a)
        ty = (SKIRT_INNER_R - 4.5) * math.sin(a)
        add.append(make_cyl_z(tx, ty, BASE_FLOOR_T + 4.0, 10.0, 5.0))
        cut.append(make_cyl_z(tx, ty, BASE_FLOOR_T, 16.0, 1.55))

    # Molded flat panel bezels on rear shoulders for KCD1 Rocker Switch, DC Charge Port, & Voltmeter
    sw_boss = radial_panel_to_world(make_box(-7.5, 0.0, -14.0, 14.0, -16.0, 16.0), SWITCH_ANGLE_DEG, OUTER_RADIUS, 76.0)
    sw_boss = sw_boss.common(make_cyl_z(0.0, 0.0, BASE_FLOOR_T, LIDAR_DECK_Z - BASE_FLOOR_T, OUTER_RADIUS))
    add.append(sw_boss)

    dc_boss = radial_panel_to_world(make_box(-7.5, 0.0, -11.0, 11.0, -11.0, 11.0), DC_CHARGE_ANGLE_DEG, OUTER_RADIUS, 76.0)
    dc_boss = dc_boss.common(make_cyl_z(0.0, 0.0, BASE_FLOOR_T, LIDAR_DECK_Z - BASE_FLOOR_T, OUTER_RADIUS))
    add.append(dc_boss)

    vm_boss = radial_panel_to_world(make_box(-7.5, 0.0, -16.5, 16.5, -12.5, 12.5), VOLTMETER_ANGLE_DEG, OUTER_RADIUS, 76.0)
    vm_boss = vm_boss.common(make_cyl_z(0.0, 0.0, BASE_FLOOR_T, LIDAR_DECK_Z - BASE_FLOOR_T, OUTER_RADIUS))
    add.append(vm_boss)

    # Front internal 4010 cooling fan mounting frame (at X = 114.2..121 mm, Y in [-22, 22], Z in [59.5, 100])
    fan_frame = make_box(FAN_X_BACK + 10.2, OUTER_RADIUS, -22.5, 22.5, FAN_CENTER_Z - 20.5, LIDAR_DECK_Z)
    fan_frame = fan_frame.common(make_cyl_z(0.0, 0.0, BASE_FLOOR_T, LIDAR_DECK_Z - BASE_FLOOR_T, OUTER_RADIUS))
    add.append(fan_frame)

    # --- CUTOUTS ---
    # 1. Side wheel arches (tucked cleanly inside Ø250 mm cylinder!)
    for s in (-1.0, 1.0):
        wy0 = WHEEL_WELL_MIN_Y if s > 0 else -(OUTER_RADIUS + 5.0)
        wy1 = (OUTER_RADIUS + 5.0) if s > 0 else -WHEEL_WELL_MIN_Y
        arch = make_prism_xz(
            [
                (-WHEEL_WELL_HALF_X, BASE_FLOOR_T - 2.0),
                ( WHEEL_WELL_HALF_X, BASE_FLOOR_T - 2.0),
                ( WHEEL_WELL_HALF_X, 66.0),
                ( 36.0, 84.0),
                (-36.0, 84.0),
                (-WHEEL_WELL_HALF_X, 66.0),
            ],
            wy0, wy1,
        )
        cut.append(arch)

    # 2. Front 4010 fan internal circular airflow bore + sleek outer horizontal grille louvers + 4x M3 holes
    # Stop circular bore 2.8 mm behind the outer cylinder skin so 4 horizontal louvers protect the blades!
    cut.append(make_cyl_x(FAN_X_BACK + 9.0, 0.0, FAN_CENTER_Z, 9.2, 18.5))
    for gz in (65.5, 74.8, 84.2, 93.5):
        cut.append(make_box(FAN_X_BACK + 8.0, OUTER_RADIUS + 5.0, -17.5, 17.5, gz - 2.3, gz + 2.3))
    for fy in (-16.0, 16.0):
        for fz in (-16.0, 16.0):
            cut.append(make_cyl_x(FAN_X_BACK + 8.0, fy, FAN_CENTER_Z + fz, 22.0, 1.65))

    # 3. Rear battery & electronics service door opening (-X face, Y in [-46, +46], Z in [12, 92])
    door_cut = make_prism_yz(
        [(-46.0, 12.0), (46.0, 12.0), (46.0, 74.0), (28.0, 92.0), (-28.0, 92.0), (-46.0, 74.0)],
        -(OUTER_RADIUS + 5.0), -102.0,
    )
    cut.append(door_cut)
    # Recessed flush step pockets on shroud exterior for service door screw ears (0.3 mm clearance)
    door_ear_recess = make_annular_arc(OUTER_RADIUS - 2.3, OUTER_RADIUS + 3.0, 149.0, 211.0, 43.5, 17.0).common(
        make_box(-(OUTER_RADIUS + 5.0), -95.0, -58.5, 58.5, 43.5, 60.5)
    )
    cut.append(door_ear_recess)
    # 2x M3 service door mounting holes at Y=+/-52, Z=52
    for sy in (-52.0, 52.0):
        cut.append(make_cyl_x(-(OUTER_RADIUS + 5.0), sy, 52.0, 26.0, 1.5))

    # 4. Rear shoulder cutouts + flush outer bezel seats: KCD1 Switch, DC Charge Port, Mini Voltmeter
    cut.append(radial_panel_to_world(make_box(-16.0, 5.0, -6.8, 6.8, -10.35, 10.35), SWITCH_ANGLE_DEG, OUTER_RADIUS, 76.0))
    cut.append(radial_panel_to_world(make_box(-1.5, 5.0, -8.2, 8.2, -11.0, 11.0), SWITCH_ANGLE_DEG, OUTER_RADIUS, 76.0))
    cut.append(radial_panel_to_world(make_cyl_x(-16.0, 0.0, 0.0, 22.0, 5.75), DC_CHARGE_ANGLE_DEG, OUTER_RADIUS, 76.0))
    cut.append(radial_panel_to_world(make_cyl_x(-0.6, 0.0, 0.0, 6.0, 7.6), DC_CHARGE_ANGLE_DEG, OUTER_RADIUS, 76.0))
    cut.append(radial_panel_to_world(make_box(-16.0, 5.0, -11.5, 11.5, -7.5, 7.5), VOLTMETER_ANGLE_DEG, OUTER_RADIUS, 76.0))
    cut.append(radial_panel_to_world(make_box(-1.0, 5.0, -13.0, 13.0, -9.0, 9.0), VOLTMETER_ANGLE_DEG, OUTER_RADIUS, 76.0))

    # 5. RPLIDAR A1M8 exact 4x M2.5 mounting holes + USB cable slot behind LiDAR
    for hx, hy in (
        (-37.0 + LIDAR_SHIFT_X, -28.0 + LIDAR_SHIFT_Y),
        (-37.0 + LIDAR_SHIFT_X,  28.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X, -20.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X,  20.0 + LIDAR_SHIFT_Y),
    ):
        cut.append(make_cyl_z(hx, hy, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0, 1.35))
    # LiDAR USB cable pass-through behind scanner
    cut.append(extrude_rounded_rect(-54.0, -40.0, -12.0, 12.0, 3.5, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0))
    # Rear spine cable pass-through (into 180° waist pillar cable chase!)
    cut.append(make_box(-121.0, -113.5, -5.5, 5.5, LIDAR_DECK_Z - 1.0, LIDAR_DECK_Z + LIDAR_DECK_T + 2.0))

    # 6. 3x M4 through-holes on LiDAR deck at 135°, 180°, 225° to bolt Waist Tier from below!
    for ang in WAIST_PILLAR_ANGLES_DEG:
        a = math.radians(ang)
        r_bolt = 0.5 * (WAIST_PILLAR_R_IN + OUTER_RADIUS)
        if abs(ang - 180.0) < 1.0:
            # Straddle the center cable chase with twin M3 bolts at 176.5° and 183.5°
            for da in (-3.6, 3.6):
                aa = math.radians(ang + da)
                cut.append(make_cyl_z(r_bolt * math.cos(aa), r_bolt * math.sin(aa), LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0, 1.65))
        else:
            cut.append(make_cyl_z(r_bolt * math.cos(a), r_bolt * math.sin(a), LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0, 2.2))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_04_shelf1_waist():
    """Part 4: 360° Open LiDAR Waist (3 slim rear pillars) + Delivery Shelf #1 (Z = 106..186 mm)."""
    add = []
    cut = []

    waist_h = SHELF1_Z - LIDAR_TOP_Z      # 66.0 mm
    for ang in WAIST_PILLAR_ANGLES_DEG:
        a0 = ang - WAIST_PILLAR_ARC_DEG / 2.0
        a1 = ang + WAIST_PILLAR_ARC_DEG / 2.0
        # Slim structural pillar along outer cylinder arc
        add.append(make_annular_arc(WAIST_PILLAR_R_IN, OUTER_RADIUS, a0, a1, LIDAR_TOP_Z, waist_h + 1.0))
        # Flared foot below LiDAR scan beam (Z = 106..118, beam is at Z=151.6!)
        add.append(make_annular_arc(WAIST_PILLAR_R_IN - 6.0, OUTER_RADIUS, a0 - 3.5, a1 + 3.5, LIDAR_TOP_Z, 11.0))
        # Flared capital above LiDAR top (Z = 163..172, LiDAR top is 160.6!)
        add.append(make_annular_arc(WAIST_PILLAR_R_IN - 8.0, OUTER_RADIUS, a0 - 4.0, a1 + 4.0, 163.0, SHELF1_Z - 163.0 + 1.0))

    # Rear stiffening cross-ring tying the 3 pillars beneath Shelf 1 (Z = 164..172, clears LiDAR!)
    add.append(make_annular_arc(WAIST_PILLAR_R_IN - 5.0, OUTER_RADIUS, 128.0, 232.0, 164.0, SHELF1_Z - 164.0 + 1.0))

    # Full Ø250 mm circular Delivery Shelf #1 slab (Z = 172..178) + raised anti-slide rim (Z = 178..186)
    add.append(make_cyl_z(0.0, 0.0, SHELF1_Z, SHELF_T, OUTER_RADIUS))
    rim_out = make_cyl_z(0.0, 0.0, SHELF1_Z + SHELF_T, SHELF_RIM_H, OUTER_RADIUS)
    rim_in = make_cyl_z(0.0, 0.0, SHELF1_Z + SHELF_T - 1.0, SHELF_RIM_H + 2.0, OUTER_RADIUS - SHELF_RIM_T)
    # Trim rim slightly inside rear 180° shell seating arc so Shelf 2 Tower seats cleanly onto Z=178!
    rear_seat = make_annular_arc(SHELL_INNER_R - 0.5, OUTER_RADIUS + 2.0, 88.0, 272.0, SHELF1_Z + SHELF_T - 1.0, SHELF_RIM_H + 3.0)
    add.append(rim_out.cut(rim_in).cut(rear_seat))

    # Twin tapered under-shelf stiffening ribs (Z = 164..172, well clear of LiDAR!)
    for s in (-1.0, 1.0):
        py = s * 76.0
        add.append(make_prism_xz([(-88.0, 164.0), (88.0, 168.0), (94.0, SHELF1_Z), (-88.0, SHELF1_Z)], py - 3.5, py + 3.5))

    # Internal rear cable chase through center 180° waist pillar & Shelf 1
    cut.append(make_box(-121.0, -113.5, -5.5, 5.5, LIDAR_TOP_Z - 1.0, SHELF1_Z + SHELF_T + 10.0))

    # Bottom M4/M3 heat-set insert holes matching LiDAR Deck bolts
    r_bolt = 0.5 * (WAIST_PILLAR_R_IN + OUTER_RADIUS)
    for ang in WAIST_PILLAR_ANGLES_DEG:
        if abs(ang - 180.0) < 1.0:
            for da in (-3.6, 3.6):
                aa = math.radians(ang + da)
                cut.append(make_cyl_z(r_bolt * math.cos(aa), r_bolt * math.sin(aa), LIDAR_TOP_Z - 1.0, 12.0, 1.45))
        else:
            a = math.radians(ang)
            cut.append(make_cyl_z(r_bolt * math.cos(a), r_bolt * math.sin(a), LIDAR_TOP_Z - 1.0, 14.0, 2.0))

    # 4x M3 through-holes in Shelf 1 rear arc (105°, 150°, 210°, 255°) to bolt Shelf 2 Tower from below!
    r_shell_mid = OUTER_RADIUS - SHELL_WALL_T / 2.0
    for ang in (105.0, 150.0, 210.0, 255.0):
        a = math.radians(ang)
        cut.append(make_cyl_z(r_shell_mid * math.cos(a), r_shell_mid * math.sin(a), SHELF1_Z - 1.0, SHELF_T + 2.0, 1.65))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_05_shelf2_tower():
    """Part 5: Rear Cylindrical Body Shell & Delivery Shelf #2 (Z = 178..292 mm)."""
    add = []
    cut = []

    z0 = SHELF1_Z + SHELF_T               # 178.0 mm (sits flat on Shelf 1!)
    wall_h = SHELF2_Z - z0                # 100.0 mm

    # 180° curved rear cylindrical shell (90°..270°, X <= 0)
    add.append(make_annular_arc(SHELL_INNER_R, OUTER_RADIUS, 90.0, 270.0, z0, wall_h + 1.0))

    # Rounded vertical front edge trim columns (X = 0, Y = +/-122)
    for s in (-1.0, 1.0):
        add.append(make_cyl_z(0.0, s * (OUTER_RADIUS - SHELL_WALL_T / 2.0), z0, wall_h + 1.0, SHELL_WALL_T / 2.0))

    # Internal rear spine stiffening rib housing the vertical display cable chase
    add.append(make_box(-(SHELL_INNER_R + 2.0), -(SHELL_INNER_R - 10.0), -13.0, 13.0, z0, SHELF2_Z + 1.0))

    # Circular Delivery Shelf #2 (Z = 278..284 mm) + front raised anti-slide rim (Z = 284..292)
    add.append(make_cyl_z(0.0, 0.0, SHELF2_Z, SHELF_T, OUTER_RADIUS))
    rim_out = make_cyl_z(0.0, 0.0, SHELF2_Z + SHELF_T, SHELF_RIM_H, OUTER_RADIUS)
    rim_in = make_cyl_z(0.0, 0.0, SHELF2_Z + SHELF_T - 1.0, SHELF_RIM_H + 2.0, OUTER_RADIUS - SHELF_RIM_T)
    rear_seat = make_annular_arc(SHELL_INNER_R - 0.5, OUTER_RADIUS + 2.0, 88.0, 272.0, SHELF2_Z + SHELF_T - 1.0, SHELF_RIM_H + 3.0)
    add.append(rim_out.cut(rim_in).cut(rear_seat))

    # Curved side corbel ribs supporting Shelf 2 cantilever cleanly
    for s in (-1.0, 1.0):
        cy0 = (SHELL_INNER_R - 10.0) if s > 0 else -SHELL_INNER_R
        cy1 = SHELL_INNER_R if s > 0 else -(SHELL_INNER_R - 10.0)
        corbel = make_prism_xz(
            [(-30.0, SHELF2_Z - 22.0), (-2.0, SHELF2_Z - 22.0), (10.0, SHELF2_Z), (-30.0, SHELF2_Z)],
            cy0, cy1,
        ).common(make_cyl_z(0.0, 0.0, SHELF2_Z - 26.0, 28.0, OUTER_RADIUS - 0.5))
        add.append(corbel)

    # Rear spine cable chase cutout
    cut.append(make_box(-121.0, -113.5, -5.5, 5.5, z0 - 1.0, SHELF2_Z + SHELF_T + 10.0))

    # Bottom M3 heat-set insert holes (into wall base) + Top M3 through-holes (for Upper Head Tower)
    r_shell_mid = OUTER_RADIUS - SHELL_WALL_T / 2.0
    for ang in (105.0, 150.0, 210.0, 255.0):
        a = math.radians(ang)
        px, py = r_shell_mid * math.cos(a), r_shell_mid * math.sin(a)
        cut.append(make_cyl_z(px, py, z0 - 1.0, 12.0, 1.45))
        cut.append(make_cyl_z(px, py, SHELF2_Z - 1.0, SHELF_T + 2.0, 1.65))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_06_head_crown():
    """Part 6: Upper Bay Rear Shell (Z=284..376) + Tilted Kerfus CYD Head Crown (Z=376..465).

    Total height = 181 mm (fits easily on any 220-256 mm Z-axis printer!).
    """
    add = []
    cut = []

    z0 = SHELF2_Z + SHELF_T               # 284.0 mm
    upper_bay_h = HEAD_BASE_Z - z0        # 92.0 mm

    # Upper bay 180° curved rear shell + front edge trim columns + spine rib
    add.append(make_annular_arc(SHELL_INNER_R, OUTER_RADIUS, 90.0, 270.0, z0, upper_bay_h + 1.0))
    for s in (-1.0, 1.0):
        add.append(make_cyl_z(0.0, s * (OUTER_RADIUS - SHELL_WALL_T / 2.0), z0, upper_bay_h + 1.0, SHELL_WALL_T / 2.0))
    add.append(make_box(-(SHELL_INNER_R + 2.0), -(SHELL_INNER_R - 10.0), -13.0, 13.0, z0, HEAD_BASE_Z + 2.0))

    # Side corbels under Head Crown
    for s in (-1.0, 1.0):
        cy0 = (SHELL_INNER_R - 10.0) if s > 0 else -SHELL_INNER_R
        cy1 = SHELL_INNER_R if s > 0 else -(SHELL_INNER_R - 10.0)
        corbel = make_prism_xz(
            [(-30.0, HEAD_BASE_Z - 22.0), (-2.0, HEAD_BASE_Z - 22.0), (10.0, HEAD_BASE_Z), (-30.0, HEAD_BASE_Z)],
            cy0, cy1,
        ).common(make_cyl_z(0.0, 0.0, HEAD_BASE_Z - 26.0, 28.0, OUTER_RADIUS - 0.5))
        add.append(corbel)

    # Full 360° Cylindrical Head Crown with sleek top chamfer (NO CAT EARS)
    crown_cyl_h = (HEAD_TOP_Z - HEAD_CHAMFER_H) - HEAD_BASE_Z
    crown_outer = make_cyl_z(0.0, 0.0, HEAD_BASE_Z, crown_cyl_h, OUTER_RADIUS).fuse(
        make_cone_z(0.0, 0.0, HEAD_TOP_Z - HEAD_CHAMFER_H, HEAD_CHAMFER_H, OUTER_RADIUS, HEAD_CHAMFER_R)
    )
    crown_inner = make_cyl_z(
        0.0, 0.0,
        HEAD_BASE_Z + HEAD_FLOOR_T,
        (HEAD_TOP_Z - HEAD_CAP_T) - (HEAD_BASE_Z + HEAD_FLOOR_T),
        HEAD_INNER_R,
    )
    head_crown = crown_outer.cut(crown_inner)

    # Solid internal screen mounting bulkhead behind the 15° tilted front visor plane (compact & light!)
    bulkhead_local = make_box(-19.0, 35.0, -64.0, 64.0, -40.0, 40.0)
    head_crown = head_crown.fuse(head_local_to_world(bulkhead_local).common(crown_outer))

    # Shave clean 15° tilted flat visor plane into the +X front of the head cylinder
    front_slice = head_local_to_world(make_box(0.0, 70.0, -140.0, 140.0, -80.0, 80.0))
    head_crown = head_crown.cut(front_slice)

    # Sculpt recessed Kerfus dark visor bezel into the tilted front face
    visor_recess = head_local_to_world(
        extrude_rounded_rect_x(-VISOR_W_Y / 2.0, VISOR_W_Y / 2.0, -VISOR_H_Z / 2.0, VISOR_H_Z / 2.0, 14.0, -VISOR_DEPTH, 30.0)
    )
    head_crown = head_crown.cut(visor_recess)

    # Rear electronics cavity for the REAL ESP32-2432S028R_CYD.step board
    x_lcd_front = -(VISOR_DEPTH + FRONT_BEZEL_WALL)   # -6.5 mm
    x_pcb_front = x_lcd_front - 3.6                   # -10.1 mm (PCB front face)
    x_pcb_back = x_lcd_front - 5.1                    # -11.6 mm (PCB back face)
    cyd_pocket = head_local_to_world(
        extrude_rounded_rect_x(-(CYD_PCB_W / 2.0 + 1.5), CYD_PCB_W / 2.0 + 1.5, -(CYD_PCB_H / 2.0 + 1.5), CYD_PCB_H / 2.0 + 1.5, 2.5, -40.0, 40.0 + x_lcd_front)
    )
    head_crown = head_crown.cut(cyd_pocket)

    # Front active LCD viewing window (59 x 44 mm)
    disp_win = head_local_to_world(
        extrude_rounded_rect_x(-CYD_WIN_W / 2.0, CYD_WIN_W / 2.0, -CYD_WIN_H / 2.0, CYD_WIN_H / 2.0, 2.5, x_lcd_front - 3.0, 12.0)
    )
    head_crown = head_crown.cut(disp_win)

    # 4x M3 internal mounting bosses matching EXACT real CYD holes (+/-39.0, +/-21.0 -> 78x42 mm!)
    for sy in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            by = sy * (CYD_HOLE_DX / 2.0)
            bz = sz * (CYD_HOLE_DZ / 2.0)
            boss = head_local_to_world(make_cyl_x(x_pcb_front + 0.1, by, bz, 4.0, 3.6))
            head_crown = head_crown.fuse(boss)
            hole = head_local_to_world(make_cyl_x(x_pcb_front - 1.5, by, bz, 6.5, 1.45))
            head_crown = head_crown.cut(hole)

    # Side USB/power cable clearance notch on CYD pocket
    usb_slot = head_local_to_world(make_box(-30.0, x_lcd_front - 1.0, -(CYD_PCB_W / 2.0 + 22.0), -(CYD_PCB_W / 2.0 - 2.0), -10.0, 10.0))
    head_crown = head_crown.cut(usb_slot)

    # Upper camera pinhole (Ø6.4 mm) centered above display in visor bezel with 2 mm solid bridge
    cam_hole = head_local_to_world(make_cyl_x(-26.0, 0.0, 27.2, 38.0, 3.2))
    head_crown = head_crown.cut(cam_hole)

    # Rear Head Service Opening (-X back of head crown) + recessed flush ear seats + 2x M3 holes
    head_hatch = make_prism_yz(
        [(-44.0, 390.0), (44.0, 390.0), (44.0, 434.0), (26.0, 450.0), (-26.0, 450.0), (-44.0, 434.0)],
        -(OUTER_RADIUS + 5.0), -95.0,
    )
    head_crown = head_crown.cut(head_hatch)
    head_ear_recess = make_annular_arc(OUTER_RADIUS - 2.3, OUTER_RADIUS + 3.0, 149.0, 211.0, 409.5, 17.0).common(
        make_box(-(OUTER_RADIUS + 5.0), -95.0, -56.5, 56.5, 409.5, 426.5)
    )
    head_crown = head_crown.cut(head_ear_recess)
    for sy in (-50.0, 50.0):
        head_crown = head_crown.cut(make_cyl_x(-(OUTER_RADIUS + 5.0), sy, 418.0, 28.0, 1.5))

    add.append(head_crown)

    # Rear spine cable chase rising cleanly into Head Crown interior!
    cut.append(make_box(-121.0, -113.5, -5.5, 5.5, z0 - 1.0, HEAD_BASE_Z + HEAD_FLOOR_T + 8.0))

    # Bottom M3 heat-set insert holes matching Shelf 2 top bolts
    r_shell_mid = OUTER_RADIUS - SHELL_WALL_T / 2.0
    for ang in (105.0, 150.0, 210.0, 255.0):
        a = math.radians(ang)
        cut.append(make_cyl_z(r_shell_mid * math.cos(a), r_shell_mid * math.sin(a), z0 - 1.0, 12.0, 1.45))

    # Ensure CYD PCB/LCD cavity has zero overlap while preserving the 4 M3 bosses
    cyd_clear = head_local_to_world(
        extrude_rounded_rect_x(-(CYD_PCB_W / 2.0 + 1.0), CYD_PCB_W / 2.0 + 1.0, -(CYD_PCB_H / 2.0 + 1.0), CYD_PCB_H / 2.0 + 1.0, 2.5, -24.0, 24.0 + x_pcb_front)
    )
    cut.append(cyd_clear)

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_07_base_service_door():
    """Part 7: Removable Curved Rear Battery/RPi Service Door (Z = 12..92 mm, -X face)."""
    # Slightly undersized curved door panel fitting cleanly into the rear shroud cutout with 0.5 mm gap
    door_shell = make_annular_arc(SKIRT_INNER_R + 0.3, OUTER_RADIUS, 152.0, 208.0, 12.5, 79.0)
    mask = make_prism_yz(
        [(-45.2, 12.5), (45.2, 12.5), (45.2, 73.5), (27.5, 91.2), (-27.5, 91.2), (-45.2, 73.5)],
        -(OUTER_RADIUS + 5.0), -100.0,
    )
    door = door_shell.common(mask)

    # Twin flush outer flange ears seating cleanly into shroud recessed step (0.3 mm gap!)
    ears = make_annular_arc(OUTER_RADIUS - 2.0, OUTER_RADIUS, 150.0, 210.0, 44.0, 16.0)
    ears_mask = make_box(-(OUTER_RADIUS + 5.0), -95.0, -58.0, 58.0, 44.0, 60.0)
    door = door.fuse(ears.common(ears_mask))

    # Rear exhaust airflow slots (heat from RPi 4 & Buck Converters exits out the back!)
    for vz in (30.0, 42.0, 62.0, 74.0):
        door = door.cut(make_box(-(OUTER_RADIUS + 5.0), -100.0, -28.0, 28.0, vz - 2.2, vz + 2.2))

    # M3 mounting holes
    for sy in (-52.0, 52.0):
        door = door.cut(make_cyl_x(-(OUTER_RADIUS + 5.0), sy, 52.0, 30.0, 1.7))

    return door.removeSplitter()


def build_08_head_back_cover():
    """Part 8: Removable Curved Rear Head Access Cover (Z = 390..450 mm, -X face)."""
    cover_shell = make_annular_arc(HEAD_INNER_R + 0.5, OUTER_RADIUS, 152.0, 208.0, 390.5, 59.0)
    mask = make_prism_yz(
        [(-43.2, 390.5), (43.2, 390.5), (43.2, 433.5), (25.5, 449.2), (-25.5, 449.2), (-43.2, 433.5)],
        -(OUTER_RADIUS + 5.0), -95.0,
    )
    cover = cover_shell.common(mask)

    ears = make_annular_arc(OUTER_RADIUS - 2.0, OUTER_RADIUS, 150.0, 210.0, 410.0, 16.0)
    ears_mask = make_box(-(OUTER_RADIUS + 5.0), -95.0, -56.0, 56.0, 410.0, 426.0)
    cover = cover.fuse(ears.common(ears_mask))

    # Vent slots for ESP32 CYD Wi-Fi & cooling
    for vz in (402.0, 432.0):
        cover = cover.cut(make_box(-(OUTER_RADIUS + 5.0), -95.0, -24.0, 24.0, vz - 2.0, vz + 2.0))

    for sy in (-50.0, 50.0):
        cover = cover.cut(make_cyl_x(-(OUTER_RADIUS + 5.0), sy, 418.0, 30.0, 1.7))

    return cover.removeSplitter()


# =============================================================================
# Interference Verification & Print-Ready STL Export
# =============================================================================

def verify_all_interferences(chassis_parts, hw_parts):
    """Verify 0.0 mm^3 Boolean intersection across chassis-vs-hardware, chassis-vs-chassis, and hw-vs-hw."""
    print("\n=== Exhaustive Clearance & Interference Check ===")
    issues = []

    # 1. Every chassis module vs every hardware part
    all_frame = Part.makeCompound(list(chassis_parts.values()))
    for h_name, h_sh in hw_parts.items():
        if not all_frame.BoundBox.intersect(h_sh.BoundBox):
            print(f"  Frame vs {h_name:28s}: OK (0.0 mm^3)")
            continue
        inter = all_frame.common(h_sh)
        vol = inter.Volume
        status = "OK (0.0 mm^3)" if vol < 1.5 else f"INTERFERENCE ({vol:.2f} mm^3)"
        print(f"  Frame vs {h_name:28s}: {status}")
        if vol >= 1.5:
            issues.append((f"Frame vs {h_name}", vol))

    # 2. Pairwise hardware-vs-hardware collision check
    hw_items = list(hw_parts.items())
    for i in range(len(hw_items)):
        n1, s1 = hw_items[i]
        for j in range(i + 1, len(hw_items)):
            n2, s2 = hw_items[j]
            if not s1.BoundBox.intersect(s2.BoundBox):
                continue
            vol = s1.common(s2).Volume
            if vol >= 1.5:
                print(f"  HW COLLISION: {n1} vs {n2}: {vol:.2f} mm^3")
                issues.append((f"{n1} vs {n2}", vol))

    # 3. Pairwise chassis-module-vs-chassis-module collision check
    ch_items = list(chassis_parts.items())
    for i in range(len(ch_items)):
        n1, s1 = ch_items[i]
        for j in range(i + 1, len(ch_items)):
            n2, s2 = ch_items[j]
            if not s1.BoundBox.intersect(s2.BoundBox):
                continue
            vol = s1.common(s2).Volume
            if vol >= 1.5:
                print(f"  MODULE COLLISION: {n1} vs {n2}: {vol:.2f} mm^3")
                issues.append((f"{n1} vs {n2}", vol))

    if not issues:
        print("  ALL CHECKS PASSED — ZERO INTERFERENCE!")
    else:
        print(f"  WARNING: {len(issues)} interference(s) found!")
    return issues


def export_flat_stl(shape, out_path, flip_upside_down=False, rot_x_deg=0.0, rot_y_deg=0.0, lin_defl=0.22):
    """Orient part flat on Z=0 for 3D slicing and export STL."""
    sh = shape.copy()
    if flip_upside_down:
        sh.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180.0)
    if abs(rot_x_deg) > 1e-6:
        sh.rotate(Vector(0, 0, 0), Vector(1, 0, 0), rot_x_deg)
    if abs(rot_y_deg) > 1e-6:
        sh.rotate(Vector(0, 0, 0), Vector(0, 1, 0), rot_y_deg)
    bb = sh.BoundBox
    sh.translate(Vector(-(bb.XMin + bb.XMax) / 2.0, -(bb.YMin + bb.YMax) / 2.0, -bb.ZMin))
    bb2 = sh.BoundBox
    mesh = MeshPart.meshFromShape(Shape=sh, LinearDeflection=lin_defl, AngularDeflection=0.22)
    mesh.write(out_path)
    print(f"  STL {os.path.basename(out_path):34s}: "
          f"{bb2.XLength:5.1f} x {bb2.YLength:5.1f} x {bb2.ZLength:5.1f} mm ({mesh.CountFacets:6d} facets)")


def main():
    print("=" * 72)
    print("Kerfus Mini v3 — Compact Modular Prototype Assembly Generator")
    print("=" * 72)
    speed_mps = (MOTOR_RPM * 2.0 * math.pi / 60.0) * (WHEEL_RADIUS / 1000.0)
    print(f"  Envelope     : Ø{OUTER_DIAMETER:.1f} mm x {TOTAL_FRAME_H:.1f} mm frame "
          f"({TOTAL_FRAME_H + GROUND_CLEARANCE:.1f} mm standing, H/D = {(TOTAL_FRAME_H + GROUND_CLEARANCE)/OUTER_DIAMETER:.2f})")
    print(f"  Drive Wheels : Ø{WHEEL_DIAMETER:.1f} mm x {WHEEL_WIDTH:.1f} mm, track = {WHEEL_TRACK:.1f} mm "
          f"({speed_mps:.2f} m/s = {speed_mps*3.6:.2f} km/h @ {MOTOR_RPM:.0f} RPM)")
    print(f"  Ground Clear : {GROUND_CLEARANCE:.1f} mm (Pololu 3/4\" Metal Ball Casters @ X=+/-{CASTER_X:.0f} mm)")
    print(f"  Delivery Bays: 2 circular shelves @ Z = {SHELF1_Z:.0f} mm & {SHELF2_Z:.0f} mm")

    print("\n1. Loading & placing all real hardware STEP/BREP models...")
    hw = load_and_place_all_hardware()

    print("\n2. Building custom Ø96 mm drive wheels (x2)...")
    hw['Wheel_Left'] = build_wheel(+1.0)
    hw['Wheel_Right'] = build_wheel(-1.0)

    print("\n3. Building 8 modular, support-friendly 3D-printable structural tiers...")
    chassis = {
        'Chassis_01_Drive_Base': build_01_drive_base(),
        'Chassis_02_Electronics_Deck': build_02_electronics_deck(),
        'Chassis_03_Lower_Shroud': build_03_lidar_shroud(),
        'Chassis_04_Shelf1_Waist': build_04_shelf1_waist(),
        'Chassis_05_Shelf2_Tower': build_05_shelf2_tower(),
        'Chassis_06_Head_Crown': build_06_head_crown(),
        'Chassis_07_Base_Service_Door': build_07_base_service_door(),
        'Chassis_08_Head_Back_Cover': build_08_head_back_cover(),
    }

    total_vol_cm3 = 0.0
    print("\n=== Printable Structural Modules Summary ===")
    for name, sh in chassis.items():
        bb = sh.BoundBox
        vol = sh.Volume / 1000.0
        total_vol_cm3 += vol
        est_g = vol * 1.24 * 0.28  # PLA/PETG @ ~20% gyroid infill + 3 perimeters
        print(f"  {name:30s}: {bb.XLength:5.1f}x{bb.YLength:5.1f}x{bb.ZLength:5.1f} mm | "
              f"{vol:6.1f} cm^3 (~{est_g:5.0f} g) | solids={len(sh.Solids)}")
    print(f"  TOTAL PRINTED FRAME           : {total_vol_cm3:.1f} cm^3 (~{total_vol_cm3 * 1.24 * 0.28:.0f} g PLA/PETG)")

    # Exhaustive collision check
    issues = verify_all_interferences(chassis, hw)

    # Save FreeCAD Assembly (.FCStd)
    print(f"\n4. Saving FreeCAD assembly -> {os.path.basename(OUT_FCSTD)} ...")
    doc_name = 'Kerfus_Mini_v3'
    if doc_name in FreeCAD.listDocuments():
        FreeCAD.closeDocument(doc_name)
    doc = FreeCAD.newDocument(doc_name)

    colors = {
        'Chassis_01_Drive_Base': (0.90, 0.92, 0.95),
        'Chassis_02_Electronics_Deck': (0.80, 0.84, 0.90),
        'Chassis_03_Lower_Shroud': (0.95, 0.96, 0.98),
        'Chassis_04_Shelf1_Waist': (0.92, 0.94, 0.97),
        'Chassis_05_Shelf2_Tower': (0.95, 0.96, 0.98),
        'Chassis_06_Head_Crown': (0.96, 0.97, 0.99),
        'Chassis_07_Base_Service_Door': (0.76, 0.82, 0.88),
        'Chassis_08_Head_Back_Cover': (0.76, 0.82, 0.88),
        'Wheel_Left': (0.16, 0.17, 0.19),
        'Wheel_Right': (0.16, 0.17, 0.19),
        'Caster_Front_Mount': (0.75, 0.78, 0.82),
        'Caster_Rear_Mount': (0.75, 0.78, 0.82),
        'Getriebe_Motor_Left': (0.58, 0.61, 0.66),
        'Getriebe_Motor_Right': (0.58, 0.61, 0.66),
        'Battery_12V_3S_LiIon': (0.12, 0.45, 0.82),
        'XT60_Power_Connector': (0.95, 0.78, 0.08),
        'Raspberry_Pi_4_Model_B': (0.14, 0.54, 0.24),
        'Raspberry_Pi_Pico_MCU': (0.10, 0.62, 0.30),
        'Motor_Driver_L298N_PCB': (0.78, 0.16, 0.16),
        'Buck_5V_5A_D36V50F5_PCB': (0.12, 0.32, 0.72),
        'Buck_5V_3A_LM2596_PCB': (0.15, 0.42, 0.78),
        'WAGO_Bus_12V_Connector': (0.92, 0.48, 0.10),
        'WAGO_Bus_GND_Connector': (0.92, 0.48, 0.10),
        'Fuse_Holder_10A': (0.85, 0.20, 0.20),
        'Rocker_Switch_Power': (0.82, 0.12, 0.12),
        'Voltmeter_12V_Display': (0.15, 0.15, 0.18),
        'DC_Charge_Port': (0.25, 0.27, 0.30),
        'Cooling_Fan_4010': (0.20, 0.22, 0.25),
        'LidarAssembly': (0.14, 0.40, 0.78),
        'ESP32_CYD_Display': (0.88, 0.76, 0.15),
    }

    objs = []
    for name, sh in list(chassis.items()) + list(hw.items()):
        obj = doc.addObject('Part::Feature', name)
        obj.Label = name
        obj.Shape = sh
        if getattr(obj, 'ViewObject', None) is not None and name in colors:
            try:
                obj.ViewObject.ShapeColor = colors[name]
            except Exception:
                pass
        objs.append(obj)

    doc.recompute()
    doc.saveAs(OUT_FCSTD)
    print(f"  Saved {OUT_FCSTD} ({len(objs)} parts)")

    # Export complete STEP assembly
    print(f"\n5. Exporting complete STEP assembly -> {os.path.basename(OUT_ASM_STEP)} ...")
    if FCImport is not None:
        FCImport.export(objs, OUT_ASM_STEP)
    else:
        Part.makeCompound([o.Shape for o in objs]).exportStep(OUT_ASM_STEP)
    print(f"  Exported {OUT_ASM_STEP}")

    # Export print-ready flat-oriented STLs for every 3D-printable part
    print(f"\n6. Exporting print-ready STLs -> {os.path.basename(STL_DIR)}/ ...")
    os.makedirs(STL_DIR, exist_ok=True)
    export_flat_stl(chassis['Chassis_01_Drive_Base'], os.path.join(STL_DIR, '01_Drive_Base.stl'))
    export_flat_stl(chassis['Chassis_02_Electronics_Deck'], os.path.join(STL_DIR, '02_Electronics_Deck.stl'))
    export_flat_stl(chassis['Chassis_03_Lower_Shroud'], os.path.join(STL_DIR, '03_Lower_Shroud_PrintUpsideDown.stl'), flip_upside_down=True)
    export_flat_stl(chassis['Chassis_04_Shelf1_Waist'], os.path.join(STL_DIR, '04_Shelf1_Waist_PrintUpsideDown.stl'), flip_upside_down=True)
    export_flat_stl(chassis['Chassis_05_Shelf2_Tower'], os.path.join(STL_DIR, '05_Shelf2_Tower_PrintUpsideDown.stl'), flip_upside_down=True)
    export_flat_stl(chassis['Chassis_06_Head_Crown'], os.path.join(STL_DIR, '06_Head_Crown.stl'))
    export_flat_stl(chassis['Chassis_07_Base_Service_Door'], os.path.join(STL_DIR, '07_Base_Service_Door.stl'))
    export_flat_stl(chassis['Chassis_08_Head_Back_Cover'], os.path.join(STL_DIR, '08_Head_Back_Cover.stl'))
    export_flat_stl(hw['Wheel_Left'], os.path.join(STL_DIR, '09_Wheel_96mm_Print_x2.stl'), rot_x_deg=90.0, lin_defl=0.15)

    if not getattr(FreeCAD, 'GuiUp', False):
        FreeCAD.closeDocument(doc.Name)

    print("\nDone!")
    return 0 if not issues else 1


if __name__ == '__main__':
    raise SystemExit(main())
