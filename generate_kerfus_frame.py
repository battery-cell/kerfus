#!/usr/bin/env python3
"""Parametric FreeCAD generator for the Kerfus v2 Cylindrical Full-Body Frame.

Design highlights:
  - Authentic tall cylindrical Kerfus (BellaBot-inspired) silhouette without cat
    ears: Ø400 mm outer diameter x 900 mm frame height (922 mm total height with
    22 mm ground clearance; H/D = 2.31).
  - Full cylindrical lower drive base with Ø132.63 mm 5.00 km/h drive wheels
    tucked cleanly inside the Ø400 mm circular envelope (350 mm wide track for
    high stability).
  - 360° open RPLIDAR scanner waist (3 slim rear arc pillars -> ~95% open FOV,
    100% unobstructed front 260°).
  - Tall open-front cylindrical body shell housing 3 spacious circular delivery
    shelves with 12 mm raised anti-slide perimeter lips (172 mm clear bay height
    per shelf).
  - Smooth cylindrical top screen crown (no ears) with a 15° backward-tilted
    front screen visor, integrated ESP32-2432S028R (2.8" CYD) display mount,
    camera pinhole, rear service hatch, and full-height internal cable chase.
  - Never overwrites Kerfus_corpus.FCStd; reads its hardware models read-only
    and writes Kerfus_Frame_v2.* outputs compatible with
    `ros2 run kerfus_nav import_cad`.

Usage:
  Run inside FreeCAD Python (or via FreeCAD MCP bridge).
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

# --- Overall Cylindrical Kerfus Envelope ---
OUTER_RADIUS = 200.0          # Ø400 mm full cylindrical body
OUTER_DIAMETER = 2.0 * OUTER_RADIUS
BASE_WALL_T = 8.0             # Cylindrical lower skirt wall thickness
BASE_INNER_R = OUTER_RADIUS - BASE_WALL_T                      # 192.0 mm
BODY_WALL_T = 10.0            # Upper cylindrical shell wall thickness
BODY_INNER_R = OUTER_RADIUS - BODY_WALL_T                      # 190.0 mm
TOTAL_HEIGHT = 900.0          # Z = 0..900 mm (+ 22 mm ground clearance = 922 mm)

# --- Ground Clearance & Axle Coordinate ---
# Z = 0.0 is the flat bottom face of the chassis.
GROUND_CLEARANCE = 22.0
AXLE_Z = WHEEL_RADIUS - GROUND_CLEARANCE                        # 44.315 mm

# --- Motor Mounting Geometry (Getriebe Motor v1 / v001) ---
# Original motor inner mounting boss face is at Y = +/-111.14 mm, shaft at (0, +/-144.64, 19.90)
MOTOR_ORIG_BOSS_Y = 111.14
MOTOR_ORIG_SHAFT_Y = 144.64
MOTOR_ORIG_SHAFT_Z = 19.90

# Wide internal bay (Y in [-122, +122]) tucks wheels completely inside Ø400 mm cylinder!
INNER_BAY_HALF_Y = 122.0
BULKHEAD_THICK = 6.0
MOTOR_MOUNT_Y = INNER_BAY_HALF_Y + BULKHEAD_THICK               # 128.0 mm
MOTOR_SHIFT_Y = MOTOR_MOUNT_Y - MOTOR_ORIG_BOSS_Y               # +16.86 mm
SHAFT_START_Y = MOTOR_ORIG_SHAFT_Y + MOTOR_SHIFT_Y              # 161.50 mm
WHEEL_INNER_Y = SHAFT_START_Y + 1.5                             # 163.0 mm
WHEEL_CENTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH / 2.0              # 175.0 mm
WHEEL_OUTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH                     # 187.0 mm (< 200 mm!)
WHEEL_TRACK = 2.0 * WHEEL_CENTER_Y                              # 350.0 mm
MOTOR_CAN_Y = MOTOR_MOUNT_Y + 11.5                              # 139.5 mm

# --- Base Plate & Wheel Wells ---
BASE_FLOOR_T = 8.0            # Z = 0..8 mm flat printable circular floor
WHEEL_WELL_HALF_X = 76.0      # >9.5 mm radial clearance around R=66.3 mm wheel
WHEEL_WELL_MIN_Y = 155.0      # 8 mm inboard clearance from wheel inner face (163 mm)

# --- Internal Electronics Deck ---
ELEC_DECK_Z = 64.0            # Z = 64..70 mm (generous 56 mm tall battery bay below)
ELEC_DECK_T = 6.0
RPI_STANDOFF_H = 6.0          # RPi PCB bottom at Z = 76.0 mm
RPI_SHIFT_X = -15.0
RPI_SHIFT_Y = 0.0
RPI_ORIG_PCB_Z = 24.0
RPI_SHIFT_Z = (ELEC_DECK_Z + ELEC_DECK_T + RPI_STANDOFF_H) - RPI_ORIG_PCB_Z  # +52.0 mm

# --- LiDAR Base Deck & 360° Open Scanner Waist ---
LIDAR_DECK_Z = 118.0          # Z = 118..124 mm (clears wheel top at 110.6 mm by 7.4 mm!)
LIDAR_DECK_T = 6.0
LIDAR_ORIG_BASE_Z = 85.0
LIDAR_SHIFT_X = 25.0          # Turret center near X = +16 mm
LIDAR_SHIFT_Y = 0.0
LIDAR_SHIFT_Z = (LIDAR_DECK_Z + LIDAR_DECK_T) - LIDAR_ORIG_BASE_Z  # +39.0 mm (top at Z=178.6)

# 3 slim curved rear pillars around the LiDAR waist (azimuths in degrees from +X)
# Gives ~95% unobstructed 360° FOV and 100% open front 260° while solidly supporting the tall tower.
WAIST_PILLAR_ANGLES_DEG = (135.0, 180.0, 225.0)
WAIST_PILLAR_R_IN = 176.0
WAIST_PILLAR_R_OUT = OUTER_RADIUS
WAIST_PILLAR_ARC_DEG = 8.0

# --- Cylindrical Multi-Shelf Body (3 Circular Delivery Shelves) ---
SHELF_Z_LEVELS = (196.0, 376.0, 556.0)  # 172 mm clear bay height on every level!
SHELF_T = 8.0                           # 8 mm sturdy shelf decks
SHELF_RIM_H = 12.0                      # 12 mm raised circular anti-slide perimeter lip
SHELF_RIM_T = 6.0                       # 6 mm rim wall thickness
BODY_SHELL_START_DEG = 90.0             # Rear half of cylinder (90° to 270°, i.e. X <= 0)
BODY_SHELL_END_DEG = 270.0

# --- Cylindrical Top Screen Crown (NO CAT EARS) ---
HEAD_BASE_Z = 736.0                     # 172 mm clear above Shelf 3 top (564 mm)
HEAD_TOP_Z = TOTAL_HEIGHT               # 900.0 mm (164 mm tall cylindrical crown)
HEAD_CHAMFER_H = 12.0                   # Top bevel height (Z = 888..900)
HEAD_CHAMFER_R = OUTER_RADIUS - 12.0    # Top bevel inner radius (188 mm)
HEAD_FLOOR_T = 8.0
HEAD_CAP_T = 8.0
HEAD_INNER_R = 186.0

# Tilted front screen visor sculpted cleanly into the +X face of the cylindrical crown
HEAD_TILT_DEG = -15.0                   # Tilted 15° backward so screen faces slightly upward
HEAD_FACE_X = 165.0                     # Front tilted face plane passes through (165, 0, 818)
HEAD_CENTER_Z = 818.0
VISOR_W_Y = 140.0                       # Balanced Kerfus face visor bezel width
VISOR_H_Z = 82.0                        # Visor bezel height
VISOR_DEPTH = 3.5                       # Recessed visor step depth
FRONT_BEZEL_WALL = 4.0                  # Front bezel thickness ahead of CYD LCD glass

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
    return Part.Face(Part.Wire(edges))


def extrude_rounded_rect(x_min, x_max, y_min, y_max, radius, z0, height):
    return make_rounded_rect_face(x_min, x_max, y_min, y_max, radius, z=z0).extrude(Vector(0, 0, height))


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


def make_annular_arc(r_in, r_out, start_deg, end_deg, z0, height):
    """Extrude an annular cylindrical sector from start_deg to end_deg (CCW from +X)."""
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
    face = Part.Face(Part.Wire(edges))
    return face.extrude(Vector(0, 0, height))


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
        """Rotate motor -90 deg around Y (motor can points -X) and align shaft to (0, +/-SHAFT_START_Y, AXLE_Z)."""
        sh = shape.copy()
        orig_shaft = Vector(0.0, side_sign * MOTOR_ORIG_SHAFT_Y, MOTOR_ORIG_SHAFT_Z)
        rot_mat = Placement(
            orig_shaft, Rotation(Vector(0, 1, 0), -90.0)
        ).multiply(Placement(-orig_shaft, Rotation())).toMatrix()
        sh.transformShape(rot_mat, True)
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
    r_rim_in = r_out - 9.5
    r_hub = 14.5
    w = WHEEL_WIDTH

    rim = Part.makeCylinder(r_out, w, Vector(0, 0, 0), Vector(0, 1, 0))
    rim_bore = Part.makeCylinder(r_rim_in, w + 2.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    rim = rim.cut(rim_bore)

    groove = Part.makeCylinder(r_out + 1.0, 3.0, Vector(0, w * 0.5 - 1.5, 0), Vector(0, 1, 0)).cut(
        Part.makeCylinder(r_out - 1.5, 3.0, Vector(0, w * 0.5 - 1.5, 0), Vector(0, 1, 0))
    )
    rim = rim.cut(groove)

    hub = Part.makeCylinder(r_hub, w, Vector(0, 0, 0), Vector(0, 1, 0))
    web_t = 8.0
    web_y0 = (w - web_t) / 2.0

    spokes = []
    n_spokes = 6
    for i in range(n_spokes):
        ang = i * (360.0 / n_spokes)
        sp = Part.makeBox(r_rim_in - r_hub + 8.0, web_t, 9.0, Vector(r_hub - 4.0, web_y0, -4.5))
        sp.rotate(Vector(0, 0, 0), Vector(0, 1, 0), ang)
        spokes.append(sp)

    wheel = rim.fuse([hub] + spokes)

    # 8.0 mm D-shaft bore (+0.15 mm clearance)
    shaft_depth = 17.5
    shaft_cyl = Part.makeCylinder(4.15, shaft_depth + 1.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    d_trim = Part.makeBox(4.0, shaft_depth + 3.0, 12.0, Vector(3.15, -2.0, -6.0))
    d_bore = shaft_cyl.cut(d_trim)
    wheel = wheel.cut(d_bore)

    set_screw = Part.makeCylinder(1.7, r_hub + 2.0, Vector(0.0, 9.0, 0.0), Vector(1, 0, 0))
    wheel = wheel.cut(set_screw)

    cap_recess = Part.makeCylinder(9.5, 3.0, Vector(0, w - 3.0, 0), Vector(0, 1, 0))
    wheel = wheel.cut(cap_recess)

    if side_sign > 0:
        wheel.translate(Vector(0.0, WHEEL_INNER_Y, AXLE_Z))
    else:
        wheel.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180.0)
        wheel.translate(Vector(0.0, -WHEEL_INNER_Y, AXLE_Z))

    return wheel.removeSplitter()


# =============================================================================
# Head-Local Coordinate Helper & ESP32-2432S028R (2.8" CYD) Reference Model
# =============================================================================

def head_local_to_world(shape):
    """Transform a shape in screen-local coords (x=0 on tilted front face, +x outward) into world."""
    sh = shape.copy()
    sh.rotate(Vector(0, 0, 0), Vector(0, 1, 0), HEAD_TILT_DEG)
    sh.translate(Vector(HEAD_FACE_X, 0.0, HEAD_CENTER_Z))
    return sh


def build_cyd_display_mockup():
    """Build reference model of the ESP32-2432S028R (2.8\" CYD) seated behind the visor bezel."""
    # In screen-local coordinates:
    #   x = 0.0        : tilted flat front face of the cylindrical head
    #   x = -VISOR_DEPTH (-3.5) : recessed dark visor plane
    #   x = -VISOR_DEPTH - FRONT_BEZEL_WALL (-7.5) : front LCD glass face
    #   LCD module (69 x 50 x 3.5 mm) spans x in [-11.0, -7.5]
    #   PCB (86 x 50 x 1.6 mm)        spans x in [-12.6, -11.0]
    #   Rear ESP32 shield & headers   span  x in [-19.5, -12.6]
    x_lcd_front = -(VISOR_DEPTH + FRONT_BEZEL_WALL)  # -7.5 mm
    x_lcd_back = x_lcd_front - 3.5                   # -11.0 mm
    x_pcb_back = x_lcd_back - 1.6                    # -12.6 mm
    x_esp_back = x_pcb_back - 6.9                    # -19.5 mm

    lcd = make_box(x_lcd_back, x_lcd_front, -34.5, 34.5, -25.0, 25.0)
    pcb = make_box(x_pcb_back, x_lcd_back, -CYD_PCB_W / 2.0, CYD_PCB_W / 2.0, -CYD_PCB_H / 2.0, CYD_PCB_H / 2.0)
    esp_shield = make_box(x_esp_back, x_pcb_back, -24.0, 10.0, -14.0, 14.0)
    cyd = lcd.fuse([pcb, esp_shield])

    for sy in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            h = make_cyl_x(x_pcb_back - 1.5, sy * CYD_HOLE_DX / 2.0, sz * CYD_HOLE_DZ / 2.0, 5.0, 1.6)
            cyd = cyd.cut(h)

    return head_local_to_world(cyd)


# =============================================================================
# Monolithic Cylindrical Kerfus v2 Full-Body Frame (No Ears, 3 Shelves, Screen)
# =============================================================================

def build_monolithic_frame():
    """Construct the tall, wide cylindrical Kerfus robot frame (Ø400 x 900 mm)."""
    add_parts = []
    cut_parts = []

    # -------------------------------------------------------------------------
    # 1. CYLINDRICAL BASE FLOOR & WHEEL-WELL CUTOUTS (Z = 0 .. 8 mm)
    # -------------------------------------------------------------------------
    base_plate = make_cyl_z(0.0, 0.0, 0.0, BASE_FLOOR_T, OUTER_RADIUS)
    # Carve clean side wheel wells on left & right (|Y| >= 155 mm, X in [-76, +76])
    for s in (-1.0, 1.0):
        y0 = WHEEL_WELL_MIN_Y if s > 0 else -(OUTER_RADIUS + 10.0)
        y1 = (OUTER_RADIUS + 10.0) if s > 0 else -WHEEL_WELL_MIN_Y
        ww = extrude_rounded_rect(
            -WHEEL_WELL_HALF_X, WHEEL_WELL_HALF_X, y0, y1,
            radius=12.0, z0=-1.0, height=BASE_FLOOR_T + 2.0,
        )
        base_plate = base_plate.cut(ww)
    add_parts.append(base_plate)

    # Internal floor stiffening ribs (Z = 8 .. 14 mm)
    for s in (-1.0, 1.0):
        y0 = (INNER_BAY_HALF_Y - 6.0) if s > 0 else -INNER_BAY_HALF_Y
        y1 = INNER_BAY_HALF_Y if s > 0 else -(INNER_BAY_HALF_Y - 6.0)
        add_parts.append(make_box(-132.0, 132.0, y0, y1, BASE_FLOOR_T, BASE_FLOOR_T + 6.0))
    for rx in (-124.0, -64.0, 64.0, 124.0):
        add_parts.append(make_box(rx - 3.0, rx + 3.0, -118.0, 118.0, BASE_FLOOR_T, BASE_FLOOR_T + 5.0))

    # Battery retention side rails (centers 3S/4S LiPo pack between Y = +/-58 mm)
    for s in (-1.0, 1.0):
        y_in = 58.0 if s > 0 else -63.0
        add_parts.append(make_box(-115.0, 65.0, y_in, y_in + 5.0, BASE_FLOOR_T, 26.0))

    # Battery Velcro strap slots through the base floor
    for sx in (-85.0, -25.0, 35.0):
        for sy in (-66.0, 66.0):
            cut_parts.append(make_box(sx - 10.0, sx + 10.0, sy - 2.5, sy + 2.5, -1.0, BASE_FLOOR_T + 2.0))

    # Weight-reduction & airflow slots in base floor
    for sx in (-55.0, 0.0, 55.0):
        cut_parts.append(extrude_rounded_rect(sx - 16.0, sx + 16.0, -40.0, 40.0, 8.0, -1.0, BASE_FLOOR_T + 2.0))

    # Front & Rear Ball-Caster Mounts (at X = +/-160 mm, Y = 0, flat on Z = 0)
    for cx in (-160.0, 160.0):
        add_parts.append(make_cyl_z(cx, 0.0, BASE_FLOOR_T, 6.0, 24.0))
        for dx in (-12.0, 12.0):
            for dy in (-12.0, 12.0):
                cut_parts.append(make_cyl_z(cx + dx, dy, -1.0, BASE_FLOOR_T + 8.0, 1.65))
        for dy in (-15.0, 15.0):
            cut_parts.append(make_cyl_z(cx, dy, -1.0, BASE_FLOOR_T + 8.0, 1.65))

    # -------------------------------------------------------------------------
    # 2. HORIZONTAL WORM-GEAR MOTOR BULKHEADS & MOTOR CAN CRADLES (Z = 8 .. 78 mm)
    # -------------------------------------------------------------------------
    for s in (-1.0, 1.0):
        y_in = INNER_BAY_HALF_Y if s > 0 else -MOTOR_MOUNT_Y
        y_out = MOTOR_MOUNT_Y if s > 0 else -INNER_BAY_HALF_Y

        # Primary 6 mm motor mounting bulkhead (X in [-38, +26] clears cylindrical motor can at X=-38.2)
        add_parts.append(make_box(-38.0, 26.0, y_in, y_out, BASE_FLOOR_T, 78.0))

        # Interior gusset ribs tying motor bulkhead to base floor
        g_in_y0 = (INNER_BAY_HALF_Y - 14.0) if s > 0 else -INNER_BAY_HALF_Y
        g_in_y1 = INNER_BAY_HALF_Y if s > 0 else -(INNER_BAY_HALF_Y - 14.0)
        add_parts.append(make_box(20.0, 26.0, g_in_y0, g_in_y1, BASE_FLOOR_T, ELEC_DECK_Z))
        add_parts.append(make_box(-38.0, -32.0, g_in_y0, g_in_y1, BASE_FLOOR_T, ELEC_DECK_Z))

        # Exact shaft bearing boss clearance bore (Ø19.4 mm at X=0, Z=AXLE_Z)
        cut_parts.append(make_cyl_y(0.0, y_in - 2.0, AXLE_Z, BULKHEAD_THICK + 4.0, 9.7))

        # Exact 4x M4 through-holes (Ø4.4 mm) for rotated Getriebe motor
        for mx in (10.9, -29.1):
            for mz in (AXLE_Z - 14.0, AXLE_Z + 14.0):
                cut_parts.append(make_cyl_y(mx, y_in - 2.0, mz, BULKHEAD_THICK + 4.0, 2.2))

        # Gearbox inner boss clearance pockets (Ø8.2 mm, 2.5 mm deep on motor-facing side)
        pock_y0 = (MOTOR_MOUNT_Y - 2.5) if s > 0 else -(MOTOR_MOUNT_Y + 1.0)
        for bx, bz in (
            (-15.1, AXLE_Z + 5.0),
            (-15.1, AXLE_Z - 5.0),
            (-25.21, AXLE_Z - 10.11 * s),
            (-25.21, AXLE_Z + 10.11 * s),
        ):
            cut_parts.append(make_cyl_y(bx, pock_y0, bz, 3.5, 4.1))

        # Rear motor-can support cradle (motor can center at Y = +/-MOTOR_CAN_Y, Z = AXLE_Z, R=15.5)
        cradle_y0 = MOTOR_MOUNT_Y if s > 0 else -(MOTOR_MOUNT_Y + 24.0)
        cradle_y1 = (MOTOR_MOUNT_Y + 24.0) if s > 0 else -MOTOR_MOUNT_Y
        cradle = make_box(-92.0, -76.0, cradle_y0, cradle_y1, BASE_FLOOR_T, AXLE_Z - 4.0)
        can_clear = make_cyl_x(-104.0, s * MOTOR_CAN_Y, AXLE_Z, 70.0, 16.2)
        cradle = cradle.cut(can_clear)
        add_parts.append(cradle)

    # -------------------------------------------------------------------------
    # 3. CYLINDRICAL LOWER DRIVE SKIRT (Z = 8 .. 118 mm, Ø400 mm)
    # -------------------------------------------------------------------------
    skirt_outer = make_cyl_z(0.0, 0.0, BASE_FLOOR_T, LIDAR_DECK_Z - BASE_FLOOR_T, OUTER_RADIUS)
    skirt_inner = make_cyl_z(0.0, 0.0, BASE_FLOOR_T - 1.0, LIDAR_DECK_Z - BASE_FLOOR_T + 2.0, BASE_INNER_R)
    skirt = skirt_outer.cut(skirt_inner)

    # Clean wheel-arch cutouts on left/right sides (wheels stay completely tucked inside Ø400 mm!)
    for s in (-1.0, 1.0):
        wy0 = WHEEL_WELL_MIN_Y if s > 0 else -(OUTER_RADIUS + 10.0)
        wy1 = (OUTER_RADIUS + 10.0) if s > 0 else -WHEEL_WELL_MIN_Y
        arch_cut = make_prism_xz(
            [
                (-WHEEL_WELL_HALF_X, BASE_FLOOR_T - 2.0),
                ( WHEEL_WELL_HALF_X, BASE_FLOOR_T - 2.0),
                ( WHEEL_WELL_HALF_X, 94.0),
                ( 54.0, 115.0),
                (-54.0, 115.0),
                (-WHEEL_WELL_HALF_X, 94.0),
            ],
            wy0, wy1,
        )
        skirt = skirt.cut(arch_cut)

    # Front horizontal cooling grille vents (+X face)
    for vz in (32.0, 54.0, 76.0):
        skirt = skirt.cut(make_box(160.0, OUTER_RADIUS + 10.0, -56.0, 56.0, vz, vz + 9.0))

    # Rear battery & RPi service hatch (-X face, 45° support-free chamfered arch top)
    rear_hatch = make_prism_yz(
        [(-72.0, 14.0), (72.0, 14.0), (72.0, 74.0), (42.0, 104.0), (-42.0, 104.0), (-72.0, 74.0)],
        -(OUTER_RADIUS + 10.0), -150.0,
    )
    skirt = skirt.cut(rear_hatch)

    # Rear rocker switch (19 x 13 mm) & DC charge port (Ø12.4 mm) on rear shoulders
    skirt = skirt.cut(make_box(-(OUTER_RADIUS + 10.0), -140.0, 88.0, 107.0, 78.0, 91.0))
    skirt = skirt.cut(make_cyl_x(-(OUTER_RADIUS + 10.0), -98.0, 84.5, 70.0, 6.2))
    add_parts.append(skirt)

    # -------------------------------------------------------------------------
    # 4. INTERNAL ELECTRONICS DECK (Z = 64 .. 70 mm) WITH RPI 4 STANDOFFS
    # -------------------------------------------------------------------------
    # Circular internal shelf cropped to clear the open wheel/motor bays (|Y| <= INNER_BAY_HALF_Y)
    elec_disk = make_cyl_z(0.0, 0.0, ELEC_DECK_Z, ELEC_DECK_T, BASE_INNER_R + 2.0)
    elec_clip = make_box(-165.0, 180.0, -INNER_BAY_HALF_Y, INNER_BAY_HALF_Y, ELEC_DECK_Z - 1.0, ELEC_DECK_Z + ELEC_DECK_T + 1.0)
    elec_deck = elec_disk.common(elec_clip)

    # Cable pass-through slots (rear & mid-sides)
    elec_deck = elec_deck.cut(extrude_rounded_rect(-140.0, -122.0, -52.0, 52.0, 5.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    elec_deck = elec_deck.cut(extrude_rounded_rect(36.0, 50.0, -96.0, -56.0, 4.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    elec_deck = elec_deck.cut(extrude_rounded_rect(36.0, 50.0, 56.0, 96.0, 4.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # CPU cooling slots under RPi 4
    for sx in (-42.0, -28.0, -14.0, 0.0):
        elec_deck = elec_deck.cut(extrude_rounded_rect(sx - 3.5, sx + 3.5, -20.0, 20.0, 2.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Universal M3 mounting grid in front bay (MCU & motor driver)
    for gx in range(60, 144, 14):
        for gy in range(-70, 72, 14):
            if gx * gx + gy * gy < (BASE_INNER_R - 14.0) ** 2:
                elec_deck = elec_deck.cut(make_cyl_z(float(gx), float(gy), ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0, 1.65))
    add_parts.append(elec_deck)

    # 4 vertical support columns from base floor to electronics deck (clear of battery bay)
    for cx in (-90.0, 82.0):
        for cy in (-112.0, 112.0):
            add_parts.append(make_box(cx - 5.0, cx + 5.0, cy - 5.0, cy + 5.0, BASE_FLOOR_T, ELEC_DECK_Z))

    # Integrated Raspberry Pi 4 Model B M2.5 standoffs (exact 58 x 49 mm pattern)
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
    # 5. FULL CIRCULAR LIDAR PLATFORM DECK (Z = 118 .. 124 mm, Ø400 mm)
    # -------------------------------------------------------------------------
    # Twin internal arched rails supporting the LiDAR deck over the RPi bay
    for s in (-1.0, 1.0):
        y0 = (INNER_BAY_HALF_Y - 8.0) if s > 0 else -INNER_BAY_HALF_Y
        y1 = INNER_BAY_HALF_Y if s > 0 else -(INNER_BAY_HALF_Y - 8.0)
        rail = make_box(-120.0, 120.0, y0, y1, ELEC_DECK_Z + ELEC_DECK_T, LIDAR_DECK_Z)
        win = make_prism_xz(
            [(-88.0, ELEC_DECK_Z + ELEC_DECK_T), (88.0, ELEC_DECK_Z + ELEC_DECK_T),
             (88.0, 98.0), (68.0, 114.0), (-68.0, 114.0), (-88.0, 98.0)],
            y0 - 2.0, y1 + 2.0,
        )
        add_parts.append(rail.cut(win))

    # Continuous Ø400 mm circular top base deck hooding the tucked drive wheels cleanly!
    lidar_deck = make_cyl_z(0.0, 0.0, LIDAR_DECK_Z, LIDAR_DECK_T, OUTER_RADIUS)
    # USB cable pass-through behind RPLIDAR
    lidar_deck = lidar_deck.cut(extrude_rounded_rect(-50.0, -30.0, -16.0, 16.0, 4.0, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0))
    # Front ventilation cutout ahead of LiDAR (above MCU bay)
    lidar_deck = lidar_deck.cut(extrude_rounded_rect(108.0, 146.0, -52.0, 52.0, 12.0, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0))
    add_parts.append(lidar_deck)

    # Exact 4x M2.5 RPLIDAR mounting holes on LiDAR deck top (Z = 124.0 mm)
    lidar_holes = [
        (-37.0 + LIDAR_SHIFT_X, -28.0 + LIDAR_SHIFT_Y),
        (-37.0 + LIDAR_SHIFT_X,  28.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X, -20.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X,  20.0 + LIDAR_SHIFT_Y),
    ]
    for hx, hy in lidar_holes:
        cut_parts.append(make_cyl_z(hx, hy, LIDAR_DECK_Z - 1.0, LIDAR_DECK_T + 2.0, 1.35))

    # -------------------------------------------------------------------------
    # 6. 360° OPEN LIDAR SCANNER WAIST — 3 SLIM CURVED REAR PILLARS (Z = 124 .. 196 mm)
    # -------------------------------------------------------------------------
    shelf1_z = SHELF_Z_LEVELS[0]
    waist_z0 = LIDAR_DECK_Z + LIDAR_DECK_T
    waist_h = shelf1_z - waist_z0

    for ang in WAIST_PILLAR_ANGLES_DEG:
        a0 = ang - WAIST_PILLAR_ARC_DEG / 2.0
        a1 = ang + WAIST_PILLAR_ARC_DEG / 2.0
        # Slim curved structural pillar along the outer cylinder arc
        pillar = make_annular_arc(WAIST_PILLAR_R_IN, WAIST_PILLAR_R_OUT, a0, a1, waist_z0 - 2.0, waist_h + 4.0)
        add_parts.append(pillar)
        # Flared foot at base (below LiDAR scan plane at Z ~ 165 mm)
        foot = make_annular_arc(WAIST_PILLAR_R_IN - 8.0, WAIST_PILLAR_R_OUT, a0 - 3.5, a1 + 3.5, waist_z0 - 1.0, 13.0)
        add_parts.append(foot)
        # Flared upper capital above LiDAR top (Z = 183..196 mm, clears LiDAR top at 178.6 mm)
        cap = make_annular_arc(WAIST_PILLAR_R_IN - 12.0, WAIST_PILLAR_R_OUT, a0 - 4.0, a1 + 4.0, 183.0, shelf1_z - 183.0 + 1.0)
        add_parts.append(cap)

    # Rear curved cross-ring tying the 3 pillars just beneath Shelf 1 (Z = 184..196 mm, well above LiDAR!)
    waist_ring = make_annular_arc(WAIST_PILLAR_R_IN - 6.0, OUTER_RADIUS, 128.0, 232.0, 184.0, shelf1_z - 184.0 + 1.0)
    add_parts.append(waist_ring)

    # Twin longitudinal under-shelf stiffening beams beneath Shelf 1 (Z = 184..196 mm, clear of LiDAR!)
    for s in (-1.0, 1.0):
        py = s * 116.0
        beam = make_prism_xz(
            [(-155.0, 184.0), (135.0, 188.0), (145.0, shelf1_z), (-155.0, shelf1_z)],
            py - 6.0, py + 6.0,
        )
        add_parts.append(beam)

    # -------------------------------------------------------------------------
    # 7. TALL CYLINDRICAL BODY SHELL (Z = 196 .. 736 mm, Ø400 mm)
    # -------------------------------------------------------------------------
    # Smooth 180° curved cylindrical back & side shell (90°..270°, i.e. X <= 0)
    body_h = HEAD_BASE_Z - shelf1_z
    body_shell = make_annular_arc(
        BODY_INNER_R, OUTER_RADIUS,
        BODY_SHELL_START_DEG, BODY_SHELL_END_DEG,
        shelf1_z, body_h + 2.0,
    )
    add_parts.append(body_shell)

    # Rounded vertical edge trim columns at the left/right edges of the cylindrical shell (X = 0, Y = +/-195)
    # Gives a clean finished edge and extra vertical column rigidity for the cantilevered shelves!
    for s in (-1.0, 1.0):
        edge_col = make_cyl_z(0.0, s * (OUTER_RADIUS - BODY_WALL_T / 2.0), shelf1_z, body_h + 2.0, BODY_WALL_T / 2.0)
        add_parts.append(edge_col)

    # Internal rear vertical spine stiffening rib (also houses the full-height display cable chase!)
    spine_rib = make_box(-(BODY_INNER_R + 4.0), -(BODY_INNER_R - 14.0), -22.0, 22.0, shelf1_z, HEAD_BASE_Z + 4.0)
    add_parts.append(spine_rib)

    # -------------------------------------------------------------------------
    # 8. THREE CIRCULAR KERFUS DELIVERY SHELVES (Z = 196, 376, 556 mm)
    # -------------------------------------------------------------------------
    for idx, sz in enumerate(SHELF_Z_LEVELS):
        # Full Ø400 mm circular shelf deck
        slab = make_cyl_z(0.0, 0.0, sz, SHELF_T, OUTER_RADIUS)
        # 12 mm raised anti-slide circular perimeter lip (R = 194..200 mm)
        rim_out = make_cyl_z(0.0, 0.0, sz + SHELF_T, SHELF_RIM_H, OUTER_RADIUS)
        rim_in = make_cyl_z(0.0, 0.0, sz + SHELF_T - 1.0, SHELF_RIM_H + 2.0, OUTER_RADIUS - SHELF_RIM_T)
        rim = rim_out.cut(rim_in)
        add_parts.append(slab)
        add_parts.append(rim)

        # Tapered side support corbel ribs beneath Shelves 2 & 3 along the cylindrical wall
        if idx > 0:
            for s in (-1.0, 1.0):
                # Side bracket rib right behind X = 0 curving smoothly under the shelf
                corbel_y0 = (BODY_INNER_R - 16.0) if s > 0 else -BODY_INNER_R
                corbel_y1 = BODY_INNER_R if s > 0 else -(BODY_INNER_R - 16.0)
                corbel = make_prism_xz(
                    [(-48.0, sz - 34.0), (-4.0, sz - 34.0), (14.0, sz), (-48.0, sz)],
                    corbel_y0, corbel_y1,
                )
                # Keep strictly inside the outer cylinder
                corbel = corbel.common(make_cyl_z(0.0, 0.0, sz - 40.0, 44.0, OUTER_RADIUS - 0.5))
                add_parts.append(corbel)

                # Smoothly tapered under-shelf stiffening rib preventing shelf sag
                rib = make_prism_xz(
                    [(-160.0, sz - 10.0), (146.0, sz), (-160.0, sz)],
                    s * 105.0 - 5.0, s * 105.0 + 5.0,
                )
                add_parts.append(rib)

    # -------------------------------------------------------------------------
    # 9. CYLINDRICAL TOP SCREEN CROWN (Z = 736 .. 900 mm — NO CAT EARS!)
    # -------------------------------------------------------------------------
    # Full 360° cylindrical head shell with clean top bevel (Z = 888..900)
    crown_cyl_h = (HEAD_TOP_Z - HEAD_CHAMFER_H) - HEAD_BASE_Z
    crown_outer = make_cyl_z(0.0, 0.0, HEAD_BASE_Z, crown_cyl_h, OUTER_RADIUS).fuse(
        make_cone_z(0.0, 0.0, HEAD_TOP_Z - HEAD_CHAMFER_H, HEAD_CHAMFER_H, OUTER_RADIUS, HEAD_CHAMFER_R)
    )

    # Hollow interior of the cylindrical head crown
    crown_inner = make_cyl_z(
        0.0, 0.0,
        HEAD_BASE_Z + HEAD_FLOOR_T,
        (HEAD_TOP_Z - HEAD_CAP_T) - (HEAD_BASE_Z + HEAD_FLOOR_T),
        HEAD_INNER_R,
    )
    head_crown = crown_outer.cut(crown_inner)

    # Add solid internal mounting bulkhead behind the tilted front screen plane so the
    # screen visor, display cutout, and 4x M3 bosses sit in thick, continuous solid material!
    screen_bulkhead_local = make_box(-26.0, 60.0, -140.0, 140.0, -82.0, 82.0)
    screen_bulkhead = head_local_to_world(screen_bulkhead_local).common(crown_outer)
    head_crown = head_crown.fuse(screen_bulkhead)

    # Slice the clean 15° backward-tilted flat front screen face into the +X front of the cylinder!
    # Everything in front of x_local = 0 is shaved cleanly off, creating a wide flat tilted face.
    front_slice = head_local_to_world(make_box(0.0, 90.0, -210.0, 210.0, -120.0, 120.0))
    head_crown = head_crown.cut(front_slice)

    # Sculpt sleek recessed Kerfus visor screen bezel into the tilted front face
    visor_recess = head_local_to_world(
        extrude_rounded_rect_x(
            -VISOR_W_Y / 2.0, VISOR_W_Y / 2.0,
            -VISOR_H_Z / 2.0, VISOR_H_Z / 2.0,
            radius=18.0, x0=-VISOR_DEPTH, depth_x=40.0,
        )
    )
    head_crown = head_crown.cut(visor_recess)

    # Cut open rear electronics cavity behind the front bezel wall so CYD PCB sits flush
    x_lcd_front = -(VISOR_DEPTH + FRONT_BEZEL_WALL)  # -7.5 mm
    x_lcd_back = x_lcd_front - 3.5                   # -11.0 mm
    cyd_rear_pocket = head_local_to_world(
        extrude_rounded_rect_x(
            -(CYD_PCB_W / 2.0 + 1.5), CYD_PCB_W / 2.0 + 1.5,
            -(CYD_PCB_H / 2.0 + 1.5), CYD_PCB_H / 2.0 + 1.5,
            radius=3.0, x0=-55.0, depth_x=(55.0 + x_lcd_front),
        )
    )
    head_crown = head_crown.cut(cyd_rear_pocket)

    # Front display viewing window (62 x 46 mm rounded cutout through the 4 mm front bezel wall)
    disp_win = head_local_to_world(
        extrude_rounded_rect_x(
            -CYD_WIN_W / 2.0, CYD_WIN_W / 2.0,
            -CYD_WIN_H / 2.0, CYD_WIN_H / 2.0,
            radius=3.0, x0=x_lcd_front - 3.0, depth_x=15.0,
        )
    )
    head_crown = head_crown.cut(disp_win)

    # 4x M3 internal mounting bosses for the ESP32-2432S028R PCB (80.0 x 44.0 mm pitch)
    # Bosses run from x_lcd_back (-11.0) forward into the bezel wall (-6.5) so PCB seats flush at x=-11.0!
    for sy in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            by = sy * (CYD_HOLE_DX / 2.0)
            bz = sz * (CYD_HOLE_DZ / 2.0)
            boss = head_local_to_world(make_cyl_x(x_lcd_back, by, bz, 5.0, 3.8))
            head_crown = head_crown.fuse(boss)
            hole = head_local_to_world(make_cyl_x(x_lcd_back - 1.5, by, bz, 7.5, 1.45))
            head_crown = head_crown.cut(hole)

    # Side USB/power cable clearance slot on -Y edge of CYD pocket
    usb_slot = head_local_to_world(
        make_box(-35.0, x_lcd_front - 1.0, -(CYD_PCB_W / 2.0 + 26.0), -(CYD_PCB_W / 2.0 - 2.0), -12.0, 12.0)
    )
    head_crown = head_crown.cut(usb_slot)

    # Front camera pinhole (Ø10 mm) centered in upper visor bezel above the display
    cam_hole = head_local_to_world(make_cyl_x(-30.0, 0.0, 32.0, 45.0, 4.5))
    head_crown = head_crown.cut(cam_hole)

    # Rear service hatch on the -X back of the cylindrical head (easy access to mount screen & cables)
    head_hatch = make_prism_yz(
        [(-64.0, 760.0), (64.0, 760.0), (64.0, 845.0), (38.0, 872.0), (-38.0, 872.0), (-64.0, 845.0)],
        -(OUTER_RADIUS + 10.0), -140.0,
    )
    head_crown = head_crown.cut(head_hatch)

    # Under-head curved support corbels at the top of the cylindrical body shell
    for s in (-1.0, 1.0):
        corbel_y0 = (BODY_INNER_R - 16.0) if s > 0 else -BODY_INNER_R
        corbel_y1 = BODY_INNER_R if s > 0 else -(BODY_INNER_R - 16.0)
        corbel = make_prism_xz(
            [(-48.0, HEAD_BASE_Z - 36.0), (-4.0, HEAD_BASE_Z - 36.0), (14.0, HEAD_BASE_Z), (-48.0, HEAD_BASE_Z)],
            corbel_y0, corbel_y1,
        ).common(make_cyl_z(0.0, 0.0, HEAD_BASE_Z - 40.0, 44.0, OUTER_RADIUS - 0.5))
        add_parts.append(corbel)

    add_parts.append(head_crown)

    # -------------------------------------------------------------------------
    # 10. FULL-HEIGHT INTERNAL CABLE CHASE (HEAD -> SHELVES -> REAR PILLAR -> RPI BAY)
    # -------------------------------------------------------------------------
    # Runs vertically inside the rear spine from the head interior (Z = 750) straight down
    # through the rear center waist pillar into the lower RPi 4 / battery compartment!
    cable_chase = make_box(-192.0, -179.0, -8.0, 8.0, ELEC_DECK_Z + 2.0, HEAD_BASE_Z + HEAD_FLOOR_T + 10.0)
    cut_parts.append(cable_chase)

    # Ensure CYD PCB/LCD cavity stays 100% clear of any overlapping geometry (preserving M3 bosses!)
    cyd_pcb_clear = head_local_to_world(
        extrude_rounded_rect_x(
            -(CYD_PCB_W / 2.0 + 1.25), CYD_PCB_W / 2.0 + 1.25,
            -(CYD_PCB_H / 2.0 + 1.25), CYD_PCB_H / 2.0 + 1.25,
            radius=3.0, x0=-30.0, depth_x=(30.0 + x_lcd_back - 0.05),
        )
    )
    cyd_lcd_clear = head_local_to_world(
        extrude_rounded_rect_x(
            -35.5, 35.5, -(CYD_PCB_H / 2.0 + 1.25), CYD_PCB_H / 2.0 + 1.25,
            radius=2.0, x0=x_lcd_back - 0.1, depth_x=3.7,
        )
    )
    cut_parts.append(cyd_pcb_clear)
    cut_parts.append(cyd_lcd_clear)

    # -------------------------------------------------------------------------
    # COMBINE ALL SOLIDS & APPLY ALL CUTOUTS
    # -------------------------------------------------------------------------
    print("  Fusing monolithic cylindrical frame solids...")
    frame = add_parts[0]
    for p in add_parts[1:]:
        frame = frame.fuse(p)

    print("  Cutting precision mounting holes, pockets, and cable channels...")
    if cut_parts:
        cutter = cut_parts[0]
        for c in cut_parts[1:]:
            cutter = cutter.fuse(c)
        frame = frame.cut(cutter)

    # Ensure bottom stays strictly flat at Z >= 0.0 mm
    floor_trim = make_box(-260.0, 260.0, -260.0, 260.0, -50.0, 0.0)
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


def export_stl(shape, path, lin_defl=0.30):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=lin_defl, AngularDeflection=0.25)
    mesh.write(path)
    print(f"  Exported STL: {os.path.basename(path)} ({mesh.CountFacets} facets)")


def main():
    print("=" * 70)
    print("Kerfus v2 Tall Cylindrical Full-Body Frame Generator (No Ears)")
    print("=" * 70)
    print(f"  Envelope     : Ø{OUTER_DIAMETER:.1f} mm x {TOTAL_HEIGHT:.1f} mm tall "
          f"({TOTAL_HEIGHT + GROUND_CLEARANCE:.1f} mm off floor, H/D = {(TOTAL_HEIGHT + GROUND_CLEARANCE)/OUTER_DIAMETER:.2f})")
    print(f"  Shelves      : {len(SHELF_Z_LEVELS)} circular shelves @ Z = {SHELF_Z_LEVELS} mm")
    print(f"  Target speed : {TARGET_SPEED_KMH:.2f} km/h ({TARGET_SPEED_MPS:.4f} m/s) @ {MOTOR_RPM:.0f} RPM")
    print(f"  Wheel size   : Ø{WHEEL_DIAMETER:.2f} mm (R = {WHEEL_RADIUS:.3f} mm), width = {WHEEL_WIDTH:.1f} mm")
    print(f"  Track width  : {WHEEL_TRACK:.1f} mm (outer Y = +/-{WHEEL_OUTER_Y:.1f} mm, tucked inside Ø{OUTER_DIAMETER:.0f} mm)")
    print(f"  Source CAD   : {SOURCE_FCSTD} (READ-ONLY — will NOT be modified)")

    print("\n1. Loading and placing hardware from Kerfus_corpus.FCStd...")
    hw = load_and_place_existing_hardware()

    print("\n2. Building Ø132.63 mm 5 km/h drive wheels...")
    wheel_left = build_wheel(+1.0)
    wheel_right = build_wheel(-1.0)

    print("\n3. Building ESP32-2432S028R (2.8\" CYD) reference model...")
    cyd_display = build_cyd_display_mockup()

    print("\n4. Building tall cylindrical Kerfus v2 frame (no ears, 3 shelves, screen crown)...")
    frame = build_monolithic_frame()

    fbb = frame.BoundBox
    vol_cm3 = frame.Volume / 1000.0
    est_mass_g = vol_cm3 * 1.24 * 0.25  # ~25% effective fill (walls + 15-20% gyroid infill in PLA/PETG)
    print("\n=== Monolithic Frame Metrics ===")
    print(f"  Bounding Box : X[{fbb.XMin:.1f}, {fbb.XMax:.1f}] ({fbb.XLength:.1f} mm)")
    print(f"                 Y[{fbb.YMin:.1f}, {fbb.YMax:.1f}] ({fbb.YLength:.1f} mm)")
    print(f"                 Z[{fbb.ZMin:.1f}, {fbb.ZMax:.1f}] ({fbb.ZLength:.1f} mm)")
    print(f"  Solid Volume : {vol_cm3:.1f} cm^3 (~{est_mass_g / 1000.0:.2f} kg printed in PLA/PETG @ ~15-20% infill)")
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
    all_ok = verify_clearances(frame, check_parts)
    if not all_ok:
        print("  WARNING: Interference detected! Check output above.")

    # Save FreeCAD document (NEVER touches Kerfus_corpus.FCStd!)
    print(f"\n5. Saving FreeCAD assembly -> {os.path.basename(OUT_FCSTD)} ...")
    doc_name = 'Kerfus_Frame_v2'
    if doc_name in FreeCAD.listDocuments():
        FreeCAD.closeDocument(doc_name)
    doc = FreeCAD.newDocument(doc_name)

    def add_feature(name, label, shape, color=None):
        obj = doc.addObject('Part::Feature', name)
        obj.Label = label
        obj.Shape = shape
        if color is not None and getattr(obj, 'ViewObject', None) is not None:
            try:
                obj.ViewObject.ShapeColor = color
            except Exception:
                pass
        return obj

    o_frame = add_feature('Main_Frame', 'Main_Frame', frame, (0.94, 0.95, 0.97))
    o_wl = add_feature('Wheel_Left', 'Wheel_Left', wheel_left, (0.18, 0.19, 0.21))
    o_wr = add_feature('Wheel_Right', 'Wheel_Right', wheel_right, (0.18, 0.19, 0.21))
    o_ml = add_feature('Getriebe_Motor_Left', 'Getriebe_Motor_Left', hw['motor_left'], (0.55, 0.58, 0.62))
    o_mr = add_feature('Getriebe_Motor_Right', 'Getriebe_Motor_Right', hw['motor_right'], (0.55, 0.58, 0.62))
    o_rpi = add_feature('Raspberry_Pi_4_Model_B', 'Raspberry_Pi_4_Model_B', hw['rpi'], (0.15, 0.52, 0.24))
    o_lid = add_feature('LidarAssembly', 'LidarAssembly', hw['lidar'], (0.15, 0.42, 0.80))
    o_cyd = add_feature('ESP32_CYD_Display', 'ESP32_CYD_Display', cyd_display, (0.12, 0.14, 0.18))

    doc.recompute()
    doc.saveAs(OUT_FCSTD)
    print(f"  Saved {OUT_FCSTD}")

    # Export STEP & STL files
    print("\n6. Exporting STEP & STL files...")
    frame.exportStep(OUT_FRAME_STEP)
    print(f"  Exported STEP: {os.path.basename(OUT_FRAME_STEP)}")

    if FCImport is not None:
        FCImport.export([o_frame, o_wl, o_wr, o_ml, o_mr, o_rpi, o_lid, o_cyd], OUT_ASM_STEP)
        print(f"  Exported STEP: {os.path.basename(OUT_ASM_STEP)}")
    else:
        Part.makeCompound([
            frame, wheel_left, wheel_right,
            hw['motor_left'], hw['motor_right'],
            hw['rpi'], hw['lidar'], cyd_display,
        ]).exportStep(OUT_ASM_STEP)
        print(f"  Exported compound STEP: {os.path.basename(OUT_ASM_STEP)}")

    export_stl(frame, OUT_FRAME_STL, lin_defl=0.30)

    # Export single wheel flat on Z=0 for 3D printing (print x2)
    w_print = wheel_left.copy()
    w_print.translate(Vector(0.0, -WHEEL_INNER_Y, -AXLE_Z))
    w_print.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 90.0)
    wbb = w_print.BoundBox
    w_print.translate(Vector(0.0, 0.0, -wbb.ZMin))
    export_stl(w_print, OUT_WHEEL_STL, lin_defl=0.15)

    # Keep the document open when running inside the FreeCAD GUI so the user can inspect it directly
    if not getattr(FreeCAD, 'GuiUp', False):
        FreeCAD.closeDocument(doc.Name)
    print("\nDone! Original Kerfus_corpus.FCStd was untouched.")


if __name__ == '__main__':
    main()
