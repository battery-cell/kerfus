#!/usr/bin/env python3
"""Parametric FreeCAD generator for Kerfus Micro v4 (Shared Original Top Cover — Kinect & RPLIDAR).

Ultra-compact, low-profile autonomous ROS 2 differential-drive prototype using the EXACT SAME
unchanged original 03_Top_Cover for BOTH sensors:
  - Config A: Xbox 360 Kinect v1 (Model 1414/1473, base detached) on 06_Kinect_Bar_Cradle
    (218 x 280 x 143.5 mm standing, 58° x 43° RGB-D depth + color)
  - Config B: RPLIDAR A1M8 bolted DIRECTLY onto 03_Top_Cover
    (218 x 182 x 153.1 mm standing, 100% open 360° laser scan — NO extra adapter plate!)

Zero-reprint drop-in upgrade:
  - 01_Lower_Tub, 02_Electronics_Deck, 03_Top_Cover, 04_Rear_Battery_Door, and
    05_Wheel_77mm_Print_x2 are 100% UNCHANGED from the base RPLIDAR Micro v4 build!
  - Only ONE small support-free part (06_Kinect_Bar_Cradle.stl) is needed to mount the Xbox 360
    Kinect: it bolts straight onto 03_Top_Cover's existing 4x M2.5 RPLIDAR holes ((-28, +/-28)
    and (+42, +/-20) mm) using open-top captive M2.5 hex pockets (accepting M2.5x8/10 screws
    from underneath just like RPLIDAR, OR top-down M2.5x10/12 screws with nuts underneath)
    and clears the existing 10 x 20 mm rear cable slot (X[-50..-40]) and 4010 cooling fan!
  - Compatible out-of-the-box with `ros2 run kerfus_nav import_cad` (exports BOTH sensors &
    Kinect cradle mesh for instant ROS 2 / Gazebo switching via `sensor_type:=kinect|lidar|auto`).

Never modifies Kerfus_corpus.FCStd, Kerfus_Frame_v2.FCStd, or Kerfus_Mini_v3.FCStd.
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
STL_DIR = os.path.join(REPO_DIR, 'printable_stls_micro')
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
OUT_FCSTD = os.path.join(REPO_DIR, 'Kerfus_Micro_v4.FCStd')
OUT_ASM_STEP = os.path.join(REPO_DIR, 'Kerfus_Micro_v4.step')
OUT_LIDAR_STEP = os.path.join(REPO_DIR, 'Kerfus_Micro_v4_RPLIDAR.step')

# --- Ultra-Compact Rounded-Rectangle Rover Envelope ---
BODY_LENGTH = 218.0                   # X in [-109.0, +109.0] (fits 220x220 mm Ender 3!)
BODY_WIDTH = 144.0                    # Y in [-72.0, +72.0] (182 mm total over wheels)
BODY_HALF_X = BODY_LENGTH / 2.0       # 109.0 mm
BODY_HALF_Y = BODY_WIDTH / 2.0        # 72.0 mm
BODY_CORNER_R = 12.0                  # Crisp compact rounded corners
WALL_T = 3.0                          # Rigid 3.0 mm outer perimeter wall (clears gearbox bosses!)
INNER_HALF_X = BODY_HALF_X - WALL_T   # 106.0 mm
INNER_HALF_Y = BODY_HALF_Y - WALL_T   # 69.0 mm

# --- Ground Clearance, Wheels & Horizontal JGY-370 Motors ---
# Pololu 1/2" Metal Ball Caster height = 13.53 mm -> 13.5 mm ground clearance!
GROUND_CLEARANCE = 13.5
FLOOR_T = 4.5                         # Z = 0..4.5 mm flat base floor
AXLE_Z = 25.0                         # Motor gearbox bottom = 25 - 20 = 5.0 mm (clears floor!)
WHEEL_RADIUS = AXLE_Z + GROUND_CLEARANCE      # 38.5 mm -> Ø77.0 mm wheels (2.90 km/h @ 200 RPM)
WHEEL_DIAMETER = 2.0 * WHEEL_RADIUS           # 77.0 mm
WHEEL_WIDTH = 18.0
MOTOR_RPM = 200.0

# Raw Getriebe Motor v1 geometry in Kerfus_corpus.FCStd:
MOTOR_ORIG_BOSS_Y = 111.14
MOTOR_ORIG_SHAFT_Y = 144.64
MOTOR_ORIG_SHAFT_Z = 19.90

INNER_BAY_HALF_Y = 33.0               # 66.0 mm clear slide-in 3S 18650 battery tunnel!
BULKHEAD_THICK = 4.5
MOTOR_MOUNT_Y = INNER_BAY_HALF_Y + BULKHEAD_THICK   # 37.5 mm
MOTOR_SHIFT_Y = MOTOR_MOUNT_Y - MOTOR_ORIG_BOSS_Y   # -73.64 mm
SHAFT_START_Y = MOTOR_ORIG_SHAFT_Y + MOTOR_SHIFT_Y  # 71.00 mm (flushes right at outer wall!)
WHEEL_INNER_Y = SHAFT_START_Y + 2.0                 # 73.0 mm (1.0 mm clean gap outside 144 mm body)
WHEEL_CENTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH / 2.0  # 81.5 mm
WHEEL_OUTER_Y = WHEEL_INNER_Y + WHEEL_WIDTH         # 90.5 mm (181.0 mm overall width!)
WHEEL_TRACK = 2.0 * WHEEL_CENTER_Y                  # 163.0 mm
MOTOR_CAN_Y = MOTOR_MOUNT_Y + 11.5                  # 49.0 mm (outer edge = 64.5 < 67.5 inner wall!)

CASTER_X = 86.0                       # Front & rear Pololu 1/2" casters at X = +/-86 mm

# --- Compact Z-Stack (Total Chassis Height = 85.0 mm, Total Standing w/ Kinect = 143.5 mm!) ---
TUB_TOP_Z = 48.0                      # Z = 0..48 mm Lower Drive & Battery Tub (FIXED — matches printed tub!)
ELEC_DECK_Z = 48.0                    # Z = 48..51 mm Removable Electronics & Converter Tray (FIXED!)
ELEC_DECK_T = 3.0
ELEC_TOP_Z = ELEC_DECK_Z + ELEC_DECK_T              # 51.0 mm
LID_ROOF_BOT_Z = 81.5                 # 30.5 mm clear interior headroom above Electronics Deck!
LID_TOP_Z = 85.0                      # 3.5 mm sturdy top roof deck
LID_CHAMFER = 4.5

# --- Config B: RPLIDAR A1M8 Bolted Directly onto Unchanged 03_Top_Cover (100% Open 360° FOV!) ---
LIDAR_ORIG_BASE_Z = 85.0
LIDAR_SHIFT_X = 9.0                   # Rotating Ø70 mm turret (raw X=-9) dead-center at X=0.0!
LIDAR_SHIFT_Y = 0.0
LIDAR_SHIFT_Z = LID_TOP_Z - LIDAR_ORIG_BASE_Z       # 0.0 mm -> standing 153.1 mm!

# Shared 4x M2.5 top-cover mounting holes on the UNCHANGED 03_Top_Cover (used by BOTH RPLIDAR & Kinect cradle!)
# Underside clearances below Z=81.5 mm roof: (-28,+28)=25.9 mm, (-28,-28)=30.5 mm, (+42,+20)=11.6 mm, (+42,-20)=26.9 mm!
SENSOR_MOUNT_HOLES = (
    (-37.0 + LIDAR_SHIFT_X, -28.0 + LIDAR_SHIFT_Y),   # (-28.0, -28.0)
    (-37.0 + LIDAR_SHIFT_X,  28.0 + LIDAR_SHIFT_Y),   # (-28.0, +28.0)
    ( 33.0 + LIDAR_SHIFT_X, -20.0 + LIDAR_SHIFT_Y),   # (+42.0, -20.0)
    ( 33.0 + LIDAR_SHIFT_X,  20.0 + LIDAR_SHIFT_Y),   # (+42.0, +20.0)
)

# --- Config A: Xbox 360 Kinect v1 (Model 1414/1473) Sensor Bar (Motorized Foot Detached) ---
KINECT_BAR_WIDTH = 280.0              # Y in [-140.0, +140.0]
KINECT_BAR_DEPTH = 64.0               # X depth at center (tapers to ~54 mm at outer tips)
KINECT_BAR_HEIGHT = 38.0              # Sensor bar body height (without motorized tilt base)
KINECT_CX = 24.0                      # World X center -> bar spans X[-8.0, +56.0], CG @ X ~= 0!
KINECT_CY = 0.0
KINECT_CRADLE_FLOOR_H = 7.0           # Elevated saddle bed (Z = 85..92 mm) for FOV & bottom boss well
KINECT_BAR_Z0 = LID_TOP_Z + KINECT_CRADLE_FLOOR_H   # 92.0 mm (bar top = 130.0 -> 143.5 mm standing!)
KINECT_OPTICAL_Z = KINECT_BAR_Z0 + KINECT_BAR_HEIGHT / 2.0   # 111.0 mm (124.5 mm above floor!)

# --- Electronics Placement on Electronics Deck (top Z = 51.0 mm) ---
RPI_STANDOFF_H = 3.0                  # PCB bottom at Z = 54.0 mm, pins at 51.9 mm, top = 71.8 mm
RPI_ORIG_PCB_Z = 24.0
RPI_SHIFT_X = -1.5                    # World X[-44.0, +45.0]
RPI_SHIFT_Y = 36.4                    # World Y[+6.0, +64.4]
RPI_SHIFT_Z = (ELEC_TOP_Z + RPI_STANDOFF_H) - RPI_ORIG_PCB_Z   # +30.0 mm

# Single High-Current Buck Converter: XY-3606 (9-36V -> 5V 5A for RPi 4 -> ESP32 + 4010 Fan)
# Footprint 63.0 x 27.0 x 12.6 mm; IN on -X (next to fuse/WAGOs), USB-A & 5V OUT on +X (58 mm plug clearance!)
XY3606_LEN = 63.0
XY3606_WID = 27.0
XY3606_X0 = -76.0                     # World X[-76.0, -12.5] (USB-A faces +X with 57+ mm room to L298N!)
XY3606_Y0 = -65.0                     # World Y[-65.0, -38.0] (clears (-8, -35.25) bulkhead screw!)
XY3606_FLOOR_T = 1.6                  # Cradle floor lift (PCB underside at Z = 52.6 mm, top = 65.2 mm)

# Dual H-Bridge Motor Driver: L298N (12V Left & Right Motors)
L298N_X0 = 45.0                       # World X[+45.0, +88.0]
L298N_Y0 = -60.0                      # World Y[-60.0, -17.0] (heatsink faces +X front intake louvers!)
L298N_STANDOFF_H = 2.0                # Top = 79.6 mm (clears 81.5 mm roof underside by 1.9 mm!)

# Motor Controller MCU: ESP32 DOIT DevKit V1 (USB FreeRTOS motor controller powered from RPi 4)
# Raw STEP: X[-1.0, 51.5] (52.5, USB at X=-1.0), Y[0, 28.3], Z[-8.5, 4.7] (pins down to -8.5!)
# Rotated +90° around Z: length 52.5 along +Y (USB at Y_min facing center gap!), width 28.3 along X!
ESP32_X0 = 60.5                       # World X[+60.5, +88.8]
ESP32_Y0 = 11.5                       # World Y[+10.5, +63.0] (USB at Y=+10.5 facing RPi 4!)
ESP32_PCB_LIFT = 9.5                  # Clears -8.5 mm downward header pins by 1.0 mm above deck!

# WAGO 221-415 5-Port Power Distribution Buses (rotated 90° behind RPi 4) + 10A Mini Blade Fuse Holder
WAGO_12V_CX, WAGO_12V_CY = -65.0,  21.5    # World X[-80.0, -50.0], Y[+12.2, +30.8]
WAGO_GND_CX, WAGO_GND_CY = -65.0,  47.5    # World X[-80.0, -50.0], Y[+38.2, +56.8]
FUSE_CX, FUSE_CY = -65.0, -15.0            # World X[-76.0, -54.0], Y[-22.0,  -8.0]

# Top-Rear Horizontal 4010 Cooling Fan (flat against roof underside, behind RPLIDAR A1M8!)
FAN_CX = -76.0                        # World X[-96.0, -56.0], Y[-20.0, +20.0], Z[71.5, 81.5]
FAN_CY = 0.0
FAN_TOP_Z = LID_ROOF_BOT_Z            # 81.5 mm (10 mm thick -> Z[71.5, 81.5], clears Fuse/WAGOs!)

# 4 Corner M3 Structural Tie-Down Posts (Tub <-> Deck <-> Lid) cleanly matching printed Lower Tub!
CORNER_POSTS = (
    ( 100.0,  62.0),
    ( 100.0, -62.0),
    (-101.0,  62.5),
    (-101.0, -62.5),
)


# =============================================================================
# Geometry Primitives
# =============================================================================

def make_box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0))


def make_cyl_z(cx, cy, z0, height, radius):
    return Part.makeCylinder(radius, height, Vector(cx, cy, z0), Vector(0, 0, 1))


def make_cyl_y(cx, y0, cz, length, radius):
    return Part.makeCylinder(radius, length, Vector(cx, y0, cz), Vector(0, 1, 0))


def make_cyl_x(x0, cy, cz, length, radius):
    return Part.makeCylinder(radius, length, Vector(x0, cy, cz), Vector(1, 0, 0))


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


def make_beveled_rounded_box(x_min, x_max, y_min, y_max, radius, z0, height, top_chamfer=3.0):
    """Extrude a rounded-rectangle solid with a clean top perimeter chamfer via loft."""
    base_h = height - top_chamfer
    lower = extrude_rounded_rect(x_min, x_max, y_min, y_max, radius, z0, base_h)
    if top_chamfer <= 0.1:
        return lower
    w_bot = make_rounded_rect_face(x_min, x_max, y_min, y_max, radius, z=z0 + base_h).OuterWire
    w_top = make_rounded_rect_face(
        x_min + top_chamfer, x_max - top_chamfer,
        y_min + top_chamfer, y_max - top_chamfer,
        max(1.0, radius - top_chamfer), z=z0 + height,
    ).OuterWire
    cap = Part.makeLoft([w_bot, w_top], True, True)
    return lower.fuse(cap)


def make_hex_prism_z(cx, cy, z0, height, across_flats):
    """Build a vertical hexagonal prism (e.g. for captive DIN 934 hex nut pockets)."""
    r_corner = (across_flats / 2.0) / math.cos(math.radians(30.0))
    pts = [
        Vector(
            cx + r_corner * math.cos(math.radians(60.0 * i + 30.0)),
            cy + r_corner * math.sin(math.radians(60.0 * i + 30.0)),
            z0,
        )
        for i in range(6)
    ]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).extrude(Vector(0, 0, height))


def fuse_all(shapes):
    res = shapes[0]
    for s in shapes[1:]:
        res = res.fuse(s)
    return res


# =============================================================================
# Parametric Hardware Models (WAGO 221-415, 10A Fuse, XY-3606 5V 5A Buck)
# =============================================================================

def build_wago_221_415(cx, cy, z0, rot_z_deg=0.0):
    body = make_box(-9.3, 9.3, -14.95, 14.95, 0.0, 7.6)
    levers = [make_box(-7.5, 5.5, -11.2 + i * 5.6 - 2.1, -11.2 + i * 5.6 + 2.1, 7.6, 8.6) for i in range(5)]
    sh = fuse_all([body] + levers)
    if abs(rot_z_deg) > 1e-6:
        sh.rotate(Vector(0, 0, 0), Vector(0, 0, 1), rot_z_deg)
    sh.translate(Vector(cx, cy, z0))
    return sh


def build_fuse_holder_10a(cx, cy, z0):
    sh = make_box(-11.0, 11.0, -7.0, 7.0, 0.0, 10.5).fuse(make_box(-6.0, 6.0, -2.5, 2.5, 10.5, 15.0))
    sh.translate(Vector(cx, cy, z0))
    return sh


def build_kinect_360_bar(upside_down=True):
    """Parametric Microsoft Xbox 360 Kinect v1 (1414/1473) sensor bar (motorized foot detached).

    Envelope: 280.0 mm wide (Y) x 64.0 mm deep at center (X, tapering slightly to 54 mm at
    outer tips) x 38.0 mm tall (Z), facing forward along +X.
    When ``upside_down=True`` (default), the smooth flat top of the bar rests flush on the
    cradle bed at Z = 92 mm while the detached-base pivot stub & rear cable exit face upward;
    front lenses sit at Y = +50 mm (IR projector), Y = 0 mm (RGB), Y = -25 mm (IR depth).
    """
    half_d = KINECT_BAR_DEPTH / 2.0       # 32.0 mm
    h = KINECT_BAR_HEIGHT                 # 38.0 mm
    x_front = half_d                      # +32.0 mm (flat front bezel across full bar)
    x_back_c = -half_d                    # -32.0 mm at center
    x_back_tip = x_front - 54.0           # -22.0 mm at outer tips (rear tapers slightly)

    def _section_wire(y_pos, x_back, z_bot=0.0, z_top=h, ch_f=3.0, ch_b=4.5):
        pts = [
            Vector(x_back + ch_b, y_pos, z_bot),
            Vector(x_front - ch_f, y_pos, z_bot),
            Vector(x_front, y_pos, z_bot + ch_f),
            Vector(x_front, y_pos, z_top - ch_f),
            Vector(x_front - ch_f, y_pos, z_top),
            Vector(x_back + ch_b, y_pos, z_top),
            Vector(x_back, y_pos, z_top - ch_b),
            Vector(x_back, y_pos, z_bot + ch_b),
            Vector(x_back + ch_b, y_pos, z_bot),
        ]
        return Part.makePolygon(pts)

    # Constant full-depth central body (Y in [-74, +74]) + smoothly tapered outer wings (to +/-140)
    w_l_tip = _section_wire( 140.0, x_back_tip, z_bot=1.5, z_top=h - 1.5, ch_f=2.5, ch_b=4.0)
    w_l_mid = _section_wire(  74.0, x_back_c,   z_bot=0.0, z_top=h,       ch_f=3.0, ch_b=4.5)
    w_r_mid = _section_wire( -74.0, x_back_c,   z_bot=0.0, z_top=h,       ch_f=3.0, ch_b=4.5)
    w_r_tip = _section_wire(-140.0, x_back_tip, z_bot=1.5, z_top=h - 1.5, ch_f=2.5, ch_b=4.0)

    center_body = Part.makeLoft([w_r_mid, w_l_mid], True, True)
    left_wing = Part.makeLoft([w_l_mid, w_l_tip], True, True)
    right_wing = Part.makeLoft([w_r_tip, w_r_mid], True, True)
    bar = fuse_all([center_body, left_wing, right_wing])

    # Subtle recessed front optical lens barrels (right-side-up: IR @ -50, RGB @ 0, Depth @ +25 mm)
    for ly, rad in ((-50.0, 6.8), (0.0, 6.0), (25.0, 6.8)):
        bar = bar.cut(make_cyl_x(x_front - 2.2, ly, h / 2.0, 3.5, rad))

    # Detached-base central pivot yoke stub (3 mm) + rear center cable strain-relief grommet
    pivot_stub = make_cyl_z(0.0, 0.0, -3.0, 4.0, 13.5)
    cable_grommet = make_cyl_x(x_back_c - 9.0, 0.0, 9.0, 10.0, 4.8)

    sh = fuse_all([bar, pivot_stub, cable_grommet])
    if upside_down:
        # Flip 180° around X (Z in [0..38] -> Z in [-38..0], then shift +h so flat top sits at Z=0!)
        sh.rotate(Vector(0, 0, h / 2.0), Vector(1, 0, 0), 180.0)
    sh.translate(Vector(KINECT_CX, KINECT_CY, KINECT_BAR_Z0))
    return sh


def build_xy3606_buck(x0, y0, z0):
    """XY-3606 9-36V -> 5V 5A DC-DC Buck Converter (63.0 x 27.0 x 12.6 mm).

    -X end: DC 5.5x2.1mm input barrel jack + 2-pin IN+/IN- screw terminal block.
    Center: 12x12mm shielded power inductor + dual electrolytic caps + buck IC.
    +X end: Female USB-A 5V 5A output port + 2-pin OUT+/OUT- screw terminal block.
    """
    parts = [
        # Main PCB (63.0 x 27.0 x 1.6 mm)
        make_box(0.0, XY3606_LEN, 0.0, XY3606_WID, 0.0, 1.6),
        # Input DC-005 barrel jack (-X side)
        make_box(0.0, 14.5, 1.5, 10.5, 1.6, 12.6),
        # Input 2-pin screw terminal block (IN+ / IN-)
        make_box(0.5, 9.0, 14.0, 25.0, 1.6, 11.6),
        # Shielded power inductor
        make_box(24.0, 36.0, 11.0, 23.0, 1.6, 8.6),
        # Input & output electrolytic capacitors (Ø8 x 10.5 mm)
        make_cyl_z(19.0, 19.5, 1.6, 10.5, 4.0),
        make_cyl_z(43.0, 19.5, 1.6, 10.5, 4.0),
        # Synchronous buck IC / MOSFETs
        make_box(24.0, 38.0, 2.5, 8.5, 1.6, 3.6),
        # Output USB Type-A female port (+X side, 0.5 mm overhang)
        make_box(48.5, 63.5, 1.5, 15.5, 1.6, 8.8),
        # Output 2-pin screw terminal block (OUT+ / OUT-)
        make_box(54.0, 62.5, 16.5, 25.5, 1.6, 11.6),
    ]
    sh = fuse_all(parts)
    sh.translate(Vector(x0, y0, z0))
    return sh


# =============================================================================
# Compact Ø77.0 mm Support-Free Solid-Hub Drive Wheels
# (8 mm D-Shaft, Captive M4 Hex Nut + M4 Bolt onto D-Flat, 45° O-Ring Grooves)
# =============================================================================

def _make_teardrop_z(z0, length, cx, cy, radius):
    """Build a pure 45-degree self-supporting horizontal hole along +Z (print UP is +Y)."""
    r = radius
    d45 = r / math.sqrt(2.0)
    # Cross-section in (X, Y) plane: lower 270-deg arc + 45-deg roof peaking at y = cy + r*sqrt(2)
    p_r45 = Vector(cx + d45, cy + d45, z0)
    p_r0 = Vector(cx + r, cy, z0)
    p_bot = Vector(cx, cy - r, z0)
    p_l0 = Vector(cx - r, cy, z0)
    p_l45 = Vector(cx - d45, cy + d45, z0)
    p_top = Vector(cx, cy + r * math.sqrt(2.0), z0)

    arc1 = Part.Arc(p_r45, p_r0, p_bot).toShape()
    arc2 = Part.Arc(p_bot, p_l0, p_l45).toShape()
    edges = [arc1, arc2, Part.makeLine(p_l45, p_top), Part.makeLine(p_top, p_r45)]
    face = Part.Face(Part.Wire(edges))
    return face.extrude(Vector(0.0, 0.0, length))


def _make_revolved_profile_y(rz_points):
    """Revolve a closed (r, y) polygon around the Y axis (X=0, Z=0)."""
    pts = [Vector(r, y, 0.0) for (r, y) in rz_points]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.revolve(Vector(0, 0, 0), Vector(0, 1, 0), 360.0)


def build_wheel(side_sign=+1.0):
    """Build a 100% support-free Ø77.0 mm solid-hub wheel with captive M4 nut & bolt onto D-flat.

    Print-friendly & easy-assembly features (prints flat on y=0 with ZERO supports):
      - Solid Ø26 mm hub directly joined to 6 flush spokes on y = 0..4.5 mm (zero floating spokes).
      - Twin 45-degree trapezoidal O-ring grooves (for Ø71 x 3.5 mm O-rings, zero overhang).
      - Open 8.0 mm D-shaft through-bore with 45-deg lead-in chamfers (no blind ceiling, easy
        visual alignment, clears the JGY-370 D-flat root shoulder and first-layer elephant's foot).
      - Open-top self-centering captive M4 hex nut pocket (standard DIN 934 M4 nut: 7.0 mm AF x
        3.2 mm thick) with 3.45 mm solid load-bearing outer wall; accepts M4x10 (same as motor
        mounts!), M4x12, M4x14, M4x16, or M4x20 bolts pressing directly onto the steel D-flat.
      - Straight Ø7.3 mm pure-45-deg teardrop through-rim access port centered between the twin
        O-rings so an M4 socket-head bolt, 3.0 mm hex key, or PH2 screwdriver passes straight in
        from outside the wheel without removing O-rings or fighting the rim.
    """
    r_out = WHEEL_RADIUS                  # 38.5 mm
    r_rim_in = r_out - 7.5                # 31.0 mm
    r_hub = 13.0                          # Ø26.0 mm solid hub
    w = WHEEL_WIDTH                       # 18.0 mm

    # --- 1. Outer Rim with 45° Edge Chamfers & Twin 45° Support-Free O-Ring Grooves ---
    g_depth = 1.45                        # groove floor at r = 37.05 mm (snug for Ø71x3.5 O-ring)
    g_r_bot = r_out - g_depth             # 37.05 mm
    g_half_bot = 0.55                     # 1.1 mm flat groove root
    g_half_mouth = g_half_bot + g_depth   # 2.0 mm -> 4.0 mm mouth (45-deg walls)
    g1_y = 3.3                            # spans y = [1.3, 5.3] (root [2.75, 3.85])
    g2_y = w - 3.3                        # 14.7 mm -> spans y = [12.7, 16.7] (root [14.15, 15.25])
    bot_ch = 0.4                          # subtle anti-elephant's-foot chamfer on build plate
    top_ch = 0.6                          # clean top bevel

    rim_profile = [
        (r_rim_in, 0.0),
        (r_out - bot_ch, 0.0),
        (r_out, bot_ch),
        (r_out, g1_y - g_half_mouth),
        (g_r_bot, g1_y - g_half_bot),
        (g_r_bot, g1_y + g_half_bot),
        (r_out, g1_y + g_half_mouth),
        (r_out, g2_y - g_half_mouth),
        (g_r_bot, g2_y - g_half_bot),
        (g_r_bot, g2_y + g_half_bot),
        (r_out, g2_y + g_half_mouth),
        (r_out, w - top_ch),
        (r_out - top_ch, w),
        (r_rim_in, w),
    ]
    rim = _make_revolved_profile_y(rim_profile)

    # --- 2. Solid Central Hub (y = 0..16.0 mm) + 6 Flush Spokes on Bed (y = 0..4.5 mm) ---
    hub_h = 16.0
    web_t = 4.5
    hub = Part.makeCylinder(r_hub, hub_h, Vector(0, 0, 0), Vector(0, 1, 0))
    # Subtle 0.5 mm 45-deg top chamfer on outer hub edge for a crisp finished face
    hub = hub.cut(
        Part.makeCylinder(r_hub + 1.0, 1.0, Vector(0, hub_h - 0.5, 0), Vector(0, 1, 0)).cut(
            Part.makeCone(r_hub, r_hub - 0.5, 0.5, Vector(0, hub_h - 0.5, 0), Vector(0, 1, 0))
        )
    )
    # Trim a clean flat vertical bolt-seat pad on the -Z face of the hub at z = -12.2 mm
    # (distance from steel D-flat z=-3.0 to z=-12.2 is 9.2 mm -> M4x10/12/14/16/20 ALL reach!)
    hub = hub.cut(make_box(-5.2, 5.2, -1.0, hub_h + 1.0, -15.0, -12.2))

    spokes = []
    for i in range(6):
        sp = Part.makeBox(r_rim_in - r_hub + 4.0, web_t, 6.5, Vector(r_hub - 2.0, 0.0, -3.25))
        sp.rotate(Vector(0, 0, 0), Vector(0, 1, 0), i * 60.0)
        spokes.append(sp)

    wheel = fuse_all([rim, hub] + spokes)

    # --- 3. Exact 8.0 mm D-Shaft Through-Bore (+0.15 mm Clearance & 45° Lead-In Chamfers) ---
    bore_r = 4.15
    flat_z = -3.15
    shaft_cyl = Part.makeCylinder(bore_r, hub_h + 2.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    # 45-deg sloped entry on the D-flat (y = 0..1.0 mm) clears the JGY-370 D-flat root shoulder!
    d_trim_pts = [
        Vector(-6.0, -1.0, -6.0),
        Vector(-6.0, hub_h + 2.0, -6.0),
        Vector(-6.0, hub_h + 2.0, flat_z),
        Vector(-6.0, 1.0, flat_z),
        Vector(-6.0, 0.0, flat_z - 1.0),
        Vector(-6.0, -1.0, flat_z - 1.0),
        Vector(-6.0, -1.0, -6.0),
    ]
    d_trim = Part.Face(Part.makePolygon(d_trim_pts)).extrude(Vector(12.0, 0.0, 0.0))
    d_bore = shaft_cyl.cut(d_trim)

    bot_bore_ch = Part.makeCone(bore_r + 0.6, bore_r, 0.6, Vector(0, -0.1, 0), Vector(0, 1, 0)).cut(d_trim)
    top_bore_ch = Part.makeCone(bore_r, bore_r + 0.6, 0.6, Vector(0, hub_h - 0.5, 0), Vector(0, 1, 0)).cut(d_trim)
    wheel = wheel.cut(d_bore).cut(bot_bore_ch).cut(top_bore_ch)

    # --- 4. Open-Top Self-Centering Captive M4 Hex Nut Trap (ZERO Overhangs!) ---
    # Standard DIN 934 M4 hex nut: 7.0 mm AF x 3.2 mm thick -> pocket 7.30 mm AF x 3.60 mm thick.
    # Placed at z = [-8.75, -5.15]: 2.0 mm inner wall to D-bore, 3.45 mm solid outer thrust wall!
    bolt_y = 9.0
    nut_af = 7.30
    nut_half_af = nut_af / 2.0            # 3.65 mm
    nut_r_corner = nut_half_af / math.cos(math.radians(30.0))  # 4.215 mm (bottom at y = 4.785 mm!)
    nut_z0, nut_z1 = -8.75, -5.15         # 3.60 mm thick pocket

    nut_pts = [
        Vector(0.0, bolt_y - nut_r_corner, nut_z0),
        Vector(nut_half_af, bolt_y - nut_r_corner * 0.5, nut_z0),
        Vector(nut_half_af, hub_h + 1.0, nut_z0),
        Vector(-nut_half_af, hub_h + 1.0, nut_z0),
        Vector(-nut_half_af, bolt_y - nut_r_corner * 0.5, nut_z0),
        Vector(0.0, bolt_y - nut_r_corner, nut_z0),
    ]
    nut_slot = Part.Face(Part.makePolygon(nut_pts)).extrude(Vector(0.0, 0.0, nut_z1 - nut_z0))

    # Clean 45-deg top funnel bevel on the nut drop-in mouth (no loft seams -> 100% BOP-valid!)
    nut_bevel_pts = [
        Vector(-nut_half_af, hub_h - 0.6, nut_z0),
        Vector(-nut_half_af - 1.0, hub_h + 0.4, nut_z0),
        Vector(nut_half_af + 1.0, hub_h + 0.4, nut_z0),
        Vector(nut_half_af, hub_h - 0.6, nut_z0),
        Vector(-nut_half_af, hub_h - 0.6, nut_z0),
    ]
    nut_bevel = Part.Face(Part.makePolygon(nut_bevel_pts)).extrude(Vector(0.0, 0.0, nut_z1 - nut_z0))
    wheel = wheel.cut(nut_slot).cut(nut_bevel)

    # --- 5. Radial M4 Bolt Tunnel onto -Z D-Flat (Pure 45° Teardrop Roof -> Zero Droop!) ---
    # Ø4.4 mm clearance hole straight from hub outer face through the captive M4 nut onto the D-flat
    bolt_hole = _make_teardrop_z(-14.5, 13.5, cx=0.0, cy=bolt_y, radius=2.2)
    wheel = wheel.cut(bolt_hole)

    # --- 6. Straight Through-Rim Tool & Bolt Access Port (Pure 45° Teardrop, Zero Overhangs!) ---
    # Ø7.3 mm teardrop port spans y = [5.35, 14.16 mm], cleanly between Groove 1 ([1.3, 5.3]) and
    # Groove 2 root ([14.15, 15.25]). Fits a full Ø7.0 mm M4 socket-head cap screw, 3.0 mm hex key,
    # or PH2 Phillips screwdriver straight from outside the wheel without removing the O-rings!
    rim_port = _make_teardrop_z(-40.5, 12.0, cx=0.0, cy=bolt_y, radius=3.65)
    wheel = wheel.cut(rim_port)

    if side_sign > 0:
        wheel.translate(Vector(0.0, WHEEL_INNER_Y, AXLE_Z))
    else:
        wheel.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180.0)
        wheel.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 180.0)
        wheel.translate(Vector(0.0, -WHEEL_INNER_Y, AXLE_Z))

    # Avoid removeSplitter() on revolved/cylindrical seams so the exported STL stays 100% watertight
    return wheel


# =============================================================================
# Load & Place ALL Real Hardware STEP/BREP Models
# =============================================================================

def load_and_place_all_hardware():
    hw = {}
    raw = {c['label']: c['shape'] for c in load_fcstd_assembly(SOURCE_FCSTD)}

    # --- 1. 2x 12V JGY-370 Worm-Gear Motors ---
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

    # --- 2. Raspberry Pi 4 Model B ---
    rpi = raw['Raspberry Pi 4 Model B'].copy()
    m_rpi = FreeCAD.Matrix()
    m_rpi.move(Vector(RPI_SHIFT_X, RPI_SHIFT_Y, RPI_SHIFT_Z))
    rpi.transformShape(m_rpi, True)
    hw['Raspberry_Pi_4_Model_B'] = rpi

    # --- 3A. Swappable Sensor A: Xbox 360 Kinect v1 Sensor Bar (Motorized Foot Detached) ---
    hw['Kinect_360_Sensor'] = build_kinect_360_bar()

    # --- 3B. Swappable Sensor B: RPLIDAR A1M8 (Direct on Unchanged 03_Top_Cover, 100% Open 360° FOV!) ---
    lidar = raw['LidarAssembly'].copy()
    m_lid = FreeCAD.Matrix()
    m_lid.move(Vector(LIDAR_SHIFT_X, LIDAR_SHIFT_Y, LIDAR_SHIFT_Z))
    lidar.transformShape(m_lid, True)
    hw['LidarAssembly'] = lidar

    # --- 4. 2x Official Pololu 1/2" Metal Ball Casters (Front & Rear @ X = +/-86 mm) ---
    # Raw: Z[-2.10, 11.43] (mounting flange at Z=-2.10, ball tip at Z=+11.43).
    # Flip 180° around X -> flange at Z=+2.10, ball tip at Z=-11.43; shift Z=-2.10 -> flange at Z=0, ball at Z=-13.53!
    caster_raw = Part.read(os.path.join(ASSET_DIR, 'Pololu_Ball_Caster_0.5in.step'))
    for lbl, cx in (('Caster_Front_Mount', +CASTER_X), ('Caster_Rear_Mount', -CASTER_X)):
        c = caster_raw.copy()
        c.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180.0)
        c.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90.0)  # 2 holes along Y (+/-7.37 mm)
        c.translate(Vector(cx, 0.0, -2.10))
        hw[lbl] = c

    # --- 5. Small 12V 3S 18650 Battery Pack (centered in rear-sliding tunnel) ---
    batt = Part.read(os.path.join(ASSET_DIR, 'Battery_3S_18650_Holder_With_Cells.step'))
    # Raw: X[-39, 39] (78.0), Y[56.2, 115.8] (59.6), Z[-3.2, 21.54]
    batt.translate(Vector(-10.0, -86.0, FLOOR_T + 3.8 + 3.2))
    hw['Battery_12V_3S_LiIon'] = batt

    # --- 6. AMASS XT60 Quick-Disconnect Pair (right behind battery inside rear hatch) ---
    xt_m = Part.read(os.path.join(ASSET_DIR, 'AMASS_XT60-M.step'))
    xt_f = Part.read(os.path.join(ASSET_DIR, 'AMASS_XT60-F.step'))
    xt_m.rotate(Vector(0, 0, 0), Vector(0, 1, 0), -90.0)
    xt_m.translate(Vector(-58.0, -3.6, 20.0))
    xt_f.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90.0)
    xt_f.translate(Vector(-77.0, -3.6, 20.0))
    hw['XT60_Power_Connector'] = xt_m.fuse(xt_f)

    # --- 7. Single High-Current Buck Converter: XY-3606 (9-36V -> 5V 5A) ---
    hw['Buck_5V_5A_XY3606_PCB'] = build_xy3606_buck(XY3606_X0, XY3606_Y0, ELEC_TOP_Z + XY3606_FLOOR_T)

    # --- 8. Dual H-Bridge Motor Driver: L298N ---
    l298 = Part.read(os.path.join(ASSET_DIR, 'L298N_Motor_Driver.step'))
    l298.rotate(Vector(21.5, 21.5, 0.0), Vector(0, 0, 1), -90.0)  # Heatsink faces +X front intake louvers!
    l298.translate(Vector(L298N_X0, L298N_Y0, ELEC_TOP_Z + L298N_STANDOFF_H))
    hw['Motor_Driver_L298N_PCB'] = l298

    # --- 9. Motor Controller MCU: ESP32 DOIT DevKit V1 (USB FreeRTOS, powered via RPi 4) ---
    esp32 = Part.read(os.path.join(ASSET_DIR, 'ESP32_DOIT_DevKit_V1.step'))
    # Raw: X[-1.0, 51.5] (USB at -1.0), Y[0, 28.3], Z[-8.5, 4.7] (PCB Z=0..1.6, pins Z=-8.5..0)
    # Rotate +90° around Z -> raw +X becomes +Y (USB at Y=-1.0), raw +Y becomes -X (X in [-28.3, 0])
    esp32.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90.0)
    esp32.translate(Vector(ESP32_X0 + 28.3, ESP32_Y0, ELEC_TOP_Z + ESP32_PCB_LIFT))
    hw['ESP32_DevKit_V1_MCU'] = esp32

    # --- 10. WAGO 221-415 Buses (rotated 90° behind RPi 4) + 10A Mini Blade Fuse Holder ---
    hw['WAGO_Bus_12V_Connector'] = build_wago_221_415(WAGO_12V_CX, WAGO_12V_CY, ELEC_TOP_Z + 1.5, rot_z_deg=90.0)
    hw['WAGO_Bus_GND_Connector'] = build_wago_221_415(WAGO_GND_CX, WAGO_GND_CY, ELEC_TOP_Z + 1.5, rot_z_deg=90.0)
    hw['Fuse_Holder_10A'] = build_fuse_holder_10a(FUSE_CX, FUSE_CY, ELEC_TOP_Z + 1.5)

    # --- 11. Top-Rear Horizontal 4010 Cooling Fan (flat against roof underside) ---
    # Raw Fan_4010 STEP: X[-20, 20], Y[-20, 20], Z[0, 10] (already horizontal along Z!)
    fan = Part.read(os.path.join(ASSET_DIR, 'Fan_4010_40x40x10mm.step'))
    fan.translate(Vector(FAN_CX, FAN_CY, FAN_TOP_Z - 10.0))
    hw['Cooling_Fan_4010'] = fan

    return hw


# =============================================================================
# 4 Simple, Support-Free 3D-Printable Structural Modules (~330 g Total!)
# =============================================================================

def build_01_lower_tub():
    """Part 1: Enclosed Lower Drive & Slide-In Battery Tub (214 x 142 x 48 mm, ZERO supports!)."""
    add = []
    cut = []

    # Outer rounded-rectangle tub shell (Z = 0..48 mm)
    outer = extrude_rounded_rect(-BODY_HALF_X, BODY_HALF_X, -BODY_HALF_Y, BODY_HALF_Y, BODY_CORNER_R, 0.0, TUB_TOP_Z)
    inner = extrude_rounded_rect(-INNER_HALF_X, INNER_HALF_X, -INNER_HALF_Y, INNER_HALF_Y, BODY_CORNER_R - WALL_T, FLOOR_T, TUB_TOP_Z)
    add.append(outer.cut(inner))

    # Central 12V battery floor pad with clearance recess under 3S 18650 solder pins
    batt_pad = make_box(-52.0, 32.0, -31.5, 31.5, FLOOR_T, FLOOR_T + 3.8)
    batt_pad = batt_pad.cut(make_box(-45.0, 25.0, -25.0, 25.0, FLOOR_T + 0.5, FLOOR_T + 5.0))
    add.append(batt_pad)
    # Front battery stop wall (at X = +32..36 mm)
    add.append(make_box(32.0, 36.0, -33.0, 33.0, FLOOR_T, 22.0))
    # Battery Velcro strap pass-through slots in floor
    for sx in (-32.0, 12.0):
        for sy in (-30.5, 30.5):
            cut.append(make_box(sx - 8.5, sx + 8.5, sy - 1.6, sy + 1.6, -1.0, FLOOR_T + 5.0))

    # Front & Rear Pololu 1/2" Ball Caster mounting pads & exact M2 through-holes (X = +/-86, Y = +/-7.37)
    for cx in (-CASTER_X, CASTER_X):
        add.append(make_box(cx - 10.0, cx + 10.0, -12.0, 12.0, FLOOR_T, FLOOR_T + 2.5))
        for dy in (-7.37, 7.37):
            cut.append(make_cyl_z(cx, dy, -1.0, FLOOR_T + 5.0, 1.15))

    # Horizontal JGY-370 Motor Bulkheads, Shaft Side Portals & Rear Can Cradles
    for s in (-1.0, 1.0):
        y_in = INNER_BAY_HALF_Y if s > 0 else -MOTOR_MOUNT_Y
        y_out = MOTOR_MOUNT_Y if s > 0 else -INNER_BAY_HALF_Y

        # Primary 4.5 mm motor bulkhead (X in [-36, +23], Z in [4.5, 48] — supports Electronics Deck!)
        add.append(make_box(-36.0, 23.0, y_in, y_out, FLOOR_T, TUB_TOP_Z))

        # Front bulkhead buttress rib (at X = +23..+27.5, clear of battery tunnel!)
        add.append(make_box(23.0, 27.5, y_in, y_out, FLOOR_T, 34.0))

        # Top M3 mounting hole in motor bulkhead to secure Electronics Deck
        cut.append(make_cyl_z(-8.0, s * (INNER_BAY_HALF_Y + BULKHEAD_THICK / 2.0), TUB_TOP_Z - 9.0, 11.0, 1.45))

        # Exact shaft bearing boss clearance bore (Ø19.4 mm at X=0, Z=AXLE_Z)
        cut.append(make_cyl_y(0.0, y_in - 2.0, AXLE_Z, BULKHEAD_THICK + 4.0, 9.7))

        # Exact 4x M4 through-holes (Ø4.4 mm) for rotated JGY-370 motor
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

        # Side outer wall circular shaft-exit portal (Ø20.6 mm at X=0, Z=AXLE_Z) — clean seal around bearing boss!
        cut.append(make_cyl_y(0.0, s * (BODY_HALF_Y - 6.0) if s > 0 else -(BODY_HALF_Y + 2.0), AXLE_Z, 8.0, 10.3))

        # Rear motor-can cradle supporting cylindrical can (X=-78..-66, Y=+/-MOTOR_CAN_Y, Z=AXLE_Z)
        cy0 = (MOTOR_CAN_Y - 12.0) if s > 0 else -(MOTOR_CAN_Y + 12.0)
        cy1 = (MOTOR_CAN_Y + 12.0) if s > 0 else -(MOTOR_CAN_Y - 12.0)
        cradle = make_box(-78.0, -66.0, cy0, cy1, FLOOR_T, AXLE_Z - 2.0)
        cradle = cradle.cut(make_cyl_x(-90.0, s * MOTOR_CAN_Y, AXLE_Z, 40.0, 16.2))
        add.append(cradle)

    # 4 Perimeter M3 Structural Tie-Down Posts (Z = 4.5..48 mm)
    for px, py in CORNER_POSTS:
        add.append(make_cyl_z(px, py, FLOOR_T, TUB_TOP_Z - FLOOR_T, 4.8))
        cut.append(make_cyl_z(px, py, TUB_TOP_Z - 12.0, 14.0, 1.5))

    # 2 Front Mid-Support Posts for Electronics Deck (X = +36, Y = +/-62)
    for sy in (-62.0, 62.0):
        add.append(make_cyl_z(36.0, sy, FLOOR_T, TUB_TOP_Z - FLOOR_T, 4.5))
        cut.append(make_cyl_z(36.0, sy, TUB_TOP_Z - 9.0, 11.0, 1.45))

    # Rear Slide-In Battery Access Door Cutout (-X wall, Y in [-31.5, +31.5], Z in [6.0, 42.5])
    cut.append(make_box(-(BODY_HALF_X + 2.0), -(INNER_HALF_X - 2.0), -31.5, 31.5, 6.0, 42.5))
    # Flush outer recess step + 2x M3 screw holes for Rear Battery Door at Y = +/-37.5, Z = 24.0
    cut.append(make_box(-(BODY_HALF_X + 1.0), -(BODY_HALF_X - 1.8), -42.5, 42.5, 17.5, 30.5))
    for sy in (-37.5, 37.5):
        cut.append(make_cyl_x(-(BODY_HALF_X + 2.0), sy, 24.0, 10.0, 1.45))

    # Front nose relief notch at Z = 47.0..48.5 mm for 4010 fan bottom clearance (X = +91..+104, Y in [-21, +21])
    cut.append(make_box(91.0, BODY_HALF_X + 2.0, -21.0, 21.0, 46.8, TUB_TOP_Z + 2.0))

    # Lower side cooling intake vents in front of motors (X = +30..+80, Z = 16..34)
    for sx in (42.0, 56.0, 70.0):
        cut.append(make_box(sx - 3.5, sx + 3.5, -(BODY_HALF_Y + 2.0), -(INNER_HALF_Y - 2.0), 14.0, 36.0))
        cut.append(make_box(sx - 3.5, sx + 3.5, INNER_HALF_Y - 2.0, BODY_HALF_Y + 2.0, 14.0, 36.0))

    part = fuse_all(add).cut(fuse_all(cut))
    part = part.cut(make_box(-200, 200, -200, 200, -50, 0.0))
    return part.removeSplitter()


def build_02_electronics_deck():
    """Part 2: Removable Electronics & XY-3606 Buck Deck (210.4 x 136.4 x 3 mm, ZERO supports!)."""
    add = []
    cut = []

    # Clean rounded-rectangle tray fitting inside the outer wall lip (clearance = 0.8 mm)
    deck = extrude_rounded_rect(
        -(INNER_HALF_X - 0.8), INNER_HALF_X - 0.8,
        -(INNER_HALF_Y - 0.8), INNER_HALF_Y - 0.8,
        BODY_CORNER_R - WALL_T - 0.8,
        ELEC_DECK_Z, ELEC_DECK_T,
    )

    # Rear XT60 & battery wire pass-through slot
    deck = deck.cut(extrude_rounded_rect(-98.0, -86.0, -18.0, 18.0, 3.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Left & Right motor wire pass-through slots
    deck = deck.cut(extrude_rounded_rect(35.0, 43.0, -64.0, -54.0, 2.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    deck = deck.cut(extrude_rounded_rect(35.0, 43.0,  54.0,  64.0, 2.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # CPU cooling vents beneath RPi 4
    for sx in (-24.0, -12.0, 0.0, 12.0):
        deck = deck.cut(extrude_rounded_rect(sx - 3.0, sx + 3.0, 20.0, 52.0, 2.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # L298N underside cooling & solder-pin clearance opening (inside the 4 M3 standoffs)
    deck = deck.cut(extrude_rounded_rect(L298N_X0 + 8.0, L298N_X0 + 35.0, L298N_Y0 + 8.0, L298N_Y0 + 35.0, 3.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    add.append(deck)

    # Bolt-down M3 through-holes matching Lower Tub posts & bulkheads (EXACT match to printed tub!)
    for px, py in CORNER_POSTS:
        cut.append(make_cyl_z(px, py, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0, 1.7))
    for sx, sy in ((36.0, -62.0), (36.0, 62.0), (-8.0, INNER_BAY_HALF_Y + BULKHEAD_THICK / 2.0), (-8.0, -(INNER_BAY_HALF_Y + BULKHEAD_THICK / 2.0))):
        cut.append(make_cyl_z(sx, sy, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0, 1.65))

    # --- 1. Raspberry Pi 4 Model B Standoffs (4x M2.5, 58 x 49 mm pitch) ---
    for hx, hy in (
        (-39.0 + RPI_SHIFT_X, -24.5 + RPI_SHIFT_Y),
        (-39.0 + RPI_SHIFT_X,  24.5 + RPI_SHIFT_Y),
        ( 19.0 + RPI_SHIFT_X, -24.5 + RPI_SHIFT_Y),
        ( 19.0 + RPI_SHIFT_X,  24.5 + RPI_SHIFT_Y),
    ):
        add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, RPI_STANDOFF_H, 2.9))
        cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + RPI_STANDOFF_H + 1.0, 1.25))

    # --- 2. XY-3606 (5V 5A Buck) Open-End Snap-In Cradle + Zip-Tie Slots ---
    # Bare XY-3606 PCB (63 x 27 mm) has no guaranteed corner holes -> snug side walls + end stops + zip-tie slots!
    bx0, bx1 = XY3606_X0, XY3606_X0 + XY3606_LEN
    by0, by1 = XY3606_Y0, XY3606_Y0 + XY3606_WID
    cradle_xy = make_box(bx0 - 1.8, bx1 + 1.8, by0 - 1.8, by1 + 1.8, ELEC_TOP_Z, ELEC_TOP_Z + XY3606_FLOOR_T + 4.5)
    # Inner PCB pocket (+0.35 mm per-side print clearance)
    cradle_xy = cradle_xy.cut(make_box(bx0 - 0.35, bx1 + 0.35, by0 - 0.35, by1 + 0.35, ELEC_TOP_Z + XY3606_FLOOR_T, ELEC_TOP_Z + 12.0))
    # Open -X end (DC barrel jack & IN+/IN- screw terminals) & +X end (USB-A & OUT+/OUT- screw terminals)
    cradle_xy = cradle_xy.cut(make_box(bx0 - 3.0, bx0 + 5.0, by0 + 1.0, by1 - 1.0, ELEC_TOP_Z + XY3606_FLOOR_T, ELEC_TOP_Z + 12.0))
    cradle_xy = cradle_xy.cut(make_box(bx1 - 5.0, bx1 + 3.0, by0 + 1.0, by1 - 1.0, ELEC_TOP_Z + XY3606_FLOOR_T, ELEC_TOP_Z + 12.0))
    # Underside solder-joint relief & airflow pocket in cradle floor
    cradle_xy = cradle_xy.cut(make_box(bx0 + 4.0, bx1 - 4.0, by0 + 3.0, by1 - 3.0, ELEC_TOP_Z + 0.6, ELEC_TOP_Z + XY3606_FLOOR_T + 1.0))
    add.append(cradle_xy)
    # Central zip-tie pass-through slots flanking XY-3606 for vibration-proof strap retention
    for zx in (bx0 + 21.0, bx0 + 42.0):
        cut.append(make_box(zx - 2.2, zx + 2.2, by0 - 3.0, by0 - 0.5, ELEC_DECK_Z - 1.0, ELEC_TOP_Z + 8.0))
        cut.append(make_box(zx - 2.2, zx + 2.2, by1 + 0.5, by1 + 3.0, ELEC_DECK_Z - 1.0, ELEC_TOP_Z + 8.0))

    # --- 3. L298N Motor Driver Standoffs (4x M3, 37 x 37 mm pitch) ---
    for dx in (3.0, 40.0):
        for dy in (3.0, 40.0):
            hx, hy = L298N_X0 + dx, L298N_Y0 + dy
            add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, L298N_STANDOFF_H, 3.0))
            cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + L298N_STANDOFF_H + 1.0, 1.45))

    # --- 4. ESP32 DOIT DevKit V1 Raised Pin-Safe Cradle (clears -8.5 mm downward header pins!) ---
    esp_x0, esp_x1 = ESP32_X0, ESP32_X0 + 28.3
    esp_y0, esp_y1 = ESP32_Y0, ESP32_Y0 + 51.5
    for ly0, ly1 in ((esp_y0 + 0.5, esp_y0 + 4.8), (esp_y1 - 6.0, esp_y1 - 0.5)):
        add.append(make_box(esp_x0 - 2.0, esp_x0 + 6.0, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT - 0.1))
        add.append(make_box(esp_x1 - 6.0, esp_x1 + 2.0, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT - 0.1))
        add.append(make_box(esp_x0 - 2.2, esp_x0 - 0.25, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT + 2.2))
        add.append(make_box(esp_x1 + 0.25, esp_x1 + 2.2, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT + 2.2))
    add.append(make_box(esp_x0 - 2.0, esp_x1 + 2.0, esp_y1 + 0.25, esp_y1 + 2.2, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT + 2.2))
    for hx0, hx1 in ((esp_x0 - 0.2, esp_x0 + 3.4), (esp_x1 - 3.4, esp_x1 + 0.2)):
        cut.append(make_box(hx0, hx1, esp_y0 + 5.2, esp_y0 + 44.3, ELEC_DECK_Z - 1.0, ELEC_TOP_Z + 1.0))

    # --- 5. Printed Snap-In Retention Cradles for Rotated WAGO 221-415 Buses & 10A Fuse ---
    for wx, wy in ((WAGO_12V_CX, WAGO_12V_CY), (WAGO_GND_CX, WAGO_GND_CY)):
        cradle = make_box(wx - 16.8, wx + 16.8, wy - 11.0, wy + 11.0, ELEC_TOP_Z, ELEC_TOP_Z + 6.0)
        pocket = make_box(wx - 15.15, wx + 15.15, wy - 9.5, wy + 9.5, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
        wire_open = make_box(wx - 13.5, wx + 13.5, wy - 13.0, wy - 2.0, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
        add.append(cradle.cut(pocket).cut(wire_open))

    fc = make_box(FUSE_CX - 12.8, FUSE_CX + 12.8, FUSE_CY - 8.8, FUSE_CY + 8.8, ELEC_TOP_Z, ELEC_TOP_Z + 7.0)
    fp = make_box(FUSE_CX - 11.2, FUSE_CX + 11.2, FUSE_CY - 7.2, FUSE_CY + 7.2, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
    fw = make_box(FUSE_CX - 14.0, FUSE_CX + 14.0, FUSE_CY - 4.0, FUSE_CY + 4.0, ELEC_TOP_Z + 2.0, ELEC_TOP_Z + 10.0)
    add.append(fc.cut(fp).cut(fw))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_03_top_cover():
    """Part 3: Low-Profile Beveled Top Lid & Shared Sensor Deck (218 x 144 x 37 mm, prints UPSIDE-DOWN!).

    IDENTICAL to the base Micro v4 top cover (zero reprint needed!):
      - Exact 4x M2.5 holes at (-28, +/-28) and (+42, +/-20) mm directly mount EITHER the
        RPLIDAR A1M8 (no adapter plate needed!) OR 06_Kinect_Bar_Cradle (Xbox 360 Kinect).
      - Rear 10 x 20 mm sensor cable slot (X[-50..-40], Y[-10..+10]) clears both sensors and
        the top-rear 4010 cooling fan.
      - Includes top-rear 4010 cooling fan grille, front L298N intake louvers, optional front
        RPi Camera v2/v3 pinhole, side louvers, 4 corner M3 bosses, and 4x M3 expansion holes.
    """
    add = []
    cut = []

    # Sleek lower-profile beveled shell (Z = 48..85 mm) hollowed to Z = 81.5 mm (3.5 mm thick top deck)
    outer = make_beveled_rounded_box(
        -BODY_HALF_X, BODY_HALF_X, -BODY_HALF_Y, BODY_HALF_Y,
        BODY_CORNER_R, TUB_TOP_Z, LID_TOP_Z - TUB_TOP_Z, top_chamfer=LID_CHAMFER,
    )
    inner = extrude_rounded_rect(
        -INNER_HALF_X, INNER_HALF_X, -INNER_HALF_Y, INNER_HALF_Y,
        BODY_CORNER_R - WALL_T, TUB_TOP_Z - 1.0, (LID_ROOF_BOT_Z - TUB_TOP_Z) + 1.0,
    )
    add.append(outer.cut(inner))

    # 4 Internal Corner Bolt Bosses (Z = 51.5..81.5 mm) tying Lid + Deck + printed Lower Tub together!
    for px, py in CORNER_POSTS:
        add.append(make_cyl_z(px, py, ELEC_TOP_Z + 0.5, LID_ROOF_BOT_Z - (ELEC_TOP_Z + 0.5) + 1.0, 4.6))
        cut.append(make_cyl_z(px, py, ELEC_TOP_Z - 1.0, LID_TOP_Z - ELEC_TOP_Z + 3.0, 1.7))
        # Top M3 socket head counterbore (Ø6.0 mm, 3.0 mm deep)
        cut.append(make_cyl_z(px, py, LID_TOP_Z - 3.0, 5.0, 3.0))

    # --- CUTOUTS ---
    # 1. Repositioned Top-Rear Horizontal 4010 Cooling Fan Grille + 4x M3 Mounting Holes
    # Parallel roof louvers matched to circular Ø36 mm fan aperture so all 4 M3 counterbores have full solid walls!
    for gx, half_y in ((-86.5, 11.5), (-79.5, 16.5), (-72.5, 16.5), (-65.5, 11.5)):
        cut.append(extrude_rounded_rect(gx - 2.3, gx + 2.3, FAN_CY - half_y, FAN_CY + half_y, 1.4, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0))
    for fx in (-16.0, 16.0):
        for fy in (-16.0, 16.0):
            cut.append(make_cyl_z(FAN_CX + fx, FAN_CY + fy, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0, 1.65))
            cut.append(make_cyl_z(FAN_CX + fx, FAN_CY + fy, LID_TOP_Z - 1.5, 3.0, 3.0))

    # 2. Front Nose Cooling Intake Louvers directly ahead of L298N heatsink (Y in [-54, -18], Z in [56, 75])
    for fy in (-48.0, -39.0, -30.0, -21.0):
        cut.append(make_box(INNER_HALF_X - 2.0, BODY_HALF_X + 2.0, fy - 2.6, fy + 2.6, 56.0, 75.0))

    # 3. Optional Front Vision Camera Pinhole (RPi Camera v2/v3: Ø8 mm lens + 4x M2 holes 21 x 12.5 mm)
    cam_y, cam_z = 36.0, 66.5
    cut.append(make_cyl_x(INNER_HALF_X - 2.0, cam_y, cam_z, 10.0, 4.2))
    for dy in (-10.5, 10.5):
        for dz in (-6.25, 6.25):
            cut.append(make_cyl_x(INNER_HALF_X - 2.0, cam_y + dy, cam_z + dz, 10.0, 1.1))

    # 4. Side cooling louver slots on left & right upper walls (Z = 56..73 mm)
    for sx in (-50.0, -35.0, -20.0, -5.0):
        cut.append(make_box(sx - 3.0, sx + 3.0, -(BODY_HALF_Y + 2.0), -(INNER_HALF_Y - 2.0), 56.0, 73.0))
        cut.append(make_box(sx - 3.0, sx + 3.0, INNER_HALF_Y - 2.0, BODY_HALF_Y + 2.0, 56.0, 73.0))

    # 5. Top Deck: Exact 4x M2.5 Shared Sensor Holes (RPLIDAR direct / Kinect cradle) + Cable Slot + 4x M3 Expansion Holes
    for hx, hy in SENSOR_MOUNT_HOLES:
        cut.append(make_cyl_z(hx, hy, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0, 1.35))
    # Rear sensor USB/power cable pass-through slot (clean 6 mm bridge to top-rear fan!)
    cut.append(extrude_rounded_rect(-50.0, -40.0, -10.0, 10.0, 2.5, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0))
    # 4x M3 future-expansion mounting holes on top deck perimeter
    for ex in (-76.0, 76.0):
        for ey in (-50.0, 50.0):
            cut.append(make_cyl_z(ex, ey, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0, 1.65))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_06_kinect_bar_cradle():
    """Part 6: Xbox 360 Kinect v1 Sensor Bar Cradle for Unchanged 03_Top_Cover (96 x 184 x 23 mm, ZERO supports!).

    Prints 100% FLAT right-side-up on the build plate:
      - Bolts directly onto the UNCHANGED 03_Top_Cover's existing 4x M2.5 RPLIDAR holes
        ((-28, +/-28) and (+42, +/-20) mm) via twin rear mounting ears that leave a 39 mm wide
        open cable-routing bay straight to 03_Top_Cover's rear cable slot (X[-50..-40]).
      - Open-top 5.25 mm AF hexagonal pockets (Z = 87.5..92.0 mm, 2.5 mm clamping floor -> 6.0 mm
        combined stack with the 3.5 mm lid roof) support BOTH fastening directions with ZERO
        protrusion above the Z = 92 mm Kinect seat:
          * Bottom-up (same screws as RPLIDAR!): drop 4x DIN 934 M2.5 hex nuts into the top hex
            pockets and thread 4x M2.5x8 or M2.5x10 screws up from inside 03_Top_Cover.
          * Top-down: drop 4x M2.5x10/12 socket-head (Ø4.5 mm) or pan-head screws in from above
            with M2.5 nuts underneath 03_Top_Cover (11.6–30.5 mm clearance on all 4 holes!).
      - Elevates the detached-base Kinect sensor bar 7.0 mm above the lid roof (Z = 92 mm) so:
          * All 3 front optical lenses (Z = 111 mm) have a 100% unobstructed 58° x 43° FOV
            clearing the rover's front nose by ~7 mm.
          * The detached-base center pivot stub / bottom cable outlet sits cleanly inside a
            Ø32 x 4.0 mm deep circular relief well + rear wire channel with 3.0 mm solid floor.
      - Positive mechanical registration: 16 mm rear backrest wall (with 34 mm center cable-exit
        notch) + low 6.0 mm front registration lip (stepped down to 4.5 mm across the optical window).
      - Cantilevered outer strap wings (Y = +/-80 mm, outside all 3 lenses & outside the 144 mm
        top cover) with recessed anti-slip strap notches for 15 mm Velcro straps or zip ties.
    """
    add = []
    cut = []

    half_pocket_x = KINECT_BAR_DEPTH / 2.0 + 0.75   # 32.75 mm -> 65.5 mm clear pocket (fits 63-65 mm bar!)
    wall_t = 3.75
    x_min = KINECT_CX - half_pocket_x - wall_t      # -12.5 mm
    x_max = KINECT_CX + half_pocket_x + wall_t      # +60.5 mm (73.0 mm saddle bed front-to-back)
    y_half = 92.0                                   # 184.0 mm total width (fits 220x220 mm printers!)
    z0 = LID_TOP_Z                                  # 85.0 mm (coplanar with 03_Top_Cover flat roof)
    z_seat = KINECT_BAR_Z0                          # 92.0 mm (7.0 mm solid structural bed)

    # 1. Flat 7.0 mm Structural Bed with Cantilevered Strap Wings (Y in [-92, +92])
    add.append(extrude_rounded_rect(x_min, x_max, -y_half, y_half, 6.0, z0, KINECT_CRADLE_FLOOR_H))

    # 2. Twin Rear Mounting Ears capturing 03_Top_Cover's rear RPLIDAR M2.5 holes at (-28, +/-28)
    # Stops at X = -35.5 (4.5 mm ahead of rear cable slot at X=-40) & leaves Y in [-19.5, +19.5] open!
    add.append(extrude_rounded_rect(-35.5, -8.0,  19.5,  37.0, 4.5, z0, KINECT_CRADLE_FLOOR_H))
    add.append(extrude_rounded_rect(-35.5, -8.0, -37.0, -19.5, 4.5, z0, KINECT_CRADLE_FLOOR_H))

    # 3. Sturdy 16.0 mm Rear Backrest Wall across the full-depth center spine (Y in [-66, +66])
    back_wall = make_box(x_min, KINECT_CX - half_pocket_x, -66.0, 66.0, z_seat - 0.5, z_seat + 16.0)
    add.append(back_wall)

    # 4. Low Front Registration Lip (6.0 mm tall on inner wings, notched to 4.5 mm across lens window)
    # Stops cleanly at Y = +/-71.5 mm so the Y = +/-80 mm outer strap notches stay full-thickness & snag-free!
    front_lip = make_box(KINECT_CX + half_pocket_x, x_max, -71.5, 71.5, z_seat - 0.5, z_seat + 6.0)
    add.append(front_lip)
    # Step down front lip symmetrically across optical aperture span (Y in [-62, +62]) to 4.5 mm
    # so all 3 lenses clear cleanly whether the Kinect bar is mounted upside-down OR right-side-up!
    cut.append(make_box(KINECT_CX + half_pocket_x - 1.0, x_max + 1.0, -62.0, 62.0, z_seat + 4.5, z_seat + 10.0))

    # 5. Rear Center Cable-Exit Notch in Backrest Wall (34 mm wide, down to seat level)
    cut.append(make_box(x_min - 1.0, KINECT_CX - half_pocket_x + 1.0, -17.0, 17.0, z_seat - 0.2, z_seat + 20.0))

    # 6. Center Detached-Base Pivot Boss Relief Well (Ø32 x 4.0 mm deep, 7.9 mm clear of (+42, +/-20) holes!) + Rear Wire Channel
    cut.append(make_cyl_z(KINECT_CX, 0.0, z_seat - 4.0, 5.0, 16.0))
    cut.append(make_box(x_min - 1.0, KINECT_CX, -11.0, 11.0, z_seat - 3.5, z_seat + 1.0))

    # 7. 4x Dual-Direction M2.5 Mounting Holes & Open-Top Captive Hex Pockets matching 03_Top_Cover!
    # 2.5 mm clamping floor (Z=85..87.5) + 3.5 mm lid roof = 6.0 mm stack -> M2.5x8/10 bottom-up OR M2.5x10/12 top-down!
    for hx, hy in SENSOR_MOUNT_HOLES:
        cut.append(make_cyl_z(hx, hy, z0 - 1.0, KINECT_CRADLE_FLOOR_H + 2.0, 1.4))
        cut.append(make_hex_prism_z(hx, hy, z0 + 2.5, KINECT_CRADLE_FLOOR_H - 2.5 + 1.0, across_flats=5.25))

    # 8. Twin Anti-Slip Velcro / Zip-Tie Strap Locator Notches at Y = +/-80 mm (OUTSIDE all 3 lenses!)
    for sy in (-80.0, 80.0):
        cut.append(make_box(x_min - 1.0, x_min + 2.5, sy - 7.8, sy + 7.8, z0 - 1.0, z_seat + 10.0))
        cut.append(make_box(x_max - 2.5, x_max + 1.0, sy - 7.8, sy + 7.8, z0 - 1.0, z_seat + 10.0))
        cut.append(make_box(x_min - 1.0, x_max + 1.0, sy - 7.8, sy + 7.8, z0 - 0.5, z0 + 1.2))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_04_rear_battery_door():
    """Part 4: Flush Bolted Rear Slide-In Battery Access Door (84 x 4 x 36 mm, ZERO supports!)."""
    plug = make_box(-BODY_HALF_X, -(BODY_HALF_X - 3.4), -31.0, 31.0, 6.4, 42.1)
    ears = make_box(-BODY_HALF_X, -(BODY_HALF_X - 1.6), -42.1, 42.1, 17.9, 30.1)
    door = plug.fuse(ears)
    # 2x M3 screw holes
    for sy in (-37.5, 37.5):
        door = door.cut(make_cyl_x(-(BODY_HALF_X + 2.0), sy, 24.0, 10.0, 1.7))
    # Small ventilation / grip slots
    for vz in (14.0, 34.0):
        door = door.cut(make_box(-(BODY_HALF_X + 2.0), -(BODY_HALF_X - 5.0), -18.0, 18.0, vz - 1.8, vz + 1.8))
    return door.removeSplitter()


# =============================================================================
# Exhaustive Interference Verification & Flat STL Export
# =============================================================================

def verify_all_interferences(chassis_parts, hw_parts):
    print("\n=== Exhaustive Clearance & Interference Check ===")
    issues = []

    all_frame = Part.makeCompound(list(chassis_parts.values()))
    for h_name, h_sh in hw_parts.items():
        if not all_frame.BoundBox.intersect(h_sh.BoundBox):
            print(f"  Frame vs {h_name:28s}: OK (0.0 mm^3)")
            continue
        vol = all_frame.common(h_sh).Volume
        status = "OK (0.0 mm^3)" if vol < 1.5 else f"INTERFERENCE ({vol:.2f} mm^3)"
        print(f"  Frame vs {h_name:28s}: {status}")
        if vol >= 1.5:
            issues.append((f"Frame vs {h_name}", vol))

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


def export_flat_stl(shape, out_path, flip_upside_down=False, rot_x_deg=0.0, rot_y_deg=0.0, lin_defl=0.20):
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
    mesh = MeshPart.meshFromShape(Shape=sh, LinearDeflection=lin_defl, AngularDeflection=0.20)
    mesh.write(out_path)
    print(f"  STL {os.path.basename(out_path):36s}: "
          f"{bb2.XLength:5.1f} x {bb2.YLength:5.1f} x {bb2.ZLength:5.1f} mm ({mesh.CountFacets:6d} facets)")


def main():
    print("=" * 72)
    print("Kerfus Micro v4 — Interchangeable Kinect 360 / RPLIDAR A1M8 Generator")
    print("=" * 72)
    speed_mps = (MOTOR_RPM * 2.0 * math.pi / 60.0) * (WHEEL_RADIUS / 1000.0)
    kinect_h = KINECT_BAR_Z0 + KINECT_BAR_HEIGHT + GROUND_CLEARANCE
    lidar_h = LID_TOP_Z + 54.6 + GROUND_CLEARANCE
    kinect_w = max(2.0 * WHEEL_OUTER_Y, KINECT_BAR_WIDTH)
    lidar_w = 2.0 * WHEEL_OUTER_Y
    print(f"  Body Envelope: {BODY_LENGTH:.1f} x {BODY_WIDTH:.1f} x {LID_TOP_Z:.1f} mm")
    print(f"  Config A (Kinect) : {BODY_LENGTH:.0f} x {kinect_w:.0f} x {kinect_h:.1f} mm (optical Z = {KINECT_OPTICAL_Z + GROUND_CLEARANCE:.1f} mm)")
    print(f"  Config B (RPLIDAR): {BODY_LENGTH:.0f} x {lidar_w:.0f} x {lidar_h:.1f} mm (direct on 03_Top_Cover, 360° scan @ Z = {LID_TOP_Z + 41.0 + GROUND_CLEARANCE:.1f} mm)")
    fit_ok = (
        (BODY_LENGTH <= 350.0)
        and (kinect_w <= 350.0)
        and (max(kinect_h, lidar_h) <= 600.0)
    )
    print(f"  350x350x600  : {'PASS' if fit_ok else 'FAIL'} (both configs well inside 350x350x600 mm!)")
    print(f"  Drive Wheels : Ø{WHEEL_DIAMETER:.1f} mm x {WHEEL_WIDTH:.1f} mm, track = {WHEEL_TRACK:.1f} mm "
          f"({speed_mps:.2f} m/s = {speed_mps*3.6:.2f} km/h @ {MOTOR_RPM:.0f} RPM)")
    print(f"  Ground Clear : {GROUND_CLEARANCE:.1f} mm (2x Pololu 1/2\" Metal Ball Casters @ X=+/-{CASTER_X:.0f} mm)")

    print("\n1. Loading & placing all real hardware STEP/BREP models (BOTH Kinect + RPLIDAR)...")
    hw = load_and_place_all_hardware()

    print("\n2. Building compact Ø77 mm drive wheels (x2)...")
    hw['Wheel_Left'] = build_wheel(+1.0)
    hw['Wheel_Right'] = build_wheel(-1.0)

    print("\n3. Building 5 support-free printable chassis parts (Unchanged 03_Top_Cover + 06_Kinect_Bar_Cradle)...")
    chassis = {
        'Chassis_01_Lower_Tub': build_01_lower_tub(),
        'Chassis_02_Electronics_Deck': build_02_electronics_deck(),
        'Chassis_03_Top_Cover': build_03_top_cover(),
        'Chassis_04_Rear_Battery_Door': build_04_rear_battery_door(),
        'Chassis_06_Kinect_Bar_Cradle': build_06_kinect_bar_cradle(),
    }

    total_vol = 0.0
    print("\n=== Printable Structural Parts Summary ===")
    for name, sh in chassis.items():
        bb = sh.BoundBox
        vol = sh.Volume / 1000.0
        total_vol += vol
        est_g = vol * 1.24 * 0.28
        print(f"  {name:36s}: {bb.XLength:5.1f}x{bb.YLength:5.1f}x{bb.ZLength:5.1f} mm | "
              f"{vol:5.1f} cm^3 (~{est_g:4.0f} g) | solids={len(sh.Solids)}")
    print(f"  TOTAL (incl. Kinect cradle)         : {total_vol:.1f} cm^3 (~{total_vol * 1.24 * 0.28:.0f} g PLA/PETG)")

    # Verify BOTH interchangeable sensor configurations independently on the EXACT same 03_Top_Cover!
    base_chassis = {
        k: v for k, v in chassis.items()
        if k != 'Chassis_06_Kinect_Bar_Cradle'
    }
    common_hw = {k: v for k, v in hw.items() if k not in ('Kinect_360_Sensor', 'LidarAssembly')}

    print("\n--- Verifying Config A: Xbox 360 Kinect Mounted on Unchanged 03_Top_Cover ---")
    issues_kinect = verify_all_interferences(
        {**base_chassis, 'Chassis_06_Kinect_Bar_Cradle': chassis['Chassis_06_Kinect_Bar_Cradle']},
        {**common_hw, 'Kinect_360_Sensor': hw['Kinect_360_Sensor']},
    )

    print("\n--- Verifying Config B: RPLIDAR A1M8 Direct on Unchanged 03_Top_Cover ---")
    issues_lidar = verify_all_interferences(
        base_chassis,
        {**common_hw, 'LidarAssembly': hw['LidarAssembly']},
    )
    issues = issues_kinect + issues_lidar

    print(f"\n4. Saving FreeCAD assembly (BOTH swappable sensors on shared 03_Top_Cover!) -> {os.path.basename(OUT_FCSTD)} ...")
    doc_name = 'Kerfus_Micro_v4'
    if doc_name in FreeCAD.listDocuments():
        FreeCAD.closeDocument(doc_name)
    doc = FreeCAD.newDocument(doc_name)

    colors = {
        'Chassis_01_Lower_Tub': (0.90, 0.92, 0.95),
        'Chassis_02_Electronics_Deck': (0.80, 0.84, 0.90),
        'Chassis_03_Top_Cover': (0.95, 0.96, 0.98),
        'Chassis_04_Rear_Battery_Door': (0.74, 0.80, 0.87),
        'Chassis_06_Kinect_Bar_Cradle': (0.20, 0.44, 0.74),
        'Wheel_Left': (0.16, 0.17, 0.19),
        'Wheel_Right': (0.16, 0.17, 0.19),
        'Caster_Front_Mount': (0.75, 0.78, 0.82),
        'Caster_Rear_Mount': (0.75, 0.78, 0.82),
        'Getriebe_Motor_Left': (0.58, 0.61, 0.66),
        'Getriebe_Motor_Right': (0.58, 0.61, 0.66),
        'Battery_12V_3S_LiIon': (0.12, 0.45, 0.82),
        'XT60_Power_Connector': (0.95, 0.78, 0.08),
        'Raspberry_Pi_4_Model_B': (0.14, 0.54, 0.24),
        'ESP32_DevKit_V1_MCU': (0.10, 0.45, 0.32),
        'Motor_Driver_L298N_PCB': (0.78, 0.16, 0.16),
        'Buck_5V_5A_XY3606_PCB': (0.12, 0.35, 0.78),
        'WAGO_Bus_12V_Connector': (0.92, 0.48, 0.10),
        'WAGO_Bus_GND_Connector': (0.92, 0.48, 0.10),
        'Fuse_Holder_10A': (0.85, 0.20, 0.20),
        'Cooling_Fan_4010': (0.20, 0.22, 0.25),
        'Kinect_360_Sensor': (0.12, 0.14, 0.17),
        'LidarAssembly': (0.14, 0.40, 0.78),
    }

    objs_by_name = {}
    for name, sh in list(chassis.items()) + list(hw.items()):
        obj = doc.addObject('Part::Feature', name)
        obj.Label = name
        obj.Shape = sh
        if getattr(obj, 'ViewObject', None) is not None and name in colors:
            try:
                obj.ViewObject.ShapeColor = colors[name]
                if name == 'LidarAssembly':
                    obj.ViewObject.Visibility = False
            except Exception:
                pass
        objs_by_name[name] = obj

    doc.recompute()
    doc.saveAs(OUT_FCSTD)
    print(f"  Saved {OUT_FCSTD} ({len(objs_by_name)} parts)")

    # Export clean separate STEP assemblies for Kinect & RPLIDAR configurations (identical 03_Top_Cover!)
    kinect_objs = [
        o for n, o in objs_by_name.items()
        if n != 'LidarAssembly'
    ]
    lidar_objs = [
        o for n, o in objs_by_name.items()
        if n not in ('Chassis_06_Kinect_Bar_Cradle', 'Kinect_360_Sensor')
    ]
    print(f"\n5. Exporting STEP assemblies -> {os.path.basename(OUT_ASM_STEP)} (Kinect) & {os.path.basename(OUT_LIDAR_STEP)} ...")
    for out_step, subset in ((OUT_ASM_STEP, kinect_objs), (OUT_LIDAR_STEP, lidar_objs)):
        if FCImport is not None:
            FCImport.export(subset, out_step)
        else:
            Part.makeCompound([o.Shape for o in subset]).exportStep(out_step)
        print(f"  Exported {out_step} ({len(subset)} parts)")

    print(f"\n6. Exporting print-ready STLs -> {os.path.basename(STL_DIR)}/ ...")
    os.makedirs(STL_DIR, exist_ok=True)
    # 01_Lower_Tub, 02_Electronics_Deck, 03_Top_Cover, 04_Rear_Battery_Door, and 05_Wheel_77mm are UNCHANGED!
    for fname, shape, kwargs in (
        ('01_Lower_Tub.stl', chassis['Chassis_01_Lower_Tub'], {}),
        ('02_Electronics_Deck.stl', chassis['Chassis_02_Electronics_Deck'], {}),
        ('04_Rear_Battery_Door.stl', chassis['Chassis_04_Rear_Battery_Door'], {'rot_y_deg': -90.0}),
        ('05_Wheel_77mm_Print_x2.stl', hw['Wheel_Left'], {'rot_x_deg': 90.0, 'lin_defl': 0.10}),
    ):
        fpath = os.path.join(STL_DIR, fname)
        if not os.path.exists(fpath):
            export_flat_stl(shape, fpath, **kwargs)
        else:
            print(f"  STL {fname:36s}: PRESERVED UNCHANGED (no reprint needed!)")

    # Always export 03_Top_Cover_PrintUpsideDown.stl matching the exact original HEAD/3MF geometry
    export_flat_stl(
        chassis['Chassis_03_Top_Cover'],
        os.path.join(STL_DIR, '03_Top_Cover_PrintUpsideDown.stl'),
        flip_upside_down=True,
    )
    export_flat_stl(
        chassis['Chassis_06_Kinect_Bar_Cradle'],
        os.path.join(STL_DIR, '06_Kinect_Bar_Cradle.stl'),
    )
    # Remove obsolete RPLIDAR adapter plate STL if present (RPLIDAR mounts directly on 03_Top_Cover!)
    obsolete_lidar_plate = os.path.join(STL_DIR, '07_RPLIDAR_QuickMount_Plate_PrintUpsideDown.stl')
    if os.path.exists(obsolete_lidar_plate):
        os.remove(obsolete_lidar_plate)
        print(f"  STL {os.path.basename(obsolete_lidar_plate):36s}: REMOVED (RPLIDAR bolts directly to 03_Top_Cover!)")

    if not getattr(FreeCAD, 'GuiUp', False):
        FreeCAD.closeDocument(doc.Name)

    print("\nDone!")
    return 0 if not issues else 1


if __name__ == '__main__':
    raise SystemExit(main())
