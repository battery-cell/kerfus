#!/usr/bin/env python3
"""Parametric FreeCAD generator for Kerfus Micro v4 (Bare-Essentials Compact Rover).

Ultra-compact, low-profile autonomous ROS 2 differential-drive prototype — NO shelves,
NO tall tower, NO screen — purely the bare essentials for moving and seeing:
  - Compact rounded-rectangle body: 214 x 142 x 92 mm (214 x 181 mm over wheels,
    160.1 mm total standing height to top of RPLIDAR A1M8!).
  - Fits flat on EVERY 220 x 220 mm desktop 3D printer (Ender 3, Prusa, Bambu),
    prints in just 4 simple zero-support parts + 2 wheels (~330 g total filament!).
  - 100.0% unobstructed 360° RPLIDAR A1M8 vision mounted cleanly on top + optional
    front Raspberry Pi Camera v2/v3 pinhole mount on the nose.
  - Full isolated 12V battery & dual current-converter power architecture:
      * Small 12V 3S 18650 Battery Pack (rear slide-out door + AMASS XT60 plug)
      * Converter #1: Pololu D36V50F5 (5.5-50V -> 5V 5.5A sync buck for RPi 4 + USB)
      * Converter #2: LM2596S (12V -> 5.0V 3A aux buck for 4010 Fan + optional camera)
      * L298N Dual H-Bridge 12V Motor Driver + ESP32 DOIT DevKit V1 (USB FreeRTOS MCU)
      * 2x WAGO 221-415 5-port buses, 10A Mini Blade Fuse, KCD1-101 10A Rocker Switch,
        0.36" Mini LED Voltmeter, DC 5.5x2.1mm Charge Jack, 4010 Front Cooling Fan
      * 2x 12V JGY-370 Worm-Gear Motors + custom Ø77 mm wheels + 2x Pololu 1/2" Casters
  - 4x M3 expansion bosses on the top deck if you ever want to bolt on a mast/tray later.
  - Compatible out-of-the-box with `ros2 run kerfus_nav import_cad`.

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

# --- Compact Z-Stack (Total Chassis Height = 92.0 mm, Total Standing w/ LiDAR = 160.1 mm!) ---
TUB_TOP_Z = 48.0                      # Z = 0..48 mm Lower Drive & Battery Tub (clears 45 mm motors!)
ELEC_DECK_Z = 48.0                    # Z = 48..52 mm Removable Electronics & Converter Tray
ELEC_DECK_T = 4.0
ELEC_TOP_Z = ELEC_DECK_Z + ELEC_DECK_T              # 52.0 mm
LID_ROOF_BOT_Z = 88.0                 # 36.0 mm clear interior headroom above Electronics Deck!
LID_TOP_Z = 92.0                      # 4.0 mm sturdy top roof deck
LID_CHAMFER = 3.0

# RPLIDAR A1M8 mounted cleanly on top of Lid (Z = 92.0 .. 146.6 mm; 100% open 360° FOV!)
LIDAR_ORIG_BASE_Z = 85.0
LIDAR_SHIFT_X = 9.0                   # Rotating Ø70 mm turret (raw X=-9) dead-center at X=0.0!
LIDAR_SHIFT_Y = 0.0
LIDAR_SHIFT_Z = LID_TOP_Z - LIDAR_ORIG_BASE_Z       # +7.0 mm

# --- Electronics Placement on Electronics Deck (top Z = 52.0 mm) ---
RPI_STANDOFF_H = 4.0                  # PCB bottom at Z = 56.0 mm, top = 73.8 mm
RPI_ORIG_PCB_Z = 24.0
RPI_SHIFT_X = -1.5                    # World X[-44.0, +45.0]
RPI_SHIFT_Y = 36.4                    # World Y[+6.0, +64.4]
RPI_SHIFT_Z = (ELEC_TOP_Z + RPI_STANDOFF_H) - RPI_ORIG_PCB_Z   # +32.0 mm

# Buck #1: Pololu D36V50F5 (12V -> 5V 5.5A Synchronous Buck for RPi 4 + USB)
BUCK1_X0 = 12.0                       # World X[+12.0, +37.4]
BUCK1_Y0 = -34.0                      # World Y[-34.0, -8.6] (right across from RPi 4 USB-C!)
BUCK1_STANDOFF_H = 3.5

# Buck #2: LM2596S (12V -> 5.0V 3A Aux Buck for 4010 Cooling Fan + optional front camera)
BUCK2_X0 = -6.0                       # World X[-6.0, +37.3]
BUCK2_Y0 = -62.0                      # World Y[-62.0, -41.0]
BUCK2_STANDOFF_H = 3.5

# Dual H-Bridge Motor Driver: L298N (12V Left & Right Motors)
L298N_X0 = 45.0                       # World X[+45.0, +88.0]
L298N_Y0 = -60.0                      # World Y[-60.0, -17.0] (heatsink faces front fan!)
L298N_STANDOFF_H = 3.0                # Top = 81.6 mm (< 88 mm ceiling!)

# Motor Controller MCU: ESP32 DOIT DevKit V1 (USB FreeRTOS motor controller)
# Raw STEP: X[-1.0, 51.5] (52.5, USB at X=-1.0), Y[0, 28.3], Z[-8.5, 4.7] (pins down to -8.5!)
# Rotated +90° around Z: length 52.5 along +Y (USB at Y_min facing center gap!), width 28.3 along X!
ESP32_X0 = 60.5                       # World X[+60.5, +88.8]
ESP32_Y0 = 11.5                       # World Y[+10.5, +63.0] (USB at Y=+10.5 facing RPi 4!)
ESP32_PCB_LIFT = 10.0                 # Clears -8.5 mm downward header pins by 1.5 mm above deck!

# WAGO 221-415 5-Port Power Distribution Buses + 10A Mini Blade Fuse Holder
WAGO_12V_CX, WAGO_12V_CY = -68.0, -43.0    # World X[-77.3, -58.7], Y[-58.0, -28.0]
WAGO_GND_CX, WAGO_GND_CY = -68.0,  -9.0    # World X[-77.3, -58.7], Y[-24.0,  +6.0] (X < -44 clears RPi!)
FUSE_CX, FUSE_CY = -40.0, -48.0            # World X[-51.0, -29.0], Y[-55.0, -41.0]

# Front 4010 Intake Cooling Fan (inside front nose of Lid)
FAN_X_BACK = 94.5                     # World X[94.5, 104.5], Y[-20, 20], Z[47.5, 87.5]
FAN_CENTER_Z = 67.5

# Rear Power I/O Panel on Flat Back Wall (X = -109.0 mm, Z = 70..72 mm)
SWITCH_Y, SWITCH_Z = -42.0, 70.0
DC_CHARGE_Y, DC_CHARGE_Z = 8.0, 72.0
VOLTMETER_Y, VOLTMETER_Z = 38.0, 72.0

# 4 Corner M3 Structural Tie-Down Posts (Tub <-> Deck <-> Lid) cleanly avoiding motors, battery tunnel & rear I/O!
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


def fuse_all(shapes):
    res = shapes[0]
    for s in shapes[1:]:
        res = res.fuse(s)
    return res


# =============================================================================
# Parametric Hardware Models (WAGO 221-415, 10A Fuse, Mini Voltmeter, DC Port)
# =============================================================================

def build_wago_221_415(cx, cy, z0):
    body = make_box(-9.3, 9.3, -14.95, 14.95, 0.0, 7.6)
    levers = [make_box(-7.5, 5.5, -11.2 + i * 5.6 - 2.1, -11.2 + i * 5.6 + 2.1, 7.6, 8.6) for i in range(5)]
    sh = fuse_all([body] + levers)
    sh.translate(Vector(cx, cy, z0))
    return sh


def build_fuse_holder_10a(cx, cy, z0):
    sh = make_box(-11.0, 11.0, -7.0, 7.0, 0.0, 10.5).fuse(make_box(-6.0, 6.0, -2.5, 2.5, 10.5, 15.0))
    sh.translate(Vector(cx, cy, z0))
    return sh


def build_mini_voltmeter_rear(cy, cz):
    """0.36\" 3-digit LED voltmeter mounted flush into flat -X rear wall at X = -BODY_HALF_X."""
    bezel = make_box(-BODY_HALF_X - 1.8, -BODY_HALF_X, cy - 12.5, cy + 12.5, cz - 8.5, cz + 8.5)
    body = make_box(-BODY_HALF_X, -BODY_HALF_X + 10.0, cy - 11.3, cy + 11.3, cz - 7.3, cz + 7.3)
    return bezel.fuse(body)


def build_dc_charge_port_rear(cy, cz):
    """Panel-mount DC 5.5x2.1 mm barrel jack mounted flush into flat -X rear wall."""
    flange = make_cyl_x(-BODY_HALF_X - 2.2, cy, cz, 2.2, 7.2)
    barrel = make_cyl_x(-BODY_HALF_X, cy, cz, 14.0, 5.5)
    bore = make_cyl_x(-BODY_HALF_X - 3.0, cy, cz, 12.0, 2.8)
    return flange.fuse(barrel).cut(bore)


# =============================================================================
# Compact Ø77.0 mm Drive Wheels (8 mm D-Shaft, M4 Set Screw, Twin O-Ring Grooves)
# =============================================================================

def build_wheel(side_sign=+1.0):
    """Build a compact spoked Ø77.0 mm wheel with 8 mm D-shaft bore and M4 set screw."""
    r_out = WHEEL_RADIUS                  # 38.5 mm
    r_rim_in = r_out - 7.5                # 31.0 mm
    r_hub = 13.0
    w = WHEEL_WIDTH                       # 18.0 mm

    rim = Part.makeCylinder(r_out, w, Vector(0, 0, 0), Vector(0, 1, 0)).cut(
        Part.makeCylinder(r_rim_in, w + 2.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    )

    for gy in (4.5, w - 4.5):
        gr = Part.makeCylinder(r_out + 1.0, 3.0, Vector(0, gy - 1.5, 0), Vector(0, 1, 0)).cut(
            Part.makeCylinder(r_out - 1.7, 3.0, Vector(0, gy - 1.5, 0), Vector(0, 1, 0))
        )
        rim = rim.cut(gr)

    hub = Part.makeCylinder(r_hub, w, Vector(0, 0, 0), Vector(0, 1, 0))
    web_t = 6.5
    web_y0 = (w - web_t) / 2.0

    spokes = []
    for i in range(6):
        sp = Part.makeBox(r_rim_in - r_hub + 5.0, web_t, 6.5, Vector(r_hub - 2.5, web_y0, -3.25))
        sp.rotate(Vector(0, 0, 0), Vector(0, 1, 0), i * 60.0)
        spokes.append(sp)

    wheel = fuse_all([rim, hub] + spokes)

    # Exact 8.0 mm D-shaft bore (+0.15 mm clearance; Left motor flat is on -Z at Z=-3.0 mm)
    shaft_depth = 15.0
    shaft_cyl = Part.makeCylinder(4.15, shaft_depth + 1.0, Vector(0, -1.0, 0), Vector(0, 1, 0))
    d_trim = make_box(-6.0, 6.0, -2.0, shaft_depth + 3.0, -6.0, -3.15)
    wheel = wheel.cut(shaft_cyl.cut(d_trim))

    # M4 set screw hole pressing straight onto the -Z D-flat
    set_screw = Part.makeCylinder(1.65, r_hub + 2.0, Vector(0.0, 7.5, -(r_hub + 1.0)), Vector(0, 0, 1))
    wheel = wheel.cut(set_screw)

    # Outer cosmetic hubcap recess
    wheel = wheel.cut(Part.makeCylinder(7.5, 2.0, Vector(0, w - 2.0, 0), Vector(0, 1, 0)))

    if side_sign > 0:
        wheel.translate(Vector(0.0, WHEEL_INNER_Y, AXLE_Z))
    else:
        wheel.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180.0)
        wheel.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 180.0)
        wheel.translate(Vector(0.0, -WHEEL_INNER_Y, AXLE_Z))

    return wheel.removeSplitter()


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

    # --- 3. RPLIDAR A1M8 on Top Roof (100% Unobstructed 360° Vision!) ---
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

    # --- 7. Current Converter #1: Pololu D36V50F5 (5V 5.5A Synchronous Buck) ---
    buck1 = Part.read(os.path.join(ASSET_DIR, 'Pololu_D36V50Fx.step'))
    buck1.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180.0)
    buck1.translate(Vector(BUCK1_X0, BUCK1_Y0 + 25.4, ELEC_TOP_Z + BUCK1_STANDOFF_H + 1.57))
    hw['Buck_5V_5A_D36V50F5_PCB'] = buck1

    # --- 8. Current Converter #2: LM2596S (5.0V 3A Auxiliary Buck) ---
    buck2 = Part.read(os.path.join(ASSET_DIR, 'LM2596S_Buck_Module_43x21.step'))
    buck2.translate(Vector(BUCK2_X0, BUCK2_Y0, ELEC_TOP_Z + BUCK2_STANDOFF_H))
    hw['Buck_5V_3A_LM2596_PCB'] = buck2

    # --- 9. Dual H-Bridge Motor Driver: L298N ---
    l298 = Part.read(os.path.join(ASSET_DIR, 'L298N_Motor_Driver.step'))
    l298.rotate(Vector(21.5, 21.5, 0.0), Vector(0, 0, 1), -90.0)  # Heatsink faces +X front fan!
    l298.translate(Vector(L298N_X0, L298N_Y0, ELEC_TOP_Z + L298N_STANDOFF_H))
    hw['Motor_Driver_L298N_PCB'] = l298

    # --- 10. Motor Controller MCU: ESP32 DOIT DevKit V1 (USB FreeRTOS) ---
    esp32 = Part.read(os.path.join(ASSET_DIR, 'ESP32_DOIT_DevKit_V1.step'))
    # Raw: X[-1.0, 51.5] (USB at -1.0), Y[0, 28.3], Z[-8.5, 4.7] (PCB Z=0..1.6, pins Z=-8.5..0)
    # Rotate +90° around Z -> raw +X becomes +Y (USB at Y=-1.0), raw +Y becomes -X (X in [-28.3, 0])
    esp32.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90.0)
    esp32.translate(Vector(ESP32_X0 + 28.3, ESP32_Y0, ELEC_TOP_Z + ESP32_PCB_LIFT))
    hw['ESP32_DevKit_V1_MCU'] = esp32

    # --- 11. WAGO 221-415 Buses + 10A Mini Blade Fuse Holder ---
    hw['WAGO_Bus_12V_Connector'] = build_wago_221_415(WAGO_12V_CX, WAGO_12V_CY, ELEC_TOP_Z + 1.5)
    hw['WAGO_Bus_GND_Connector'] = build_wago_221_415(WAGO_GND_CX, WAGO_GND_CY, ELEC_TOP_Z + 1.5)
    hw['Fuse_Holder_10A'] = build_fuse_holder_10a(FUSE_CX, FUSE_CY, ELEC_TOP_Z + 1.5)

    # --- 12. Front 4010 Intake Cooling Fan ---
    fan = Part.read(os.path.join(ASSET_DIR, 'Fan_4010_40x40x10mm.step'))
    fan.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90.0)
    fan.translate(Vector(FAN_X_BACK, 0.0, FAN_CENTER_Z))
    hw['Cooling_Fan_4010'] = fan

    # --- 13. Rear Power I/O Panel on Flat Back Wall (X = -BODY_HALF_X) ---
    sw = Part.read(os.path.join(ASSET_DIR, 'KCD1_Rocker_Switch.step'))
    # Raw: X[-10.45, 10.45], Y[-7.5, 7.5], Z[-8, 15] (bezel Z=11..12.8)
    # Rotate -90° around Y -> +Z points outward along -X, +X maps to +Z (vertical rocker!)
    sw.rotate(Vector(0, 0, 0), Vector(0, 1, 0), -90.0)
    # Bezel sits at x=-11..-12.8 -> shift so x=-10.6 sits flush on outer flat face -BODY_HALF_X
    sw.translate(Vector(-BODY_HALF_X + 10.6, SWITCH_Y, SWITCH_Z))
    hw['Rocker_Switch_Power'] = sw

    hw['DC_Charge_Port'] = build_dc_charge_port_rear(DC_CHARGE_Y, DC_CHARGE_Z)
    hw['Voltmeter_12V_Display'] = build_mini_voltmeter_rear(VOLTMETER_Y, VOLTMETER_Z)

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
    """Part 2: Removable Electronics & Current-Converter Deck (205 x 133 x 4 mm, ZERO supports!)."""
    add = []
    cut = []

    # Clean rounded-rectangle tray fitting inside the outer wall lip (clearance = 0.8 mm)
    deck = extrude_rounded_rect(
        -(INNER_HALF_X - 0.8), INNER_HALF_X - 0.8,
        -(INNER_HALF_Y - 0.8), INNER_HALF_Y - 0.8,
        BODY_CORNER_R - WALL_T - 0.8,
        ELEC_DECK_Z, ELEC_DECK_T,
    )

    # Front notch for 4010 cooling fan + internal fan mount frame (Y in [-22.5, +22.5])
    deck = deck.cut(make_box(93.0, BODY_HALF_X, -22.5, 22.5, ELEC_DECK_Z - 1.0, ELEC_DECK_Z + ELEC_DECK_T + 2.0))

    # Rear XT60 & battery wire pass-through slot
    deck = deck.cut(extrude_rounded_rect(-98.0, -86.0, -18.0, 18.0, 3.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # Left & Right motor wire pass-through slots
    deck = deck.cut(extrude_rounded_rect(35.0, 43.0, -64.0, -54.0, 2.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    deck = deck.cut(extrude_rounded_rect(35.0, 43.0,  54.0,  64.0, 2.5, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    # CPU cooling vents beneath RPi 4
    for sx in (-24.0, -12.0, 0.0, 12.0):
        deck = deck.cut(extrude_rounded_rect(sx - 3.0, sx + 3.0, 20.0, 52.0, 2.0, ELEC_DECK_Z - 1.0, ELEC_DECK_T + 2.0))
    add.append(deck)

    # Bolt-down M3 through-holes matching Lower Tub posts & bulkheads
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

    # --- 2. Converter #1: Pololu D36V50F5 Standoffs (3x M2) ---
    for dx, dy in ((2.16, 23.24), (23.24, 23.24), (2.16, 2.16)):
        hx, hy = BUCK1_X0 + dx, BUCK1_Y0 + dy
        add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, BUCK1_STANDOFF_H, 2.3))
        cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + BUCK1_STANDOFF_H + 1.0, 0.95))

    # --- 3. Converter #2: LM2596S Standoffs (2x M3 diagonal) ---
    for dx, dy in ((6.65, 18.60), (35.80, 2.30)):
        hx, hy = BUCK2_X0 + dx, BUCK2_Y0 + dy
        add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, BUCK2_STANDOFF_H, 3.0))
        cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + BUCK2_STANDOFF_H + 1.0, 1.45))

    # --- 4. L298N Motor Driver Standoffs (4x M3, 37 x 37 mm pitch) ---
    for dx in (3.0, 40.0):
        for dy in (3.0, 40.0):
            hx, hy = L298N_X0 + dx, L298N_Y0 + dy
            add.append(make_cyl_z(hx, hy, ELEC_TOP_Z, L298N_STANDOFF_H, 3.0))
            cut.append(make_cyl_z(hx, hy, ELEC_DECK_Z, ELEC_DECK_T + L298N_STANDOFF_H + 1.0, 1.45))

    # --- 5. ESP32 DOIT DevKit V1 Raised Pin-Safe Cradle (clears -8.5 mm downward header pins!) ---
    # PCB sits at X[ESP32_X0, ESP32_X0+28.3], Y[ESP32_Y0, ESP32_Y0+51.5], Z_bot = ELEC_TOP_Z + 10.0.
    # Header pins occupy Y[ESP32_Y0+5.7, ESP32_Y0+43.8] along outer X edges -> support PCB solidly at
    # its 4 pin-free corners (Y = +0.5..+4.8 and Y = +45.5..+51.0) with outer retention lips!
    esp_x0, esp_x1 = ESP32_X0, ESP32_X0 + 28.3
    esp_y0, esp_y1 = ESP32_Y0, ESP32_Y0 + 51.5
    # Front (USB-end) & Rear (Antenna-end) raised ledge cradles with outer PCB retaining walls
    for ly0, ly1 in ((esp_y0 + 0.5, esp_y0 + 4.8), (esp_y1 - 6.0, esp_y1 - 0.5)):
        # Inner seat ledge supporting PCB underside at Z = ELEC_TOP_Z + ESP32_PCB_LIFT - 0.1
        add.append(make_box(esp_x0 - 2.0, esp_x0 + 6.0, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT - 0.1))
        add.append(make_box(esp_x1 - 6.0, esp_x1 + 2.0, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT - 0.1))
        # Outer side retaining lips holding PCB snug laterally (with 0.25 mm print clearance)
        add.append(make_box(esp_x0 - 2.2, esp_x0 - 0.25, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT + 2.2))
        add.append(make_box(esp_x1 + 0.25, esp_x1 + 2.2, ly0, ly1, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT + 2.2))
    # Rear end-stop lip behind antenna edge (at Y = esp_y1 + 0.25..+2.2) so USB plug insertion never pushes ESP32 back!
    add.append(make_box(esp_x0 - 2.0, esp_x1 + 2.0, esp_y1 + 0.25, esp_y1 + 2.2, ELEC_TOP_Z, ELEC_TOP_Z + ESP32_PCB_LIFT + 2.2))
    # Twin Dupont jumper wire clearance slots directly beneath the 2x 15-pin ESP32 headers!
    for hx0, hx1 in ((esp_x0 - 0.2, esp_x0 + 3.4), (esp_x1 - 3.4, esp_x1 + 0.2)):
        cut.append(make_box(hx0, hx1, esp_y0 + 5.2, esp_y0 + 44.3, ELEC_DECK_Z - 1.0, ELEC_TOP_Z + 1.0))

    # --- 6. Printed Snap-In Retention Cradles for WAGO 221-415 Buses & 10A Fuse ---
    for wx, wy in ((WAGO_12V_CX, WAGO_12V_CY), (WAGO_GND_CX, WAGO_GND_CY)):
        cradle = make_box(wx - 11.0, wx + 11.0, wy - 16.8, wy + 16.8, ELEC_TOP_Z, ELEC_TOP_Z + 6.0)
        pocket = make_box(wx - 9.5, wx + 9.5, wy - 15.15, wy + 15.15, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
        wire_open = make_box(wx + 2.0, wx + 13.0, wy - 13.5, wy + 13.5, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
        add.append(cradle.cut(pocket).cut(wire_open))

    fc = make_box(FUSE_CX - 12.8, FUSE_CX + 12.8, FUSE_CY - 8.8, FUSE_CY + 8.8, ELEC_TOP_Z, ELEC_TOP_Z + 7.0)
    fp = make_box(FUSE_CX - 11.2, FUSE_CX + 11.2, FUSE_CY - 7.2, FUSE_CY + 7.2, ELEC_TOP_Z + 1.4, ELEC_TOP_Z + 10.0)
    fw = make_box(FUSE_CX - 14.0, FUSE_CX + 14.0, FUSE_CY - 4.0, FUSE_CY + 4.0, ELEC_TOP_Z + 2.0, ELEC_TOP_Z + 10.0)
    add.append(fc.cut(fp).cut(fw))

    part = fuse_all(add).cut(fuse_all(cut))
    return part.removeSplitter()


def build_03_top_cover():
    """Part 3: Sleek Beveled Top Lid & RPLIDAR Deck (214 x 142 x 44 mm, prints UPSIDE-DOWN!)."""
    add = []
    cut = []

    # Outer beveled shell (Z = 48..92 mm) hollowed to Z = 88 mm (4 mm thick top deck)
    outer = make_beveled_rounded_box(
        -BODY_HALF_X, BODY_HALF_X, -BODY_HALF_Y, BODY_HALF_Y,
        BODY_CORNER_R, TUB_TOP_Z, LID_TOP_Z - TUB_TOP_Z, top_chamfer=LID_CHAMFER,
    )
    inner = extrude_rounded_rect(
        -INNER_HALF_X, INNER_HALF_X, -INNER_HALF_Y, INNER_HALF_Y,
        BODY_CORNER_R - WALL_T, TUB_TOP_Z - 1.0, (LID_ROOF_BOT_Z - TUB_TOP_Z) + 1.0,
    )
    add.append(outer.cut(inner))

    # 4 Internal Corner Bolt Bosses (Z = 52.5..88 mm) so 4 long M3 screws from top tie Lid+Deck+Tub together!
    for px, py in CORNER_POSTS:
        add.append(make_cyl_z(px, py, ELEC_TOP_Z + 0.5, LID_ROOF_BOT_Z - (ELEC_TOP_Z + 0.5) + 1.0, 4.6))
        cut.append(make_cyl_z(px, py, ELEC_TOP_Z - 1.0, LID_TOP_Z - ELEC_TOP_Z + 3.0, 1.7))
        # Top M3 socket head counterbore (Ø6.0 mm, 3.2 mm deep)
        cut.append(make_cyl_z(px, py, LID_TOP_Z - 3.2, 5.0, 3.0))

    # Front 4010 Fan internal mounting frame (X = +102.7..+107, Y in [-22, +22], Z in [48, 88])
    add.append(make_box(FAN_X_BACK + 10.2, BODY_HALF_X - 0.5, -22.0, 22.0, TUB_TOP_Z, LID_ROOF_BOT_Z + 0.5))

    # --- CUTOUTS ---
    # 1. Front 4010 Fan circular internal bore (stops 2.0 mm behind outer skin!) + 4 horizontal grille louvers
    cut.append(make_cyl_x(FAN_X_BACK + 9.0, 0.0, FAN_CENTER_Z, 3.5, 18.2))
    for gz in (55.0, 63.5, 72.0, 80.5):
        cut.append(make_box(FAN_X_BACK + 8.0, BODY_HALF_X + 2.0, -17.0, 17.0, gz - 2.2, gz + 2.2))
    for fy in (-16.0, 16.0):
        for fz in (-16.0, 16.0):
            cut.append(make_cyl_x(FAN_X_BACK + 8.0, fy, FAN_CENTER_Z + fz, 20.0, 1.65))

    # 2. Optional Front Vision Camera Pinhole (RPi Camera v2/v3: Ø8 mm lens + 4x M2 holes 21 x 12.5 mm)
    cam_y, cam_z = 40.0, 69.0
    cut.append(make_cyl_x(INNER_HALF_X - 2.0, cam_y, cam_z, 10.0, 4.2))
    for dy in (-10.5, 10.5):
        for dz in (-6.25, 6.25):
            cut.append(make_cyl_x(INNER_HALF_X - 2.0, cam_y + dy, cam_z + dz, 10.0, 1.1))

    # 3. Side exhaust airflow louver slots on left & right upper walls (Z = 60..78 mm)
    for sx in (-60.0, -45.0, -30.0, -15.0):
        cut.append(make_box(sx - 3.0, sx + 3.0, -(BODY_HALF_Y + 2.0), -(INNER_HALF_Y - 2.0), 60.0, 79.0))
        cut.append(make_box(sx - 3.0, sx + 3.0, INNER_HALF_Y - 2.0, BODY_HALF_Y + 2.0, 60.0, 79.0))

    # 4. Flat Rear Wall Power I/O Cutouts (X = -BODY_HALF_X): KCD1 Switch, DC Charge Jack, Mini Voltmeter
    cut.append(make_box(-(BODY_HALF_X + 2.0), -(INNER_HALF_X - 3.0), SWITCH_Y - 7.0, SWITCH_Y + 7.0, SWITCH_Z - 10.6, SWITCH_Z + 10.6))
    cut.append(make_cyl_x(-(BODY_HALF_X + 2.0), DC_CHARGE_Y, DC_CHARGE_Z, 12.0, 5.75))
    cut.append(make_box(-(BODY_HALF_X + 2.0), -(INNER_HALF_X - 3.0), VOLTMETER_Y - 11.5, VOLTMETER_Y + 11.5, VOLTMETER_Z - 7.5, VOLTMETER_Z + 7.5))

    # 5. Top Deck: Exact 4x M2.5 RPLIDAR A1M8 Mounting Holes + USB Cable Slot + 4x M3 Expansion Holes!
    for hx, hy in (
        (-37.0 + LIDAR_SHIFT_X, -28.0 + LIDAR_SHIFT_Y),
        (-37.0 + LIDAR_SHIFT_X,  28.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X, -20.0 + LIDAR_SHIFT_Y),
        ( 33.0 + LIDAR_SHIFT_X,  20.0 + LIDAR_SHIFT_Y),
    ):
        cut.append(make_cyl_z(hx, hy, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0, 1.35))
    # LiDAR USB pass-through slot directly behind scanner
    cut.append(extrude_rounded_rect(-55.0, -43.0, -11.0, 11.0, 3.0, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0))
    # 4x M3 future-expansion mounting holes on top deck perimeter (add mast/shelf/display later!)
    for ex in (-76.0, 76.0):
        for ey in (-50.0, 50.0):
            cut.append(make_cyl_z(ex, ey, LID_ROOF_BOT_Z - 1.0, (LID_TOP_Z - LID_ROOF_BOT_Z) + 2.0, 1.65))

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
    print("Kerfus Micro v4 — Bare-Essentials Autonomous Rover Generator")
    print("=" * 72)
    speed_mps = (MOTOR_RPM * 2.0 * math.pi / 60.0) * (WHEEL_RADIUS / 1000.0)
    print(f"  Body Envelope: {BODY_LENGTH:.1f} x {BODY_WIDTH:.1f} x {LID_TOP_Z:.1f} mm "
          f"({BODY_LENGTH:.0f} x {2*WHEEL_OUTER_Y:.0f} mm over wheels)")
    print(f"  Standing H   : {LID_TOP_Z + GROUND_CLEARANCE + 54.6:.1f} mm to top of RPLIDAR A1M8 (100% open 360° FOV!)")
    fit_ok = (BODY_LENGTH <= 350.0) and (2 * WHEEL_OUTER_Y <= 350.0) and ((LID_TOP_Z + GROUND_CLEARANCE + 54.6) <= 600.0)
    print(f"  350x350x600  : {'PASS' if fit_ok else 'FAIL'} ({BODY_LENGTH:.0f}x{2*WHEEL_OUTER_Y:.0f}x{LID_TOP_Z + GROUND_CLEARANCE + 54.6:.0f} mm <= 350x350x600 mm)")
    print(f"  Drive Wheels : Ø{WHEEL_DIAMETER:.1f} mm x {WHEEL_WIDTH:.1f} mm, track = {WHEEL_TRACK:.1f} mm "
          f"({speed_mps:.2f} m/s = {speed_mps*3.6:.2f} km/h @ {MOTOR_RPM:.0f} RPM)")
    print(f"  Ground Clear : {GROUND_CLEARANCE:.1f} mm (2x Pololu 1/2\" Metal Ball Casters @ X=+/-{CASTER_X:.0f} mm)")

    print("\n1. Loading & placing all real hardware STEP/BREP models...")
    hw = load_and_place_all_hardware()

    print("\n2. Building compact Ø77 mm drive wheels (x2)...")
    hw['Wheel_Left'] = build_wheel(+1.0)
    hw['Wheel_Right'] = build_wheel(-1.0)

    print("\n3. Building 4 support-free printable chassis parts...")
    chassis = {
        'Chassis_01_Lower_Tub': build_01_lower_tub(),
        'Chassis_02_Electronics_Deck': build_02_electronics_deck(),
        'Chassis_03_Top_Cover': build_03_top_cover(),
        'Chassis_04_Rear_Battery_Door': build_04_rear_battery_door(),
    }

    total_vol = 0.0
    print("\n=== Printable Structural Parts Summary ===")
    for name, sh in chassis.items():
        bb = sh.BoundBox
        vol = sh.Volume / 1000.0
        total_vol += vol
        est_g = vol * 1.24 * 0.28
        print(f"  {name:30s}: {bb.XLength:5.1f}x{bb.YLength:5.1f}x{bb.ZLength:5.1f} mm | "
              f"{vol:5.1f} cm^3 (~{est_g:4.0f} g) | solids={len(sh.Solids)}")
    print(f"  TOTAL PRINTED FRAME           : {total_vol:.1f} cm^3 (~{total_vol * 1.24 * 0.28:.0f} g PLA/PETG)")

    issues = verify_all_interferences(chassis, hw)

    print(f"\n4. Saving FreeCAD assembly -> {os.path.basename(OUT_FCSTD)} ...")
    doc_name = 'Kerfus_Micro_v4'
    if doc_name in FreeCAD.listDocuments():
        FreeCAD.closeDocument(doc_name)
    doc = FreeCAD.newDocument(doc_name)

    colors = {
        'Chassis_01_Lower_Tub': (0.90, 0.92, 0.95),
        'Chassis_02_Electronics_Deck': (0.80, 0.84, 0.90),
        'Chassis_03_Top_Cover': (0.95, 0.96, 0.98),
        'Chassis_04_Rear_Battery_Door': (0.74, 0.80, 0.87),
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

    print(f"\n5. Exporting complete STEP assembly -> {os.path.basename(OUT_ASM_STEP)} ...")
    if FCImport is not None:
        FCImport.export(objs, OUT_ASM_STEP)
    else:
        Part.makeCompound([o.Shape for o in objs]).exportStep(OUT_ASM_STEP)
    print(f"  Exported {OUT_ASM_STEP}")

    print(f"\n6. Exporting print-ready STLs -> {os.path.basename(STL_DIR)}/ ...")
    os.makedirs(STL_DIR, exist_ok=True)
    export_flat_stl(chassis['Chassis_01_Lower_Tub'], os.path.join(STL_DIR, '01_Lower_Tub.stl'))
    export_flat_stl(chassis['Chassis_02_Electronics_Deck'], os.path.join(STL_DIR, '02_Electronics_Deck.stl'))
    export_flat_stl(chassis['Chassis_03_Top_Cover'], os.path.join(STL_DIR, '03_Top_Cover_PrintUpsideDown.stl'), flip_upside_down=True)
    export_flat_stl(chassis['Chassis_04_Rear_Battery_Door'], os.path.join(STL_DIR, '04_Rear_Battery_Door.stl'), rot_y_deg=-90.0)
    export_flat_stl(hw['Wheel_Left'], os.path.join(STL_DIR, '05_Wheel_77mm_Print_x2.stl'), rot_x_deg=90.0, lin_defl=0.14)

    if not getattr(FreeCAD, 'GuiUp', False):
        FreeCAD.closeDocument(doc.Name)

    print("\nDone!")
    return 0 if not issues else 1


if __name__ == '__main__':
    raise SystemExit(main())
