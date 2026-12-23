#!/usr/bin/env python3
"""FreeCAD (.FCStd) and STEP (.step/.stp) assembly importer for Kerfus.

How this script works:
  1. Loads 3D parts and their hierarchical placements from a FreeCAD assembly
     (.FCStd), a STEP assembly (.step/.stp), or a folder of CAD files.
  2. Auto-detects CAD units (millimeters vs. meters) from the overall assembly
     bounding box and scales everything into ROS meters.
  3. Classifies each sub-part by label into chassis, wheel, lidar, helper_plate
     (skipped template), or extra visual sub-part.
  4. Measures exact chassis dimensions, wheel radius/width/track separation,
     ground clearance, and LiDAR optical scan plane position, and exports
     tessellated STL meshes to ``meshes/`` and ``meshes/parts/``.
  5. Generates ``urdf/cad_geometry.xacro`` and ``config/cad_metadata.yaml``,
     synchronizes the Nav2 costmap footprint in ``config/nav2_params.yaml``,
     and mirrors the outputs into the installed ROS 2 share directory so
     changes take effect immediately without running ``colcon build``.

CLI arguments:
  cad_path          Path to .FCStd file, .step/.stp file, or CAD directory.
  --pkg-root        Override the kerfus_nav package root directory.
  --scale           Override unit scale factor (default: auto mm -> m).
  --no-nav2-update  Skip updating the footprint polygon in nav2_params.yaml.

Usage:
  ros2 run kerfus_nav import_cad /path/to/Kerfus_corpus.FCStd
  ros2 run kerfus_nav import_cad /path/to/kerfus_assembly.step
  ros2 run kerfus_nav import_cad /path/to/step_folder/
"""

import argparse
import glob
import math
import os
import re
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile

# System FreeCAD Python bindings live outside standard ROS/venv site-packages.
for _fc_path in (
    '/usr/lib/freecad/lib',
    '/usr/lib/freecad-python3/lib',
    '/usr/share/freecad/lib',
):
    if os.path.isdir(_fc_path) and _fc_path not in sys.path:
        sys.path.append(_fc_path)

import FreeCAD
import MeshPart
import Part
import yaml

# Some headless FreeCAD builds omit the STEP `Import` module; load_step_assembly
# falls back to Part.Shape.read() when FCImport is None.
try:
    import Import as FCImport
except ImportError:
    FCImport = None


# --- FreeCAD Object Filtering ---

# Non-solid helper objects and intermediate PartDesign features to ignore during
# tree traversal (final PartDesign geometry is already baked into its Body).
SKIP_TYPES = {
    'App::Origin',
    'App::Line',
    'App::Plane',
    'App::Point',
    'Sketcher::SketchObject',
    'PartDesign::Pad',
    'PartDesign::Pocket',
    'PartDesign::Fillet',
    'PartDesign::Chamfer',
    'PartDesign::Revolution',
    'PartDesign::Groove',
    'PartDesign::Mirrored',
    'PartDesign::LinearPattern',
    'PartDesign::PolarPattern',
    'PartDesign::SubShapeBinder',
    'PartDesign::ShapeBinder',
    'PartDesign::DatumPlane',
    'PartDesign::DatumLine',
    'PartDesign::DatumPoint',
    'App::FeaturePython',
    'Assembly::JointGroup',
}


# --- Naming, Role Classification, and Material Helpers ---


def slugify(text: str) -> str:
    """Convert a FreeCAD label into a lowercase alphanumeric_underscore identifier."""
    s = re.sub(r'[^a-zA-Z0-9]+', '_', text.strip().lower()).strip('_')
    return s or 'part'


def classify_role(label: str) -> str:
    """Classify a CAD component into a robot role using its English/Polish label.

    Returns one of: 'wheel', 'kinect_mount', 'lidar_mount', 'kinect', 'lidar',
    'chassis', 'helper_plate', or 'extra'.
    """
    low = label.lower()
    if re.search(r'(wheel|kolo|koło|tire|tyre)', low):
        return 'wheel'
    if re.search(r'(kinect.*(cradle|mount|plate|bracket|adapter)|(cradle|mount|plate|bracket|adapter).*kinect)', low):
        return 'kinect_mount'
    if re.search(r'((lidar|rplidar).*(quickmount|cradle|mount|plate|bracket|adapter)|(quickmount|cradle|mount|plate|bracket|adapter).*(lidar|rplidar))', low):
        return 'lidar_mount'
    if re.search(r'(cradle|bracket|adapter)', low):
        return 'extra'
    if re.search(r'(^body$|corpus|chassis|main_frame|base_plate|podwozie|rama)', low):
        return 'chassis'
    if re.search(r'(kinect|rgbd|depth_cam|xbox.*cam)', low):
        return 'kinect'
    if re.search(r'(lidar|rplidar|laser|hokuyo|ydlidar|scanner)', low):
        return 'lidar'
    if re.search(r'(motor_plate)', low):
        return 'helper_plate'
    return 'extra'


def guess_material(label: str) -> tuple:
    """Guess a visual color pair ``(urdf_material_name, gazebo_material_name)`` from a part label."""
    low = label.lower()
    if re.search(r'(cradle|plate|bracket|mount|connector)', low):
        return 'kerfus_silver', 'Gazebo/Grey'
    if re.search(r'(kinect|camera|rgbd)', low):
        return 'kerfus_dark', 'Gazebo/DarkGrey'
    if re.search(r'(motor|getriebe|gear|servo)', low):
        return 'kerfus_metal', 'Gazebo/Grey'
    if re.search(r'(screen|display|face|visor)', low):
        return 'kerfus_dark', 'Gazebo/Black'
    if re.search(r'(raspberry|rpi|pcb|board|arduino|esp32)', low):
        return 'kerfus_pcb', 'Gazebo/Green'
    if re.search(r'(lidar|laser)', low):
        return 'kerfus_accent', 'Gazebo/Blue'
    return 'kerfus_white', 'Gazebo/White'


# --- Geometry and Placement Helpers ---


def placement_from_xml(prop_elem) -> FreeCAD.Placement:
    """Parse a FreeCAD Document.xml ``<PropertyPlacement>`` into a ``FreeCAD.Placement``."""
    p = prop_elem.find('PropertyPlacement')
    if p is None:
        return FreeCAD.Placement()
    pos = FreeCAD.Vector(
        float(p.attrib.get('Px', 0.0)),
        float(p.attrib.get('Py', 0.0)),
        float(p.attrib.get('Pz', 0.0)),
    )
    rot = FreeCAD.Rotation(
        float(p.attrib.get('Q0', 0.0)),
        float(p.attrib.get('Q1', 0.0)),
        float(p.attrib.get('Q2', 0.0)),
        float(p.attrib.get('Q3', 1.0)),
    )
    return FreeCAD.Placement(pos, rot)


def bbox_signature(shape: Part.Shape, tol: float = 0.5) -> tuple:
    """Quantize a shape's bounding box onto a ``tol``-wide grid to deduplicate identical placements."""
    b = shape.BoundBox
    return (
        round(b.XMin / tol),
        round(b.XMax / tol),
        round(b.YMin / tol),
        round(b.YMax / tol),
        round(b.ZMin / tol),
        round(b.ZMax / tol),
    )


# --- CAD Assembly Loaders (.FCStd and .step/.stp) ---


def load_fcstd_assembly(fcstd_path: str) -> list:
    """Extract logical components from a FreeCAD .FCStd assembly (0.21 & 1.0 compatible).

    Reads ``Document.xml`` and embedded ``.brp`` (BREP) files directly from the
    .FCStd zip archive rather than calling ``FreeCAD.openDocument()``, which
    avoids GUI dependencies and version-specific recompute failures across
    FreeCAD 0.21 and 1.0 assemblies.

    Returns list of dicts: ``[{'name': str, 'label': str, 'shape': Part.Shape}, ...]``
    with shapes already placed in the assembly root coordinate frame.
    """
    components = []
    with zipfile.ZipFile(fcstd_path, 'r') as z:
        brp_files = set(z.namelist())
        root = ET.fromstring(z.read('Document.xml'))

        # First pass: read every document object's type, label, group children,
        # placement, BREP filename, and App::Link target from Document.xml.
        types = {
            o.attrib['name']: o.attrib['type']
            for o in root.findall('.//Objects/Object')
        }
        objs = {}
        for obj in root.findall('.//ObjectData/Object'):
            name = obj.attrib['name']
            info = {
                'name': name,
                'type': types.get(name, ''),
                'label': name,
                'group': [],
                'placement': FreeCAD.Placement(),
                'shape_file': None,
                'linked_object': None,
            }
            for prop in obj.findall('./Properties/Property'):
                pn = prop.attrib.get('name')
                if pn == 'Label':
                    s = prop.find('String')
                    if s is not None and s.attrib.get('value'):
                        info['label'] = s.attrib['value']
                elif pn == 'Group':
                    lst = prop.find('LinkList')
                    if lst is not None:
                        info['group'] = [l.attrib['value'] for l in lst.findall('Link')]
                elif pn == 'Placement':
                    info['placement'] = placement_from_xml(prop)
                elif pn == 'Shape':
                    part = prop.find('Part')
                    if part is not None:
                        info['shape_file'] = part.attrib.get('file')
                elif pn == 'LinkedObject':
                    lnk = prop.find('Link')
                    if lnk is not None and lnk.attrib.get('value'):
                        info['linked_object'] = lnk.attrib['value']
            objs[name] = info

        with tempfile.TemporaryDirectory() as tmpdir:
            shape_cache = {}

            def read_brp(brp_name: str):
                """Load and cache a BREP shape from the archive, returning a fresh copy."""
                if brp_name not in brp_files:
                    return None
                if brp_name in shape_cache:
                    return shape_cache[brp_name].copy()
                out = os.path.join(tmpdir, brp_name)
                with open(out, 'wb') as f:
                    f.write(z.read(brp_name))
                sh = Part.Shape()
                sh.read(out)
                if sh.isNull():
                    return None
                shape_cache[brp_name] = sh
                return sh.copy()

            def collect_shapes(obj_name: str, ancestor_pl: FreeCAD.Placement) -> list:
                """Recursively collect BREP shapes under ``obj_name`` in assembly root frame."""
                o = objs.get(obj_name)
                if not o or o['type'] in SKIP_TYPES:
                    return []

                # App::Link points to another object with its own placement
                if o['type'] == 'App::Link' and o['linked_object']:
                    return collect_shapes(
                        o['linked_object'], ancestor_pl.multiply(o['placement'])
                    )

                # Leaf solid (PartDesign::Body or Part::Feature):
                # In FreeCAD .FCStd, the leaf's own Placement is already baked into its .brp shape;
                # only ancestor container placements (App::Part / Assembly) must be applied.
                if o['shape_file'] and (
                    o['type'] == 'PartDesign::Body' or not o['group']
                ):
                    sh = read_brp(o['shape_file'])
                    if sh is None:
                        return []
                    if not ancestor_pl.isIdentity():
                        sh.transformShape(ancestor_pl.toMatrix(), True)
                    return [sh]

                # Container (App::Part, Assembly::AssemblyObject, App::DocumentObjectGroup)
                next_pl = ancestor_pl.multiply(o['placement'])
                gathered = []
                for child_name in o['group']:
                    gathered.extend(collect_shapes(child_name, next_pl))
                return gathered

            # Determine logical component roots:
            # 1) All direct children of any Assembly::AssemblyObject (primary assembly)
            # 2) Any top-level App::Part, PartDesign::Body, Part::Feature, App::Link outside assemblies
            children_set = {c for o in objs.values() for c in o['group']}
            ordered_roots = []

            for obj in root.findall('.//Objects/Object'):
                n = obj.attrib['name']
                o = objs.get(n)
                if not o:
                    continue
                if o['type'] == 'Assembly::AssemblyObject':
                    asm_pl = o['placement']
                    for c in o['group']:
                        co = objs.get(c)
                        if co and co['type'] not in SKIP_TYPES:
                            ordered_roots.append((c, asm_pl))

            for obj in root.findall('.//Objects/Object'):
                n = obj.attrib['name']
                o = objs.get(n)
                if not o or n in children_set:
                    continue
                if o['type'] in SKIP_TYPES or o['type'] == 'Assembly::AssemblyObject':
                    continue
                ordered_roots.append((n, FreeCAD.Placement()))

            # Deduplicate components that occupy the exact same bounding box
            # (e.g., an original body referenced again by a link at the same pose).
            seen_sigs = set()
            for comp_name, parent_pl in ordered_roots:
                o = objs[comp_name]
                shapes = collect_shapes(comp_name, parent_pl)
                if not shapes:
                    continue
                comp_shape = shapes[0] if len(shapes) == 1 else Part.makeCompound(shapes)
                if comp_shape.isNull() or comp_shape.BoundBox.DiagonalLength < 1e-3:
                    continue
                sig = bbox_signature(comp_shape)
                if sig in seen_sigs:
                    continue
                seen_sigs.add(sig)
                components.append({
                    'name': comp_name,
                    'label': o['label'],
                    'shape': comp_shape,
                })

    return components


def load_step_assembly(step_path: str) -> list:
    """Extract named components from a .step/.stp assembly using FreeCAD's STEP importer.

    Uses ``FCImport.insert`` when available to preserve sub-part labels and
    transforms; falls back to reading the entire file as a single ``Part.Shape``
    if the importer is unavailable or finds no named sub-parts.
    """
    components = []
    if FCImport is not None:
        doc = FreeCAD.newDocument('step_import_tmp')
        try:
            FCImport.insert(step_path, doc.Name)
            # Collect top-level parts or leaf features with global placement
            children_set = set()
            for o in doc.Objects:
                if hasattr(o, 'Group'):
                    for c in o.Group:
                        children_set.add(c.Name)

            def gather_part_shapes(obj, ancestor_pl: FreeCAD.Placement) -> list:
                """Recursively gather shapes under a STEP document object in global frame."""
                if hasattr(obj, 'Group') and obj.Group:
                    next_pl = ancestor_pl.multiply(obj.Placement)
                    res = []
                    for c in obj.Group:
                        res.extend(gather_part_shapes(c, next_pl))
                    return res
                if hasattr(obj, 'Shape') and obj.Shape and not obj.Shape.isNull():
                    sh = obj.Shape.copy()
                    if not ancestor_pl.isIdentity():
                        sh.transformShape(ancestor_pl.toMatrix(), True)
                    return [sh]
                return []

            # If there is a single top-level assembly container, expand one level into its components
            roots = [
                o for o in doc.Objects
                if o.Name not in children_set and o.TypeId not in SKIP_TYPES
            ]
            if len(roots) == 1 and hasattr(roots[0], 'Group') and len(roots[0].Group) > 1:
                parent_pl = roots[0].Placement
                cand = [(c, parent_pl) for c in roots[0].Group if c.TypeId not in SKIP_TYPES]
            else:
                cand = [(r, FreeCAD.Placement()) for r in roots]

            for obj, ppl in cand:
                shapes = gather_part_shapes(obj, ppl)
                if not shapes:
                    continue
                comp_shape = shapes[0] if len(shapes) == 1 else Part.makeCompound(shapes)
                if comp_shape.isNull() or comp_shape.BoundBox.DiagonalLength < 1e-3:
                    continue
                components.append({
                    'name': obj.Name,
                    'label': obj.Label,
                    'shape': comp_shape,
                })
        finally:
            FreeCAD.closeDocument(doc.Name)

    if not components:
        sh = Part.Shape()
        sh.read(step_path)
        if not sh.isNull():
            label = os.path.splitext(os.path.basename(step_path))[0]
            components.append({'name': slugify(label), 'label': label, 'shape': sh})

    return components


def load_cad_input(input_path: str) -> list:
    """Load components from a single .FCStd/.step/.stp file or all CAD files in a directory."""
    input_path = os.path.abspath(os.path.expanduser(input_path))
    if os.path.isdir(input_path):
        comps = []
        files = sorted(
            glob.glob(os.path.join(input_path, '*.FCStd'))
            + glob.glob(os.path.join(input_path, '*.step'))
            + glob.glob(os.path.join(input_path, '*.stp'))
            + glob.glob(os.path.join(input_path, '*.STEP'))
            + glob.glob(os.path.join(input_path, '*.STP'))
        )
        for fp in files:
            comps.extend(load_cad_input(fp))
        return comps

    ext = os.path.splitext(input_path)[1].lower()
    if ext == '.fcstd':
        return load_fcstd_assembly(input_path)
    if ext in ('.step', '.stp'):
        return load_step_assembly(input_path)
    raise ValueError(f'Unsupported CAD file format: {input_path} (expected .FCStd, .step, .stp, or directory)')


# --- Mesh Tessellation and STL Export ---


def shape_to_scaled_mesh(shape: Part.Shape, scale: float, linear_deflection_m: float = 0.002):
    """Tessellate a BREP in native units (avoiding NURBS scaling bloat) then scale the triangle mesh.

    ``linear_deflection_m`` is specified in meters and converted to native CAD
    units so mesh detail stays consistent regardless of whether the CAD file is
    in millimeters or meters.
    """
    deflection_native = max(1e-5, linear_deflection_m / scale)
    mesh = MeshPart.meshFromShape(
        Shape=shape,
        LinearDeflection=deflection_native,
        AngularDeflection=0.3,
    )
    if abs(scale - 1.0) > 1e-9:
        m = FreeCAD.Matrix()
        m.scale(scale, scale, scale)
        mesh.transform(m)
    return mesh


def write_stl(
    shape: Part.Shape,
    out_path: str,
    scale: float = 1.0,
    translate_m: tuple = None,
    linear_deflection: float = 0.002,
):
    """Export a FreeCAD shape as a scaled (and optionally recentered) STL mesh.

    Returns ``(facet_count, mesh_bound_box)`` in output meters.
    """
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    mesh = shape_to_scaled_mesh(shape, scale, linear_deflection)
    if translate_m is not None:
        tm = FreeCAD.Matrix()
        tm.move(FreeCAD.Vector(translate_m[0], translate_m[1], translate_m[2]))
        mesh.transform(tm)
    mesh.write(out_path)
    return mesh.CountFacets, mesh.BoundBox


# --- Package Detection and Nav2 Config Sync ---


def detect_pkg_root() -> str:
    """Locate the ``kerfus_nav`` package root, preferring the editable source tree."""
    # Prefer source directory if running in a symlink-installed workspace so edits persist cleanly
    here = os.path.abspath(__file__)
    # .../ros2_ws/src/kerfus_nav/kerfus_nav/import_cad.py -> .../ros2_ws/src/kerfus_nav
    cand = os.path.dirname(os.path.dirname(here))
    if os.path.isfile(os.path.join(cand, 'package.xml')):
        return cand
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('kerfus_nav')
    except Exception:
        return cand


def update_nav2_footprint(nav2_yaml_path: str, half_x: float, half_y: float):
    """Update rectangular ``footprint:`` entries in ``nav2_params.yaml`` to match CAD extents."""
    if not os.path.isfile(nav2_yaml_path):
        return
    with open(nav2_yaml_path, 'r', encoding='utf-8') as f:
        text = f.read()
    fp_str = (
        f'"[ [{half_x:.3f}, {half_y:.3f}], [{half_x:.3f}, -{half_y:.3f}], '
        f'[-{half_x:.3f}, -{half_y:.3f}], [-{half_x:.3f}, {half_y:.3f}] ]"'
    )
    new_text = re.sub(r'footprint:\s*"\[[^\]]*\](\s*,\s*\[[^\]]*\])*\s*\]?"', f'footprint: {fp_str}', text)
    # Simpler robust regex for single-line footprint
    new_text = re.sub(r'(footprint:\s*)"\[.*\]"', rf'\1{fp_str}', text)
    if new_text != text:
        with open(nav2_yaml_path, 'w', encoding='utf-8') as f:
            f.write(new_text)


# --- Main Assembly Import Pipeline ---


def import_assembly(
    cad_path: str,
    pkg_root: str = None,
    unit_scale: float = None,
    update_nav2: bool = True,
):
    """Import a CAD assembly into ``kerfus_nav`` meshes, URDF xacro, metadata, and Nav2 config.

    Returns the generated metadata dictionary (also written to ``config/cad_metadata.yaml``).
    """
    pkg_root = pkg_root or detect_pkg_root()
    meshes_dir = os.path.join(pkg_root, 'meshes')
    parts_dir = os.path.join(meshes_dir, 'parts')
    urdf_dir = os.path.join(pkg_root, 'urdf')
    config_dir = os.path.join(pkg_root, 'config')
    os.makedirs(parts_dir, exist_ok=True)

    # Remove old generated extra part meshes so stale parts don't linger
    for old_stl in glob.glob(os.path.join(parts_dir, '*.stl')):
        os.remove(old_stl)

    components = load_cad_input(cad_path)
    if not components:
        raise RuntimeError(f'No 3D shapes found in CAD input: {cad_path}')

    # Auto-detect mm vs. meters from overall assembly size: a Kerfus robot is well
    # under 5 m diagonally, so a diagonal > 5.0 means native millimeters (scale 0.001).
    all_shapes = [c['shape'] for c in components]
    overall_bb = Part.makeCompound(all_shapes).BoundBox
    if unit_scale is None:
        unit_scale = 0.001 if overall_bb.DiagonalLength > 5.0 else 1.0

    # Classify components into semantic roles (chassis, wheels, swappable sensors/mounts, extras)
    chassis_comps = []
    wheel_comps = []
    kinect_comps = []
    kinect_mount_comps = []
    lidar_comps = []
    lidar_mount_comps = []
    extra_comps = []
    motor_comps = []

    for c in components:
        c['role'] = classify_role(c['label'])
        if c['role'] == 'helper_plate':
            # Standalone template plate at origin (e.g. Motor_plate) — skip unless no chassis
            continue
        elif c['role'] == 'chassis':
            chassis_comps.append(c)
        elif c['role'] == 'wheel':
            wheel_comps.append(c)
        elif c['role'] == 'kinect':
            kinect_comps.append(c)
        elif c['role'] == 'kinect_mount':
            kinect_mount_comps.append(c)
        elif c['role'] == 'lidar':
            lidar_comps.append(c)
        elif c['role'] == 'lidar_mount':
            lidar_mount_comps.append(c)
        else:
            extra_comps.append(c)
            if re.search(r'(motor|getriebe)', c['label'].lower()):
                motor_comps.append(c)

    # Fallback if a STEP file didn't name the chassis explicitly: use the largest part as chassis
    if not chassis_comps:
        extra_comps.sort(key=lambda c: c['shape'].BoundBox.DiagonalLength, reverse=True)
        chassis_comps.append(extra_comps.pop(0))
        chassis_comps[0]['role'] = 'chassis'

    # 1. Export main chassis mesh & measure exact bounding box
    chassis_compound = (
        chassis_comps[0]['shape']
        if len(chassis_comps) == 1
        else Part.makeCompound([c['shape'] for c in chassis_comps])
    )
    chassis_facets, cbb = write_stl(
        chassis_compound, os.path.join(meshes_dir, 'chassis.stl'), scale=unit_scale
    )
    chassis_length = cbb.XLength
    chassis_width = cbb.YLength
    chassis_height = cbb.ZLength
    chassis_z_min = cbb.ZMin
    chassis_z_max = cbb.ZMax

    # 2. Export wheel mesh & measure exact wheel radius / width / track separation
    # Fallback defaults are used if the CAD assembly contains no wheel parts.
    wheel_radius = 0.022
    wheel_width = 0.020
    wheel_z_in_base = 0.0199
    wheel_separation = chassis_width + wheel_width

    if wheel_comps:
        w0 = wheel_comps[0]['shape']
        w_mesh_tmp = shape_to_scaled_mesh(w0, unit_scale, linear_deflection_m=0.001)
        wbb = w_mesh_tmp.BoundBox
        wheel_radius = max(wbb.XLength, wbb.ZLength) / 2.0
        wheel_width = wbb.YLength
        wheel_z_in_base = (wbb.ZMin + wbb.ZMax) / 2.0

        # Translate wheel mesh to (0, 0, 0) so it spins cleanly around its axle in the wheel link frame
        write_stl(
            w0,
            os.path.join(meshes_dir, 'wheel.stl'),
            scale=unit_scale,
            translate_m=(
                -(wbb.XMin + wbb.XMax) / 2.0,
                -(wbb.YMin + wbb.YMax) / 2.0,
                -(wbb.ZMin + wbb.ZMax) / 2.0,
            ),
            linear_deflection=0.001,
        )

        # Measure left-to-right wheel center distance when 2+ wheels exist; otherwise
        # estimate track width from the outer tips of the drive motor shafts.
        if len(wheel_comps) >= 2:
            ys = sorted(
                ((c['shape'].BoundBox.YMin + c['shape'].BoundBox.YMax) / 2.0) * unit_scale
                for c in wheel_comps
            )
            if abs(ys[-1] - ys[0]) > 0.05:
                wheel_separation = abs(ys[-1] - ys[0])
        elif motor_comps:
            # Infer track width from left/right motor shaft tips - wheel width/2
            max_y = max(abs(c['shape'].BoundBox.YMax) * unit_scale for c in motor_comps)
            min_y = max(abs(c['shape'].BoundBox.YMin) * unit_scale for c in motor_comps)
            outer_shaft = max(max_y, min_y)
            if outer_shaft > chassis_width / 2.0:
                wheel_separation = 2.0 * (outer_shaft - wheel_width / 2.0)

    # Compute ground clearance so bottom of drive wheels touches Z = 0 in base_footprint
    base_z_offset = max(0.002, wheel_radius - wheel_z_in_base)

    # 3. Export primary depth/laser sensor meshes & swappable quick-mount trays
    interchangeable_sensors = bool(kinect_comps and lidar_comps)
    sensor_type = 'kinect' if kinect_comps else 'lidar'
    available_sensors = []
    if kinect_comps:
        available_sensors.append('kinect')
    if lidar_comps:
        available_sensors.append('lidar')
    if not available_sensors:
        available_sensors = ['lidar']

    lidar_x = 0.0
    lidar_y = 0.0
    lidar_z = max(chassis_z_max + 0.035, 0.125)
    if lidar_comps:
        lidar_compound = (
            lidar_comps[0]['shape']
            if len(lidar_comps) == 1
            else Part.makeCompound([c['shape'] for c in lidar_comps])
        )
        l_mesh_tmp = shape_to_scaled_mesh(lidar_compound, unit_scale, linear_deflection_m=0.002)
        lbb = l_mesh_tmp.BoundBox
        lidar_x = (lbb.XMin + lbb.XMax) / 2.0
        lidar_y = (lbb.YMin + lbb.YMax) / 2.0
        # Optical scan beam sits in the upper rotating turret (~75% height of the lidar assembly)
        lidar_z = lbb.ZMin + 0.75 * lbb.ZLength

        # Recenter the LiDAR mesh around its optical scan plane so laser_frame aligns with the beam
        write_stl(
            lidar_compound,
            os.path.join(meshes_dir, 'lidar.stl'),
            scale=unit_scale,
            translate_m=(-lidar_x, -lidar_y, -lidar_z),
            linear_deflection=0.002,
        )

    has_lidar_mount = bool(lidar_mount_comps)
    lidar_mount_stl = os.path.join(meshes_dir, 'lidar_mount.stl')
    if lidar_mount_comps:
        lm_compound = (
            lidar_mount_comps[0]['shape']
            if len(lidar_mount_comps) == 1
            else Part.makeCompound([c['shape'] for c in lidar_mount_comps])
        )
        write_stl(
            lm_compound,
            lidar_mount_stl,
            scale=unit_scale,
            linear_deflection=0.002,
        )
    elif os.path.isfile(lidar_mount_stl):
        os.remove(lidar_mount_stl)

    kinect_x = 0.024
    kinect_y = 0.0
    kinect_z = 0.111
    kinect_lens_x_offset = 0.032
    kinect_length = 0.064
    kinect_width = 0.280
    kinect_height = 0.038
    if kinect_comps:
        kinect_compound = (
            kinect_comps[0]['shape']
            if len(kinect_comps) == 1
            else Part.makeCompound([c['shape'] for c in kinect_comps])
        )
        k_mesh_tmp = shape_to_scaled_mesh(kinect_compound, unit_scale, linear_deflection_m=0.002)
        kbb = k_mesh_tmp.BoundBox
        # Volume-weighted CenterOfMass.z keeps optical Z dead-center on the 38 mm bar
        # regardless of whether the detached-base pivot stub points down or up (upside-down).
        kinect_length = min(kbb.XLength, 0.064)
        kinect_width = kbb.YLength
        kinect_height = min(kbb.ZLength, 0.038)
        kinect_x = kbb.XMax - kinect_length / 2.0
        kinect_y = (kbb.YMin + kbb.YMax) / 2.0
        if kinect_compound.Solids:
            total_v = sum(s.Volume for s in kinect_compound.Solids)
            kinect_z = (
                sum(s.CenterOfMass.z * s.Volume for s in kinect_compound.Solids) / total_v * unit_scale
                if total_v > 0
                else (kbb.ZMin + kbb.ZMax) / 2.0
            )
        else:
            kinect_z = (kbb.ZMin + kbb.ZMax) / 2.0
        kinect_lens_x_offset = max(0.005, kbb.XMax - kinect_x)

        write_stl(
            kinect_compound,
            os.path.join(meshes_dir, 'kinect.stl'),
            scale=unit_scale,
            translate_m=(-kinect_x, -kinect_y, -kinect_z),
            linear_deflection=0.002,
        )
        if not lidar_comps:
            lidar_x = kinect_x + kinect_lens_x_offset
            lidar_y = kinect_y + 0.025
            lidar_z = kinect_z

    has_kinect_mount = bool(kinect_mount_comps)
    kinect_mount_stl = os.path.join(meshes_dir, 'kinect_mount.stl')
    if kinect_mount_comps:
        km_compound = (
            kinect_mount_comps[0]['shape']
            if len(kinect_mount_comps) == 1
            else Part.makeCompound([c['shape'] for c in kinect_mount_comps])
        )
        write_stl(
            km_compound,
            kinect_mount_stl,
            scale=unit_scale,
            linear_deflection=0.002,
        )
    elif os.path.isfile(kinect_mount_stl):
        os.remove(kinect_mount_stl)

    # 4. Export all extra assembly sub-parts (motors, RPi 4, connector plate, upper body, etc.)
    extra_entries = []
    used_slugs = {}
    for c in extra_comps:
        base_slug = slugify(c['label'])
        idx = used_slugs.get(base_slug, 0)
        used_slugs[base_slug] = idx + 1
        slug = base_slug if idx == 0 else f'{base_slug}_{idx}'
        stl_name = f'{slug}.stl'
        facets, bb = write_stl(
            c['shape'],
            os.path.join(parts_dir, stl_name),
            scale=unit_scale,
            linear_deflection=0.0025,
        )
        urdf_mat, gz_mat = guess_material(c['label'])
        extra_entries.append({
            'slug': slug,
            'label': c['label'],
            'mesh': f'package://kerfus_nav/meshes/parts/{stl_name}',
            'facets': facets,
            'urdf_material': urdf_mat,
            'gazebo_material': gz_mat,
            'bbox_m': [round(bb.XMin, 4), round(bb.XMax, 4), round(bb.YMin, 4), round(bb.YMax, 4), round(bb.ZMin, 4), round(bb.ZMax, 4)],
        })

    # Compute per-sensor XY footprints (+1 cm safety margin) for Nav2 costmaps
    def _max_abs_xy(comp_list):
        hx = max((max(abs(c['shape'].BoundBox.XMin), abs(c['shape'].BoundBox.XMax)) * unit_scale for c in comp_list), default=0.0)
        hy = max((max(abs(c['shape'].BoundBox.YMin), abs(c['shape'].BoundBox.YMax)) * unit_scale for c in comp_list), default=0.0)
        return hx, hy

    extra_hx = max((max(abs(e['bbox_m'][0]), abs(e['bbox_m'][1])) for e in extra_entries), default=0.0)
    extra_hy = max((max(abs(e['bbox_m'][2]), abs(e['bbox_m'][3])) for e in extra_entries), default=0.0)
    base_hx = max(chassis_length / 2.0, extra_hx)
    base_hy = max(chassis_width / 2.0, wheel_separation / 2.0 + wheel_width / 2.0, extra_hy)

    kinect_hx, kinect_hy = _max_abs_xy(kinect_comps + kinect_mount_comps)
    lidar_hx, lidar_hy = _max_abs_xy(lidar_comps + lidar_mount_comps)

    kinect_fp_hx = max(base_hx, kinect_hx) + 0.01
    kinect_fp_hy = max(base_hy, kinect_hy) + 0.01
    lidar_fp_hx = max(base_hx, lidar_hx) + 0.01
    lidar_fp_hy = max(base_hy, lidar_hy) + 0.01

    total_half_x = kinect_fp_hx if sensor_type == 'kinect' else lidar_fp_hx
    total_half_y = kinect_fp_hy if sensor_type == 'kinect' else lidar_fp_hy

    # Caster geometry sized safely inside chassis length and 0.5 mm above ground
    caster_radius = min(0.011, max(0.005, min(wheel_radius * 0.36, base_z_offset * 0.5)))
    caster_x_offset = max(0.06, chassis_length * 0.38)
    caster_z_in_base = caster_radius - base_z_offset + 0.0005

    # Collision geometry lifted slightly above floor so chassis never drags in Gazebo.
    # If the frame rises above the LiDAR scan plane (e.g. tall Kerfus body with an open
    # 360° LiDAR waist), split collision into lower-base + upper-body volumes so the
    # simulated Gazebo ray sensor is never occluded by the chassis collision box.
    coll_z_min = max(chassis_z_min + 0.008, 0.008)
    coll_height = max(0.03, chassis_z_max - coll_z_min)
    coll_z_center = coll_z_min + coll_height / 2.0

    if lidar_comps and chassis_z_max > lidar_z + 0.04 and lidar_z - 0.042 > coll_z_min + 0.02:
        low_z_max = lidar_z - 0.042
        low_h = low_z_max - coll_z_min
        low_zc = coll_z_min + low_h / 2.0
        high_z_min = lidar_z + 0.032
        high_h = max(0.02, chassis_z_max - high_z_min)
        high_zc = high_z_min + high_h / 2.0
        coll_radius = min(chassis_length, chassis_width) / 2.0
        chassis_collision_xml = (
            f'    <!-- Lower drive base collision (below 360° LiDAR scan plane) -->\n'
            f'    <collision name="chassis_lower_collision">\n'
            f'      <origin xyz="0.0 0.0 {low_zc:.4f}" rpy="0.0 0.0 0.0"/>\n'
            f'      <geometry>\n'
            f'        <cylinder radius="{coll_radius:.4f}" length="{low_h:.4f}"/>\n'
            f'      </geometry>\n'
            f'    </collision>\n'
            f'    <!-- Upper body & shelves collision (above 360° LiDAR scan plane) -->\n'
            f'    <collision name="chassis_upper_collision">\n'
            f'      <origin xyz="0.0 0.0 {high_zc:.4f}" rpy="0.0 0.0 0.0"/>\n'
            f'      <geometry>\n'
            f'        <cylinder radius="{coll_radius:.4f}" length="{high_h:.4f}"/>\n'
            f'      </geometry>\n'
            f'    </collision>'
        )
    else:
        chassis_collision_xml = (
            f'    <collision name="chassis_collision">\n'
            f'      <origin xyz="0.0 0.0 {coll_z_center:.4f}" rpy="0.0 0.0 0.0"/>\n'
            f'      <geometry>\n'
            f'        <box size="{chassis_length:.4f} {chassis_width:.4f} {coll_height:.4f}"/>\n'
            f'      </geometry>\n'
            f'    </collision>'
        )

    # 5. Write auto-generated urdf/cad_geometry.xacro consumed by urdf/kerfus.urdf.xacro
    extra_visual_blocks = []
    for e in extra_entries:
        extra_visual_blocks.append(
            f'    <!-- Imported assembly part: {e["label"]} ({e["facets"]} facets) -->\n'
            f'    <visual name="{e["slug"]}_visual">\n'
            f'      <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>\n'
            f'      <geometry>\n'
            f'        <mesh filename="{e["mesh"]}" scale="1.0 1.0 1.0"/>\n'
            f'      </geometry>\n'
            f'      <material name="{e["urdf_material"]}"/>\n'
            f'    </visual>'
        )
    extra_visuals_xml = '\n'.join(extra_visual_blocks) if extra_visual_blocks else '    <!-- No extra parts -->'

    cad_xacro = f"""<?xml version="1.0"?>
<!-- Auto-generated by kerfus_nav/import_cad.py from: {os.path.basename(cad_path)} -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:property name="chassis_length" value="{chassis_length:.4f}"/>
  <xacro:property name="chassis_width" value="{chassis_width:.4f}"/>
  <xacro:property name="chassis_height" value="{chassis_height:.4f}"/>
  <xacro:property name="chassis_coll_height" value="{coll_height:.4f}"/>
  <xacro:property name="chassis_coll_z" value="{coll_z_center:.4f}"/>
  <xacro:property name="chassis_mass" value="1.8"/>

  <xacro:property name="wheel_radius" value="{wheel_radius:.4f}"/>
  <xacro:property name="wheel_width" value="{wheel_width:.4f}"/>
  <xacro:property name="wheel_separation" value="{wheel_separation:.4f}"/>
  <xacro:property name="wheel_mass" value="0.15"/>
  <xacro:property name="base_z_offset" value="{base_z_offset:.4f}"/>
  <xacro:property name="wheel_z_in_base" value="{wheel_z_in_base:.4f}"/>

  <xacro:property name="caster_radius" value="{caster_radius:.4f}"/>
  <xacro:property name="caster_x_offset" value="{caster_x_offset:.4f}"/>
  <xacro:property name="caster_z_in_base" value="{caster_z_in_base:.4f}"/>
  <xacro:property name="caster_mass" value="0.05"/>

  <xacro:property name="cad_sensor_type" value="{sensor_type}"/>
  <xacro:property name="has_kinect_mount" value="{'true' if has_kinect_mount else 'false'}"/>
  <xacro:property name="has_lidar_mount" value="{'true' if has_lidar_mount else 'false'}"/>

  <xacro:property name="lidar_x" value="{lidar_x:.4f}"/>
  <xacro:property name="lidar_y" value="{lidar_y:.4f}"/>
  <xacro:property name="lidar_z" value="{lidar_z:.4f}"/>
  <xacro:property name="lidar_mass" value="0.17"/>

  <xacro:property name="kinect_x" value="{kinect_x:.4f}"/>
  <xacro:property name="kinect_y" value="{kinect_y:.4f}"/>
  <xacro:property name="kinect_z" value="{kinect_z:.4f}"/>
  <xacro:property name="kinect_lens_x_offset" value="{kinect_lens_x_offset:.4f}"/>
  <xacro:property name="kinect_length" value="{kinect_length:.4f}"/>
  <xacro:property name="kinect_width" value="{kinect_width:.4f}"/>
  <xacro:property name="kinect_height" value="{kinect_height:.4f}"/>
  <xacro:property name="kinect_mass" value="0.52"/>

  <xacro:macro name="kerfus_chassis_collision">
{chassis_collision_xml}
  </xacro:macro>

  <xacro:macro name="kerfus_cad_extra_visuals">
{extra_visuals_xml}
  </xacro:macro>

</robot>
"""
    with open(os.path.join(urdf_dir, 'cad_geometry.xacro'), 'w', encoding='utf-8') as f:
        f.write(cad_xacro)

    # 6. Write config/cad_metadata.yaml (read by hardware.launch.py & sim.launch.py)
    metadata = {
        'source_cad': os.path.abspath(cad_path),
        'unit_scale_applied': unit_scale,
        'sensor_type': sensor_type,
        'interchangeable_sensors': interchangeable_sensors,
        'available_sensors': available_sensors,
        'chassis': {
            'length_m': round(chassis_length, 4),
            'width_m': round(chassis_width, 4),
            'height_m': round(chassis_height, 4),
            'facets': chassis_facets,
        },
        'wheels': {
            'radius_m': round(wheel_radius, 4),
            'width_m': round(wheel_width, 4),
            'separation_m': round(wheel_separation, 4),
            'axle_z_in_base_m': round(wheel_z_in_base, 4),
        },
        'kinect': {
            'x_m': round(kinect_x, 4),
            'y_m': round(kinect_y, 4),
            'z_m': round(kinect_z, 4),
            'lens_x_offset_m': round(kinect_lens_x_offset, 4),
            'width_m': round(kinect_width, 4),
        },
        'lidar': {
            'x_m': round(lidar_x, 4),
            'y_m': round(lidar_y, 4),
            'z_m': round(lidar_z, 4),
        },
        'nav2_footprint_half_extents_m': [round(total_half_x, 3), round(total_half_y, 3)],
        'nav2_footprints': {
            'kinect': [round(kinect_fp_hx, 3), round(kinect_fp_hy, 3)],
            'lidar': [round(lidar_fp_hx, 3), round(lidar_fp_hy, 3)],
        },
        'extra_parts': extra_entries,
    }
    with open(os.path.join(config_dir, 'cad_metadata.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(metadata, f, sort_keys=False)

    if update_nav2:
        update_nav2_footprint(
            os.path.join(config_dir, 'nav2_params.yaml'),
            total_half_x,
            total_half_y,
        )
        update_nav2_footprint(
            os.path.join(config_dir, 'nav2_params_kinect.yaml'),
            kinect_fp_hx,
            kinect_fp_hy,
        )
        update_nav2_footprint(
            os.path.join(config_dir, 'nav2_params_lidar.yaml'),
            lidar_fp_hx,
            lidar_fp_hy,
        )

    # Mirror newly created meshes/configs into installed share dir (and symlink-install
    # build dir, if present) so new parts work immediately without a manual `colcon build`
    # and stale symlinks never break subsequent `colcon build --symlink-install` runs.
    sync_dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        sync_dirs.append(os.path.realpath(get_package_share_directory('kerfus_nav')))
    except Exception:
        pass

    # Fallback when run outside a sourced ROS 2 shell (e.g. from FreeCAD Python):
    # locate sibling <ros2_ws>/install/kerfus_nav/share/kerfus_nav and <ros2_ws>/build/kerfus_nav.
    pkg_real = os.path.realpath(pkg_root)
    if os.path.basename(os.path.dirname(pkg_real)) == 'src':
        ws_root = os.path.dirname(os.path.dirname(pkg_real))
        for cand_dir in (
            os.path.join(ws_root, 'install', 'kerfus_nav', 'share', 'kerfus_nav'),
            os.path.join(ws_root, 'build', 'kerfus_nav'),
        ):
            if os.path.isdir(cand_dir):
                cand_real = os.path.realpath(cand_dir)
                if cand_real not in sync_dirs:
                    sync_dirs.append(cand_real)

    for target_dir in sync_dirs:
        if target_dir == pkg_real:
            continue
        try:
            target_parts = os.path.join(target_dir, 'meshes', 'parts')
            os.makedirs(target_parts, exist_ok=True)
            # Remove all existing/dangling .stl files or symlinks before mirroring current parts
            for name in os.listdir(target_parts):
                if name.endswith('.stl'):
                    old_p = os.path.join(target_parts, name)
                    if os.path.islink(old_p) or os.path.isfile(old_p):
                        os.unlink(old_p)
            for src_f in glob.glob(os.path.join(parts_dir, '*.stl')):
                dst_f = os.path.join(target_parts, os.path.basename(src_f))
                if os.path.realpath(src_f) != os.path.realpath(dst_f):
                    shutil.copy2(src_f, dst_f)
            for rel in (
                'meshes/chassis.stl',
                'meshes/wheel.stl',
                'meshes/lidar.stl',
                'meshes/lidar_mount.stl',
                'meshes/kinect.stl',
                'meshes/kinect_mount.stl',
                'urdf/cad_geometry.xacro',
                'config/cad_metadata.yaml',
                'config/nav2_params.yaml',
                'config/nav2_params_kinect.yaml',
                'config/nav2_params_lidar.yaml',
            ):
                src_p = os.path.join(pkg_root, rel)
                dst_p = os.path.join(target_dir, rel)
                if os.path.isfile(src_p) and os.path.realpath(src_p) != os.path.realpath(dst_p):
                    os.makedirs(os.path.dirname(dst_p), exist_ok=True)
                    shutil.copy2(src_p, dst_p)
                elif not os.path.isfile(src_p) and (os.path.islink(dst_p) or os.path.isfile(dst_p)):
                    os.unlink(dst_p)
        except Exception:
            pass

    print(f'[import_cad] Imported assembly: {cad_path}')
    print(f'  Sensor : {sensor_type} (interchangeable={interchangeable_sensors}, available={available_sensors})')
    print(f'  Chassis: {chassis_length*1000:.1f} x {chassis_width*1000:.1f} x {chassis_height*1000:.1f} mm ({chassis_facets} facets)')
    print(f'  Wheels : r={wheel_radius*1000:.1f} mm, w={wheel_width*1000:.1f} mm, track={wheel_separation*1000:.1f} mm')
    if kinect_comps:
        print(f'  Kinect : center=({kinect_x*1000:.1f}, {kinect_y*1000:.1f}, {kinect_z*1000:.1f}) mm, width={kinect_width*1000:.1f} mm, footprt=+/-{kinect_fp_hx*1000:.0f}x+/-{kinect_fp_hy*1000:.0f} mm')
    if lidar_comps:
        print(f'  LiDAR  : ({lidar_x*1000:.1f}, {lidar_y*1000:.1f}, {lidar_z*1000:.1f}) mm, footprt=+/-{lidar_fp_hx*1000:.0f}x+/-{lidar_fp_hy*1000:.0f} mm')
    print(f'  Extra assembly parts exported ({len(extra_entries)}):')
    for e in extra_entries:
        print(f'    - {e["label"]} -> {e["mesh"]} ({e["facets"]} facets)')
    return metadata


# --- CLI Entry Point ---


def main():
    """Parse command-line arguments and run the CAD assembly importer."""
    parser = argparse.ArgumentParser(
        description='Import a FreeCAD (.FCStd) or STEP (.step/.stp) assembly into Kerfus ROS 2 / Nav2.'
    )
    parser.add_argument('cad_path', help='Path to .FCStd file, .step/.stp file, or directory of CAD files')
    parser.add_argument('--pkg-root', default=None, help='Override kerfus_nav package root directory')
    parser.add_argument('--scale', type=float, default=None, help='Override unit scale (default: auto mm->m)')
    parser.add_argument('--no-nav2-update', action='store_true', help='Do not update footprint in nav2_params.yaml')
    args = parser.parse_args()
    import_assembly(
        cad_path=args.cad_path,
        pkg_root=args.pkg_root,
        unit_scale=args.scale,
        update_nav2=not args.no_nav2_update,
    )


if __name__ == '__main__':
    main()
