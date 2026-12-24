#!/usr/bin/env python3
"""Gazebo Classic 11 world loader, normalizer, and local model-path resolver.

Why this module exists
----------------------
Worlds downloaded from the internet frequently fail to spawn Kerfus in Gazebo
Classic 11 for four common reasons:

  1. **SDF version > 1.7 or Ignition/Gazebo Sim tags**: Modern worlds (from
     Gazebo Fuel / Ignition / Gazebo Sim) declare ``<sdf version="1.8">`` or
     ``1.9``, use ``<physics type="ignored">``, or include ``gz-sim-*`` /
     ``ignition-gazebo-*`` plugins. Gazebo Classic 11's ``sdformat9`` fails to
     load the world, so ``libgazebo_ros_factory.so`` never advertises
     ``/spawn_entity`` and Kerfus never appears.
  2. **Standalone model SDF or raw 3D mesh**: Users sometimes select a
     ``model.sdf`` (``<model>`` without a ``<world>`` wrapper) or a 3D city
     mesh exported from Blender/OSM2World (``.dae``, ``.stl``, ``.obj``).
  3. **Missing local model/resource paths**: Bundled ``models/`` or ``media/``
     directories next to the selected ``.world`` file are not automatically on
     ``GAZEBO_MODEL_PATH`` / ``GAZEBO_RESOURCE_PATH``.
  4. **Dead Gazebo Classic online model DB**: Worlds referencing
     ``model://sun`` or ``model://ground_plane`` (or missing models) hang for
     minutes trying to reach ``http://models.gazebosim.org`` unless local
     fallbacks are provided and the dead online DB URI is disabled.

``prepare_gazebo_world()`` inspects any selected world/SDF/mesh file before
``gzserver`` starts, discovers all local model/resource directories, supplies
offline fallback ``sun`` and ``ground_plane`` models, and — only when needed —
writes a Gazebo Classic 11 compatible normalized ``.world`` file to a temporary
cache directory with relative file URIs resolved to absolute paths.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import os
import tempfile
from typing import Iterable, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

# Gazebo Classic 11 (sdformat9) supports up to SDF 1.7 and these physics engines.
MAX_CLASSIC_SDF_VERSION = (1, 7)
VALID_CLASSIC_PHYSICS_TYPES = frozenset({'ode', 'bullet', 'simbody', 'dart'})
SUPPORTED_MESH_EXTENSIONS = frozenset({'.dae', '.stl', '.obj'})

_IGNITION_PLUGIN_PREFIXES = (
    'gz-sim-',
    'libgz-sim-',
    'gz-sensors-',
    'libgz-sensors-',
    'ignition-gazebo-',
    'libignition-gazebo-',
    'ignition-sensors-',
    'libignition-sensors-',
)

_DEFAULT_SUN_SDF = """\
<?xml version="1.0"?>
<sdf version="1.6">
  <light name="sun" type="directional">
    <cast_shadows>true</cast_shadows>
    <pose>0 0 10 0 0 0</pose>
    <diffuse>0.85 0.85 0.85 1</diffuse>
    <specular>0.2 0.2 0.2 1</specular>
    <attenuation>
      <range>1000</range>
      <constant>0.9</constant>
      <linear>0.01</linear>
      <quadratic>0.001</quadratic>
    </attenuation>
    <direction>-0.5 0.1 -0.9</direction>
  </light>
</sdf>
"""

_DEFAULT_SUN_CONFIG = """\
<?xml version="1.0"?>
<model>
  <name>sun</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Offline fallback directional sunlight for Kerfus Gazebo Classic.</description>
</model>
"""

_DEFAULT_GROUND_SDF = """\
<?xml version="1.0"?>
<sdf version="1.6">
  <model name="ground_plane">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>1000 1000</size>
          </plane>
        </geometry>
        <surface>
          <friction>
            <ode>
              <mu>100</mu>
              <mu2>50</mu2>
            </ode>
          </friction>
        </surface>
      </collision>
      <visual name="visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>1000 1000</size>
          </plane>
        </geometry>
        <material>
          <ambient>0.35 0.37 0.40 1</ambient>
          <diffuse>0.45 0.47 0.50 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

_DEFAULT_GROUND_CONFIG = """\
<?xml version="1.0"?>
<model>
  <name>ground_plane</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Offline fallback ground plane for Kerfus Gazebo Classic.</description>
</model>
"""

_DEFAULT_PHYSICS_XML = """\
<physics type="ode">
  <max_step_size>0.002</max_step_size>
  <real_time_factor>1.0</real_time_factor>
  <real_time_update_rate>500</real_time_update_rate>
</physics>
"""


@dataclass
class PreparedWorld:
    """Resolved Gazebo Classic 11 launch payload produced by :func:`prepare_gazebo_world`."""

    original_path: str
    world_path: str
    model_paths: List[str] = field(default_factory=list)
    resource_paths: List[str] = field(default_factory=list)
    model_database_uri: Optional[str] = ''
    was_normalized: bool = False
    missing_models: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)


def _dedupe_existing_dirs(paths: Iterable[str]) -> List[str]:
    """Return unique, normalized existing directory paths preserving order."""
    seen = set()
    out: List[str] = []
    for raw in paths:
        if not raw:
            continue
        p = os.path.abspath(os.path.expanduser(raw))
        if p not in seen and os.path.isdir(p):
            seen.add(p)
            out.append(p)
    return out


def _split_env_paths(env_value: str) -> List[str]:
    if not env_value:
        return []
    return [p for p in env_value.split(os.pathsep) if p.strip()]


def _write_if_changed(path: str, content: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if os.path.isfile(path):
        try:
            with open(path, 'r', encoding='utf-8') as f:
                if f.read() == content:
                    return
        except OSError:
            pass
    with open(path, 'w', encoding='utf-8') as f:
        f.write(content)


def ensure_fallback_models_dir(base_dir: Optional[str] = None) -> str:
    """Ensure lightweight offline fallback ``sun`` and ``ground_plane`` models exist."""
    root = os.path.abspath(
        base_dir or os.path.join(tempfile.gettempdir(), 'kerfus_gazebo_fallback_models')
    )
    _write_if_changed(os.path.join(root, 'sun', 'model.config'), _DEFAULT_SUN_CONFIG)
    _write_if_changed(os.path.join(root, 'sun', 'model.sdf'), _DEFAULT_SUN_SDF)
    _write_if_changed(
        os.path.join(root, 'ground_plane', 'model.config'), _DEFAULT_GROUND_CONFIG
    )
    _write_if_changed(os.path.join(root, 'ground_plane', 'model.sdf'), _DEFAULT_GROUND_SDF)
    return root


def _dir_contains_gazebo_models(directory: str) -> bool:
    """Return True if ``directory`` directly contains at least one Gazebo model folder."""
    if not os.path.isdir(directory):
        return False
    try:
        for entry in os.scandir(directory):
            if entry.is_dir() and os.path.isfile(os.path.join(entry.path, 'model.config')):
                return True
    except OSError:
        return False
    return False


def discover_world_paths(
    world_path: str,
    pkg_share: str,
    *,
    existing_model_path: str = '',
    existing_resource_path: str = '',
    home_dir: Optional[str] = None,
    fallback_models_dir: Optional[str] = None,
) -> Tuple[List[str], List[str]]:
    """Collect ordered ``GAZEBO_MODEL_PATH`` and ``GAZEBO_RESOURCE_PATH`` directories."""
    abs_world = os.path.abspath(os.path.expanduser(world_path))
    world_dir = os.path.dirname(abs_world)
    parent_dir = os.path.dirname(world_dir)
    grandparent_dir = os.path.dirname(parent_dir)

    home = os.path.abspath(os.path.expanduser(home_dir or os.path.expanduser('~')))

    model_candidates: List[str] = [
        # Always keep kerfus_nav's parent share/ directory first so
        # `package://kerfus_nav/meshes/...` resolves reliably.
        os.path.dirname(os.path.abspath(pkg_share)),
        os.path.join(world_dir, 'models'),
        os.path.join(parent_dir, 'models'),
        os.path.join(grandparent_dir, 'models'),
    ]

    # If the user picked `model.sdf` inside a Gazebo model folder (sibling `model.config`),
    # add its parent so `model://<folder_name>/...` URIs resolve cleanly.
    if os.path.isfile(os.path.join(world_dir, 'model.config')):
        model_candidates.append(parent_dir)

    # If the world's own folder directly holds model directories, include it too.
    if _dir_contains_gazebo_models(world_dir):
        model_candidates.append(world_dir)
    if _dir_contains_gazebo_models(parent_dir):
        model_candidates.append(parent_dir)

    model_candidates.extend(_split_env_paths(existing_model_path))
    model_candidates.append(os.path.join(home, '.gazebo', 'models'))

    if fallback_models_dir:
        model_candidates.append(fallback_models_dir)

    resource_candidates: List[str] = [
        world_dir,
        os.path.join(world_dir, 'media'),
        parent_dir,
        os.path.join(parent_dir, 'media'),
    ]
    resource_candidates.extend(_split_env_paths(existing_resource_path))

    return _dedupe_existing_dirs(model_candidates), _dedupe_existing_dirs(resource_candidates)


def _parse_sdf_version(version_str: str) -> Tuple[int, int]:
    parts = [p for p in (version_str or '').strip().split('.') if p.isdigit()]
    if len(parts) >= 2:
        return (int(parts[0]), int(parts[1]))
    if len(parts) == 1:
        return (int(parts[0]), 0)
    return (1, 6)


def _is_ignition_plugin(plugin_elem: ET.Element, inside_gui: bool = False) -> bool:
    filename = (plugin_elem.get('filename') or '').strip()
    lower = filename.lower()
    if any(lower.startswith(pref) for pref in _IGNITION_PLUGIN_PREFIXES):
        return True
    name = (plugin_elem.get('name') or '').strip().lower()
    if name.startswith(('gz::sim::', 'ignition::gazebo::')):
        return True
    # Gazebo Classic GUI plugins are shared libraries (`*.so`); Ignition GUI
    # plugins use bare class names like `MinimalScene` or `WorldControl`.
    if inside_gui and filename and not lower.endswith(('.so', '.dylib', '.dll')):
        return True
    return False


def _strip_ignition_plugins(root: ET.Element) -> int:
    """Remove Ignition / Gazebo Sim `<plugin>` elements incompatible with Gazebo Classic."""
    removed = 0

    def _walk(elem: ET.Element, inside_gui: bool) -> None:
        nonlocal removed
        now_gui = inside_gui or (elem.tag == 'gui')
        for child in list(elem):
            if child.tag == 'plugin' and _is_ignition_plugin(child, inside_gui=now_gui):
                elem.remove(child)
                removed += 1
            else:
                _walk(child, now_gui)

    _walk(root, False)
    return removed


def _resolve_relative_uris(
    root: ET.Element,
    base_dir: str,
    model_paths: Sequence[str] = (),
) -> int:
    """Rewrite relative `<uri>` paths (and relocated local `model://` mesh URIs) to `file://`."""
    rewritten = 0
    for elem in root.iter('uri'):
        text = (elem.text or '').strip()
        if not text:
            continue
        if text.startswith(('package://', 'http://', 'https://', 'file:///')):
            continue
        if text.startswith('model://'):
            rest = text[len('model://'):].strip('/')
            parts = rest.split('/', 1)
            if len(parts) == 2:
                model_name, subpath = parts
                already_resolvable = any(
                    os.path.exists(os.path.join(mp, model_name, subpath))
                    for mp in model_paths
                )
                if not already_resolvable:
                    local_cand = os.path.abspath(os.path.join(base_dir, subpath))
                    if os.path.exists(local_cand):
                        elem.text = f'file://{local_cand}'
                        rewritten += 1
            continue
        if text.startswith('file://'):
            rel = text[len('file://'):]
            if not rel or os.path.isabs(rel):
                continue
            candidate = os.path.abspath(os.path.join(base_dir, rel))
            if os.path.exists(candidate):
                elem.text = f'file://{candidate}'
                rewritten += 1
            continue
        if '://' not in text and not os.path.isabs(text):
            candidate = os.path.abspath(os.path.join(base_dir, text))
            if os.path.exists(candidate):
                elem.text = f'file://{candidate}'
                rewritten += 1
    return rewritten


def _find_missing_local_models(
    root: ET.Element, model_paths: Sequence[str]
) -> Tuple[List[str], List[str]]:
    """Inspect `<include><uri>` entries and report missing local `model://` names & Fuel URIs."""
    missing: List[str] = []
    fuel_uris: List[str] = []
    seen_missing = set()
    seen_fuel = set()

    for inc in root.iter('include'):
        uri_el = inc.find('uri')
        if uri_el is None or not uri_el.text:
            continue
        uri = uri_el.text.strip()
        if uri.startswith(('http://', 'https://')):
            if uri not in seen_fuel:
                seen_fuel.add(uri)
                fuel_uris.append(uri)
            continue
        if not uri.startswith('model://'):
            continue
        model_name = uri[len('model://'):].strip('/').split('/')[0]
        if not model_name:
            continue
        found = any(os.path.isdir(os.path.join(mp, model_name)) for mp in model_paths)
        if not found and model_name not in seen_missing:
            seen_missing.add(model_name)
            missing.append(model_name)

    return missing, fuel_uris


def _cache_world_path(original_path: str, cache_dir: Optional[str]) -> str:
    target_dir = os.path.abspath(cache_dir or os.path.join(tempfile.gettempdir(), 'kerfus_worlds'))
    os.makedirs(target_dir, exist_ok=True)
    abs_orig = os.path.abspath(original_path)
    try:
        st = os.stat(abs_orig)
        key = f'{abs_orig}|{st.st_mtime_ns}|{st.st_size}'
    except OSError:
        key = abs_orig
    digest = hashlib.sha256(key.encode('utf-8')).hexdigest()[:12]
    stem = os.path.splitext(os.path.basename(abs_orig))[0]
    safe_stem = ''.join(ch if (ch.isalnum() or ch in ('_', '-')) else '_' for ch in stem) or 'world'
    return os.path.join(target_dir, f'{safe_stem}_{digest}.world')


def _build_wrapper_world_root(world_name: str = 'kerfus_imported_world') -> Tuple[ET.Element, ET.Element]:
    sdf = ET.Element('sdf', {'version': '1.6'})
    world = ET.SubElement(sdf, 'world', {'name': world_name})

    # Inline sun & ground plane for instant offline Gazebo Classic startup
    sun_root = ET.fromstring(_DEFAULT_SUN_SDF)
    sun_light = sun_root.find('light')
    if sun_light is not None:
        world.append(sun_light)

    ground_root = ET.fromstring(_DEFAULT_GROUND_SDF)
    ground_model = ground_root.find('model')
    if ground_model is not None:
        world.append(ground_model)

    world.append(ET.fromstring(_DEFAULT_PHYSICS_XML))
    return sdf, world


def _write_sdf_tree(root: ET.Element, out_path: str) -> None:
    try:
        ET.indent(root, space='  ')
    except AttributeError:
        pass
    xml_bytes = ET.tostring(root, encoding='utf-8', xml_declaration=True)
    with open(out_path, 'wb') as f:
        f.write(xml_bytes + b'\n')


def _wrap_mesh_as_world(mesh_path: str, cache_dir: Optional[str]) -> str:
    abs_mesh = os.path.abspath(mesh_path)
    sdf, world = _build_wrapper_world_root('kerfus_mesh_world')

    model = ET.SubElement(world, 'model', {'name': 'imported_map_mesh'})
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = '0 0 0 0 0 0'
    link = ET.SubElement(model, 'link', {'name': 'mesh_link'})

    for tag, name in (('collision', 'mesh_collision'), ('visual', 'mesh_visual')):
        geom_holder = ET.SubElement(link, tag, {'name': name})
        geom = ET.SubElement(geom_holder, 'geometry')
        mesh = ET.SubElement(geom, 'mesh')
        ET.SubElement(mesh, 'uri').text = f'file://{abs_mesh}'
        ET.SubElement(mesh, 'scale').text = '1 1 1'

    out_path = _cache_world_path(abs_mesh, cache_dir)
    _write_sdf_tree(sdf, out_path)
    return out_path


def prepare_gazebo_world(
    world_path: str,
    pkg_share: str,
    *,
    allow_online_models: bool = False,
    existing_model_path: Optional[str] = None,
    existing_resource_path: Optional[str] = None,
    cache_dir: Optional[str] = None,
    fallback_models_dir: Optional[str] = None,
    home_dir: Optional[str] = None,
) -> PreparedWorld:
    """Validate/normalize ``world_path`` and compute Gazebo Classic environment paths.

    Returns a :class:`PreparedWorld` whose ``world_path`` is guaranteed to be
    parseable by Gazebo Classic 11 (when the source file is valid XML or a
    supported 3D mesh) and whose ``model_paths`` always include ``kerfus_nav``
    as well as any local models next to the selected world.
    """
    abs_world = os.path.abspath(os.path.expanduser(world_path))
    if not os.path.isfile(abs_world):
        raise FileNotFoundError(f'Gazebo world file not found: {abs_world}')

    fallback_dir = ensure_fallback_models_dir(fallback_models_dir)
    env_model_path = (
        os.environ.get('GAZEBO_MODEL_PATH', '')
        if existing_model_path is None
        else existing_model_path
    )
    env_resource_path = (
        os.environ.get('GAZEBO_RESOURCE_PATH', '')
        if existing_resource_path is None
        else existing_resource_path
    )

    model_paths, resource_paths = discover_world_paths(
        abs_world,
        pkg_share,
        existing_model_path=env_model_path,
        existing_resource_path=env_resource_path,
        home_dir=home_dir,
        fallback_models_dir=fallback_dir,
    )

    db_uri: Optional[str] = None if allow_online_models else ''
    notes: List[str] = []
    ext = os.path.splitext(abs_world)[1].lower()

    # Case 1: Raw 3D mesh exported from Blender / OSM2World / CAD
    if ext in SUPPORTED_MESH_EXTENSIONS:
        wrapped_path = _wrap_mesh_as_world(abs_world, cache_dir)
        notes.append(
            f'Wrapped 3D mesh "{os.path.basename(abs_world)}" into Gazebo Classic world: {wrapped_path}'
        )
        return PreparedWorld(
            original_path=abs_world,
            world_path=wrapped_path,
            model_paths=model_paths,
            resource_paths=resource_paths,
            model_database_uri=db_uri,
            was_normalized=True,
            notes=notes,
        )

    # Case 2: XML `.world` / `.sdf` file
    try:
        tree = ET.parse(abs_world)
        root = tree.getroot()
    except ET.ParseError as exc:
        raise ValueError(f'Invalid XML in Gazebo world file "{abs_world}": {exc}') from exc

    world_dir = os.path.dirname(abs_world)
    modified = False

    if root.tag != 'sdf':
        raise ValueError(
            f'Unsupported Gazebo file "{abs_world}": root element is <{root.tag}>, expected <sdf>.'
        )

    world_el = root.find('world')

    # Case 2a: Standalone model SDF (has <model>/<actor>/<include> but no <world> wrapper)
    if world_el is None:
        direct_models = [
            child for child in list(root) if child.tag in ('model', 'actor', 'light', 'include')
        ]
        if not direct_models:
            raise ValueError(
                f'File "{abs_world}" has no <world> or <model> element and cannot be loaded by Gazebo.'
            )
        new_sdf, new_world = _build_wrapper_world_root('kerfus_imported_model_world')
        stripped = 0
        for child in direct_models:
            stripped += _strip_ignition_plugins(child)
            new_world.append(child)
        _resolve_relative_uris(new_sdf, world_dir, model_paths)
        root = new_sdf
        world_el = new_world
        modified = True
        notes.append(
            f'Wrapped standalone SDF model "{os.path.basename(abs_world)}" into a Gazebo Classic <world>.'
        )
        if stripped:
            notes.append(f'Stripped {stripped} Ignition/Gazebo Sim plugin(s).')
    else:
        # Case 2b: Standard `<world>` — normalize Ignition / Gazebo Sim incompatibilities
        sdf_ver = _parse_sdf_version(root.get('version', '1.6'))
        if sdf_ver > MAX_CLASSIC_SDF_VERSION:
            old_ver = root.get('version', '')
            root.set('version', '1.7')
            modified = True
            notes.append(
                f'Converted SDF version {old_ver} -> 1.7 for Gazebo Classic 11 compatibility.'
            )

        stripped = _strip_ignition_plugins(root)
        if stripped:
            modified = True
            notes.append(
                f'Stripped {stripped} Ignition/Gazebo Sim plugin(s) incompatible with Gazebo Classic.'
            )

        physics_elems = world_el.findall('physics')
        if not physics_elems:
            world_el.insert(0, ET.fromstring(_DEFAULT_PHYSICS_XML))
            modified = True
            notes.append('Added default ODE <physics> block missing from world file.')
        else:
            for phys in physics_elems:
                ptype = (phys.get('type') or '').strip().lower()
                if ptype not in VALID_CLASSIC_PHYSICS_TYPES:
                    phys.set('type', 'ode')
                    for bad_engine in ('dart', 'bullet', 'simbody'):
                        for sub in list(phys.findall(bad_engine)):
                            phys.remove(sub)
                    modified = True
                    notes.append(
                        f'Changed unsupported <physics type="{ptype or "(empty)"}"> -> "ode" '
                        f'for Gazebo Classic 11.'
                    )

        if modified:
            _resolve_relative_uris(root, world_dir, model_paths)
        else:
            # Even if the world needed no other changes, check if relocated local
            # `model://<name>/<subpath>` URIs exist right next to the world file.
            if _resolve_relative_uris(root, world_dir, model_paths):
                modified = True
                notes.append('Resolved local mesh/resource URIs relative to the world folder.')

    missing_models, fuel_uris = _find_missing_local_models(root, model_paths)
    if missing_models:
        notes.append(
            'WARNING: World references local model(s) not found in GAZEBO_MODEL_PATH: '
            + ', '.join(missing_models)
            + ' (copy their folders into ~/.gazebo/models or a models/ folder next to the world).'
        )
    if fuel_uris:
        notes.append(
            f'World references {len(fuel_uris)} Gazebo Fuel URL(s); first load may take a moment '
            f'to download models.'
        )

    final_world_path = abs_world
    if modified:
        final_world_path = _cache_world_path(abs_world, cache_dir)
        _write_sdf_tree(root, final_world_path)
        notes.append(f'Using normalized Gazebo Classic world: {final_world_path}')

    return PreparedWorld(
        original_path=abs_world,
        world_path=final_world_path,
        model_paths=model_paths,
        resource_paths=resource_paths,
        model_database_uri=db_uri,
        was_normalized=modified,
        missing_models=missing_models,
        notes=notes,
    )
