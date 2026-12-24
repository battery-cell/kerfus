"""Unit tests for `kerfus_nav.world_loader` Gazebo Classic 11 world compatibility."""

import os
import tempfile
import xml.etree.ElementTree as ET

import pytest

from kerfus_nav.world_loader import (
    ensure_fallback_models_dir,
    prepare_gazebo_world,
)

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
PKG_ROOT = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'kerfus_nav')
ARENA_WORLD = os.path.join(PKG_ROOT, 'worlds', 'kerfus_arena.world')


def test_default_kerfus_arena_passes_through_unmodified():
    with tempfile.TemporaryDirectory() as td:
        prepared = prepare_gazebo_world(
            ARENA_WORLD,
            pkg_share=PKG_ROOT,
            existing_model_path='',
            existing_resource_path='',
            cache_dir=os.path.join(td, 'cache'),
            fallback_models_dir=os.path.join(td, 'fallback'),
            home_dir=td,
        )
        assert prepared.world_path == os.path.abspath(ARENA_WORLD)
        assert prepared.was_normalized is False
        assert prepared.missing_models == []
        assert prepared.model_database_uri == ''
        # kerfus_nav's parent directory must always come first so package://kerfus_nav works
        assert prepared.model_paths[0] == os.path.dirname(os.path.abspath(PKG_ROOT))
        # Offline fallback models dir is appended at the end
        assert prepared.model_paths[-1] == os.path.join(td, 'fallback')
        assert os.path.isfile(os.path.join(td, 'fallback', 'sun', 'model.sdf'))
        assert os.path.isfile(os.path.join(td, 'fallback', 'ground_plane', 'model.sdf'))


def test_normalizes_ignition_sdf_19_physics_ignored_and_plugins():
    with tempfile.TemporaryDirectory() as td:
        world_dir = os.path.join(td, 'city_pkg', 'worlds')
        models_dir = os.path.join(td, 'city_pkg', 'models')
        house_dir = os.path.join(models_dir, 'small_house')
        os.makedirs(world_dir)
        os.makedirs(house_dir)
        with open(os.path.join(house_dir, 'model.config'), 'w', encoding='utf-8') as f:
            f.write('<model><name>small_house</name><sdf version="1.6">model.sdf</sdf></model>')

        world_file = os.path.join(world_dir, 'city.sdf')
        with open(world_file, 'w', encoding='utf-8') as f:
            f.write(
                """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="modern_city">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <dart><solver><solver_type>dantzig</solver_type></solver></dart>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View"/>
      <plugin filename="libcustom_classic_gui.so" name="classic_gui"/>
    </gui>
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://small_house</uri></include>
  </world>
</sdf>
"""
            )

        prepared = prepare_gazebo_world(
            world_file,
            pkg_share=PKG_ROOT,
            existing_model_path='',
            existing_resource_path='',
            cache_dir=os.path.join(td, 'cache'),
            fallback_models_dir=os.path.join(td, 'fallback'),
            home_dir=td,
        )

        assert prepared.was_normalized is True
        assert prepared.world_path != world_file
        assert os.path.isfile(prepared.world_path)
        assert models_dir in prepared.model_paths
        # sun & ground_plane satisfied by fallback, small_house satisfied by sibling models/
        assert prepared.missing_models == []

        root = ET.parse(prepared.world_path).getroot()
        assert root.get('version') == '1.7'
        world_el = root.find('world')
        assert world_el is not None
        phys = world_el.find('physics')
        assert phys is not None and phys.get('type') == 'ode'
        assert phys.find('dart') is None

        plugins = list(root.iter('plugin'))
        assert [p.get('filename') for p in plugins] == ['libcustom_classic_gui.so']


def test_wraps_standalone_model_sdf_and_resolves_relative_and_relocated_uris():
    with tempfile.TemporaryDirectory() as td:
        model_dir = os.path.join(td, 'downloaded_city', '1')
        meshes_dir = os.path.join(model_dir, 'meshes')
        os.makedirs(meshes_dir)
        mesh_file = os.path.join(meshes_dir, 'city.dae')
        with open(mesh_file, 'w', encoding='utf-8') as f:
            f.write('<COLLADA/>')
        with open(os.path.join(model_dir, 'model.config'), 'w', encoding='utf-8') as f:
            f.write('<model><name>city</name><sdf version="1.6">model.sdf</sdf></model>')

        model_sdf = os.path.join(model_dir, 'model.sdf')
        with open(model_sdf, 'w', encoding='utf-8') as f:
            f.write(
                """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="city_block">
    <static>true</static>
    <link name="link">
      <visual name="v"><geometry><mesh><uri>meshes/city.dae</uri></mesh></geometry></visual>
      <collision name="c"><geometry><mesh><uri>model://original_fuel_name/meshes/city.dae</uri></mesh></geometry></collision>
    </link>
  </model>
</sdf>
"""
            )

        prepared = prepare_gazebo_world(
            model_sdf,
            pkg_share=PKG_ROOT,
            existing_model_path='',
            existing_resource_path='',
            cache_dir=os.path.join(td, 'cache'),
            fallback_models_dir=os.path.join(td, 'fallback'),
            home_dir=td,
        )

        assert prepared.was_normalized is True
        root = ET.parse(prepared.world_path).getroot()
        assert root.get('version') == '1.6'
        world_el = root.find('world')
        assert world_el is not None
        assert world_el.find('physics') is not None
        assert world_el.find('light') is not None
        uris = [el.text for el in root.iter('uri')]
        assert uris == [f'file://{mesh_file}', f'file://{mesh_file}']


def test_wraps_raw_3d_mesh_as_gazebo_world():
    with tempfile.TemporaryDirectory() as td:
        mesh_path = os.path.join(td, 'my_city.dae')
        with open(mesh_path, 'w', encoding='utf-8') as f:
            f.write('<COLLADA/>')

        prepared = prepare_gazebo_world(
            mesh_path,
            pkg_share=PKG_ROOT,
            existing_model_path='',
            existing_resource_path='',
            cache_dir=os.path.join(td, 'cache'),
            fallback_models_dir=os.path.join(td, 'fallback'),
            home_dir=td,
        )

        assert prepared.was_normalized is True
        root = ET.parse(prepared.world_path).getroot()
        assert root.find('world') is not None
        uris = [el.text for el in root.iter('uri')]
        assert uris == [f'file://{mesh_path}', f'file://{mesh_path}']


def test_reports_missing_local_models_and_raises_on_missing_world():
    with tempfile.TemporaryDirectory() as td:
        world_file = os.path.join(td, 'missing_refs.world')
        with open(world_file, 'w', encoding='utf-8') as f:
            f.write(
                """<?xml version="1.0"?>
<sdf version="1.6">
  <world name="w">
    <physics type="ode"/>
    <include><uri>model://sun</uri></include>
    <include><uri>model://nonexistent_building_42</uri></include>
  </world>
</sdf>
"""
            )

        prepared = prepare_gazebo_world(
            world_file,
            pkg_share=PKG_ROOT,
            existing_model_path='',
            existing_resource_path='',
            cache_dir=os.path.join(td, 'cache'),
            fallback_models_dir=os.path.join(td, 'fallback'),
            home_dir=td,
        )
        assert prepared.missing_models == ['nonexistent_building_42']
        assert any('nonexistent_building_42' in n for n in prepared.notes)

        with pytest.raises(FileNotFoundError):
            prepare_gazebo_world(os.path.join(td, 'does_not_exist.world'), pkg_share=PKG_ROOT)


def test_fallback_models_idempotent():
    with tempfile.TemporaryDirectory() as td:
        d1 = ensure_fallback_models_dir(td)
        d2 = ensure_fallback_models_dir(td)
        assert d1 == d2 == td
        assert os.path.isfile(os.path.join(td, 'sun', 'model.config'))
        assert os.path.isfile(os.path.join(td, 'ground_plane', 'model.config'))
