"""Unit and smoke tests for the Kerfus Tkinter Quick Start script."""

import os
import subprocess
import sys
import tempfile
from unittest import mock

import pytest

from kerfus_nav.map_zones import load_ros_map, load_zones
from kerfus_nav.quick_start import (
    MappingOptions,
    NavigationOptions,
    build_cyd_bridge_args,
    build_mapping_launch_args,
    build_ros_shell_command,
    build_save_map_args,
    build_traverse_launch_args,
    discover_saved_maps,
    find_default_cyd_bridge,
    find_default_maps_dir,
    inspect_map_yaml,
    load_map_world_meta,
    render_map_with_zones_image,
    sanitize_map_name,
    save_map_world_meta,
    suggest_new_map_name,
)

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
MAPS_DIR = os.path.join(REPO_ROOT, 'maps')
SAMPLE_MAP = os.path.join(MAPS_DIR, 'kerfus_arena.yaml')
SAMPLE_ZONES = os.path.join(MAPS_DIR, 'kerfus_arena.zones.yaml')


def test_discover_saved_maps_in_repo():
    assert find_default_maps_dir(REPO_ROOT) == MAPS_DIR
    maps = discover_saved_maps(MAPS_DIR)
    by_name = {m.name: m for m in maps}

    assert 'kerfus_arena' in by_name
    assert by_name['kerfus_arena'].has_areas is True
    assert by_name['kerfus_arena'].zone_count >= 4
    assert by_name['kerfus_arena'].width > 100
    assert by_name['kerfus_arena'].height > 100

    # Companion .zones.yaml must not be listed as a map
    assert 'kerfus_arena.zones' not in by_name

    # Maps without a .zones.yaml companion are discovered with has_areas == False
    with tempfile.TemporaryDirectory() as td:
        tmp_img = os.path.join(td, 'blank.pgm')
        with open(tmp_img, 'wb') as f:
            f.write(b'P5\n4 4\n255\n' + bytes([254] * 16))
        tmp_yaml = os.path.join(td, 'blank.yaml')
        with open(tmp_yaml, 'w', encoding='utf-8') as f:
            f.write('image: blank.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n')
        found = discover_saved_maps(td)
        assert len(found) == 1
        assert found[0].name == 'blank'
        assert found[0].has_areas is False
        assert found[0].zone_count == 0


def test_inspect_map_yaml_skips_invalid_files():
    assert inspect_map_yaml(SAMPLE_ZONES) is None

    with tempfile.TemporaryDirectory() as td:
        missing_img = os.path.join(td, 'broken.yaml')
        with open(missing_img, 'w', encoding='utf-8') as f:
            f.write('image: does_not_exist.pgm\nresolution: 0.05\n')
        assert inspect_map_yaml(missing_img) is None

        not_a_map = os.path.join(td, 'random.yaml')
        with open(not_a_map, 'w', encoding='utf-8') as f:
            f.write('hello: world\n')
        assert inspect_map_yaml(not_a_map) is None


def test_build_traverse_launch_args_sim_and_hardware():
    sim_opts = NavigationOptions(
        use_sim=True,
        headless=True,
        rviz=False,
        auto_patrol=True,
        loop_patrol=False,
        waypoint_spacing_m=2.0,
        voice_control=True,
        voice_backend='vosk',
        enable_microphone=False,
        enable_tts=True,
        wake_word='kerfus',
    )
    sim_args = build_traverse_launch_args(SAMPLE_MAP, SAMPLE_ZONES, sim_opts)
    assert sim_args[:4] == ['ros2', 'launch', 'kerfus_nav', 'traverse.launch.py']
    assert f'map:={os.path.abspath(SAMPLE_MAP)}' in sim_args
    assert f'zones_file:={os.path.abspath(SAMPLE_ZONES)}' in sim_args
    assert 'use_sim:=true' in sim_args
    assert 'headless:=true' in sim_args
    assert 'rviz:=false' in sim_args
    assert 'loop_patrol:=false' in sim_args
    assert 'waypoint_spacing_m:=2.00' in sim_args
    assert 'voice_backend:=vosk' in sim_args
    assert 'enable_microphone:=false' in sim_args
    assert 'wake_word:=kerfus' in sim_args
    assert not any(a.startswith('use_lidar_odom:=') for a in sim_args)

    hw_opts = NavigationOptions(
        use_sim=False,
        use_lidar_odom=True,
        lidar_odom_freq=12.5,
        voice_control=False,
    )
    hw_args = build_traverse_launch_args(SAMPLE_MAP, '', hw_opts)
    assert 'use_sim:=false' in hw_args
    assert 'use_lidar_odom:=true' in hw_args
    assert 'lidar_odom_freq:=12.5' in hw_args
    assert 'voice_control:=false' in hw_args
    assert not any(a.startswith('headless:=') for a in hw_args)
    assert not any(a.startswith('zones_file:=') for a in hw_args)
    assert not any(a.startswith('world:=') for a in hw_args)

    # Custom world and non-default spawn pose are passed through in sim mode
    with tempfile.TemporaryDirectory() as td:
        custom_world = os.path.join(td, 'city.world')
        world_opts = NavigationOptions(
            use_sim=True,
            world=custom_world,
            x_pose=2.5,
            y_pose=-1.25,
            z_pose=0.2,
        )
        world_args = build_traverse_launch_args(SAMPLE_MAP, '', world_opts)
        assert f'world:={os.path.abspath(custom_world)}' in world_args
        assert 'x_pose:=2.500' in world_args
        assert 'y_pose:=-1.250' in world_args
        assert 'z_pose:=0.200' in world_args


def test_map_world_metadata_roundtrip_and_sibling_fallback():
    with tempfile.TemporaryDirectory() as td:
        map_yaml = os.path.join(td, 'downtown.yaml')
        city_world = os.path.join(td, 'my_city.world')
        with open(map_yaml, 'w', encoding='utf-8') as f:
            f.write('image: downtown.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        with open(city_world, 'w', encoding='utf-8') as f:
            f.write('<sdf version="1.6"><world name="city"/></sdf>\n')

        # Default when no metadata exists
        meta = load_map_world_meta(map_yaml)
        assert meta == {'world': '', 'x_pose': 0.0, 'y_pose': 0.0, 'z_pose': 0.01}

        # Saving custom world + spawn pose persists beside map and does not break map discovery
        save_map_world_meta(map_yaml, city_world, x_pose=1.5, y_pose=-2.0, z_pose=0.15)
        reloaded = load_map_world_meta(map_yaml)
        assert reloaded == {
            'world': os.path.abspath(city_world),
            'x_pose': 1.5,
            'y_pose': -2.0,
            'z_pose': 0.15,
        }

        # Resetting back to defaults removes the sidecar metadata file cleanly
        save_map_world_meta(map_yaml, '', 0.0, 0.0, 0.01)
        assert load_map_world_meta(map_yaml) == {
            'world': '',
            'x_pose': 0.0,
            'y_pose': 0.0,
            'z_pose': 0.01,
        }

        # Sibling `<map_stem>.world` is auto-detected if no .world.json exists
        sibling_world = os.path.join(td, 'downtown.world')
        with open(sibling_world, 'w', encoding='utf-8') as f:
            f.write('<sdf version="1.6"><world name="downtown"/></sdf>\n')
        assert load_map_world_meta(map_yaml)['world'] == os.path.abspath(sibling_world)


def test_build_cyd_bridge_args_and_discovery():
    bridge = find_default_cyd_bridge(REPO_ROOT)
    assert bridge.endswith('kerfus_cyd_bridge.py')
    assert os.path.isfile(bridge)

    opts = NavigationOptions(
        enable_cyd_hud=True,
        cyd_ip='192.168.1.55',
        cyd_camera_topic='/front_cam/image_raw',
    )
    args = build_cyd_bridge_args(bridge, SAMPLE_ZONES, opts)
    assert args[0] == sys.executable
    assert args[1] == os.path.abspath(bridge)
    assert '--zones' in args and os.path.abspath(SAMPLE_ZONES) in args
    assert '--cyd-ip' in args and '192.168.1.55' in args
    assert '--camera-topic' in args and '/front_cam/image_raw' in args

    auto_args = build_cyd_bridge_args(bridge, '', NavigationOptions(cyd_ip=''))
    assert '--cyd-ip' not in auto_args
    assert '--zones' not in auto_args


def test_build_ros_shell_command_sources_existing_files():
    with tempfile.TemporaryDirectory() as td:
        ros_sh = os.path.join(td, 'ros setup.bash')
        ws_sh = os.path.join(td, 'ws setup.bash')
        for p in (ros_sh, ws_sh):
            with open(p, 'w', encoding='utf-8') as f:
                f.write('# stub\n')

        cmd = build_ros_shell_command(
            ['ros2', 'launch', 'kerfus_nav', 'traverse.launch.py', 'map:=/tmp/my map.yaml'],
            ros_setup=ros_sh,
            ws_setup=ws_sh,
        )
        assert f"source '{ros_sh}'" in cmd
        assert f"source '{ws_sh}'" in cmd
        assert "exec ros2 launch kerfus_nav traverse.launch.py 'map:=/tmp/my map.yaml'" in cmd

        # Non-existent setup paths are omitted cleanly
        cmd_no_setup = build_ros_shell_command(
            ['ros2', 'launch', 'kerfus_nav', 'traverse.launch.py'],
            ros_setup='/nonexistent/setup.bash',
            ws_setup='/nonexistent/ws.bash',
        )
        assert cmd_no_setup.startswith('exec ros2 launch ')


def test_build_mapping_launch_args_and_save_map_args():
    with tempfile.TemporaryDirectory() as td:
        prefix = os.path.join(td, 'office_floor')
        world_path = os.path.join(td, 'custom.world')

        sim_opts = MappingOptions(
            use_sim=True,
            headless=True,
            rviz=False,
            auto_explore=True,
            auto_save=True,
            world=world_path,
        )
        sim_args = build_mapping_launch_args(prefix, sim_opts)
        assert sim_args[:4] == ['ros2', 'launch', 'kerfus_nav', 'mapping.launch.py']
        assert 'use_sim:=true' in sim_args
        assert 'headless:=true' in sim_args
        assert 'rviz:=false' in sim_args
        assert 'auto_explore:=true' in sim_args
        assert f'world:={os.path.abspath(world_path)}' in sim_args
        assert f'save_map_path:={os.path.abspath(prefix)}' in sim_args
        assert not any(a.startswith('use_lidar_odom:=') for a in sim_args)

        # Manual exploration mode must omit save_map_path even if auto_save=True
        manual_opts = MappingOptions(
            use_sim=False,
            use_lidar_odom=True,
            lidar_odom_freq=15.0,
            auto_explore=False,
            auto_save=True,
        )
        hw_args = build_mapping_launch_args(prefix, manual_opts)
        assert 'use_sim:=false' in hw_args
        assert 'use_lidar_odom:=true' in hw_args
        assert 'lidar_odom_freq:=15.0' in hw_args
        assert 'auto_explore:=false' in hw_args
        assert not any(a.startswith('headless:=') for a in hw_args)
        assert not any(a.startswith('save_map_path:=') for a in hw_args)

        # save_map command args
        save_args = build_save_map_args(prefix)
        assert save_args == ['ros2', 'run', 'kerfus_nav', 'save_map', os.path.abspath(prefix)]


def test_sanitize_and_suggest_new_map_name():
    assert sanitize_map_name('  Office Floor 1.yaml ') == 'Office_Floor_1'
    assert sanitize_map_name('lab-map.pgm') == 'lab-map'
    assert sanitize_map_name('my_area.zones.yaml') == 'my_area'
    assert sanitize_map_name('   ///   ') == ''

    with tempfile.TemporaryDirectory() as td:
        assert suggest_new_map_name(td, 'my_map') == 'my_map'
        with open(os.path.join(td, 'my_map.yaml'), 'w', encoding='utf-8') as f:
            f.write('image: my_map.pgm\n')
        assert suggest_new_map_name(td, 'my_map') == 'my_map_2'
        with open(os.path.join(td, 'my_map_2.yaml'), 'w', encoding='utf-8') as f:
            f.write('image: my_map_2.pgm\n')
        assert suggest_new_map_name(td, 'my_map') == 'my_map_3'


def test_render_map_with_zones_image():
    map_data = load_ros_map(SAMPLE_MAP)
    zones = load_zones(SAMPLE_ZONES)
    img = render_map_with_zones_image(map_data, zones, scale=2.0, selected_idx=0)
    assert img.mode == 'RGBA'
    assert img.size == (map_data.width * 2, map_data.height * 2)


def test_root_quick_start_cli_help():
    root_script = os.path.join(REPO_ROOT, 'quick_start.py')
    assert os.path.isfile(root_script)
    res = subprocess.run(
        [sys.executable, root_script, '--help'],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert res.returncode == 0
    assert '--maps-dir' in res.stdout


@pytest.mark.skipif(not os.environ.get('DISPLAY'), reason='No X11 DISPLAY available for Tk')
def test_tkinter_app_flow_smoke():
    import tkinter as tk
    from kerfus_nav.quick_start import KerfusQuickStartApp

    root = tk.Tk()
    root.withdraw()
    try:
        app = KerfusQuickStartApp(root, maps_dir=MAPS_DIR)
        assert app.current_step == 1
        assert len(app.map_select_frame.maps) >= 1

        by_name = {m.name: m for m in app.map_select_frame.maps}
        arena = by_name['kerfus_arena']
        assert arena.has_areas

        # Choosing 'navigate' skips Step 2 directly to Step 3
        with mock.patch('kerfus_nav.quick_start.ask_edit_existing_areas', return_value='navigate'):
            app._handle_map_selected(arena)
        assert app.current_step == 3

        # Choosing 'edit' opens Step 2 with existing zones loaded
        with mock.patch('kerfus_nav.quick_start.ask_edit_existing_areas', return_value='edit'):
            app._handle_map_selected(arena)
        assert app.current_step == 2
        assert len(app.area_editor_frame.zones) == arena.zone_count

        # Adding & undoing an area works cleanly
        orig_count = len(app.area_editor_frame.zones)
        app.area_editor_frame.add_point_area()
        assert len(app.area_editor_frame.zones) == orig_count + 1
        app.area_editor_frame.undo()
        assert len(app.area_editor_frame.zones) == orig_count
        # Opening Create Map switches to create-map view and back cleanly
        app._open_create_map(MAPS_DIR)
        assert app.current_step == 0
        assert app.create_map_frame.current_output_prefix().startswith(os.path.abspath(MAPS_DIR))
        app._go_back_from_create_map()
        assert app.current_step == 1

        # Returning a newly created map advances directly into Step 2 (Area Editor)
        app._handle_map_created(arena)
        assert app.current_step == 2
        assert app.active_map is arena
    finally:
        root.destroy()
