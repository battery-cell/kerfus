"""Unit and GUI smoke tests for Kerfus semantic map areas, map editor, and voice engine."""

import math
import os
import tempfile

import numpy as np

from kerfus_nav.map_zones import (
    MapZone,
    default_zones_path_for_map,
    find_safe_goal_in_polygon,
    find_zone_containing_point,
    load_ros_map,
    load_zones,
    parse_voice_command,
    point_in_polygon,
    polygon_area,
    save_zones,
)
from kerfus_nav.speech_engine import EnergyVAD, SAMPLE_RATE, pcm16_to_wav_bytes, pcm_rms


REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
SAMPLE_MAP = os.path.join(REPO_ROOT, 'maps', 'kerfus_arena.yaml')
SAMPLE_ZONES = os.path.join(REPO_ROOT, 'maps', 'kerfus_arena.zones.yaml')


def test_map_coordinate_roundtrip_and_safe_goal():
    m = load_ros_map(SAMPLE_MAP)
    assert m.width > 100 and m.height > 100
    for wx, wy in [(0.0, 0.0), (-2.6, 2.45), (3.1, -0.2)]:
        px, py = m.world_to_pixel(wx, wy)
        wx2, wy2 = m.pixel_to_world(px, py)
        assert math.isclose(wx, wx2, abs_tol=1e-6)
        assert math.isclose(wy, wy2, abs_tol=1e-6)

    poly = [(-4.4, 1.5), (-0.8, 1.5), (-0.8, 3.4), (-4.4, 3.4)]
    gx, gy = find_safe_goal_in_polygon(poly, m, clearance_m=0.35)
    assert point_in_polygon(gx, gy, poly)
    px, py = m.world_to_pixel(gx, gy)
    assert m.is_free_pixel(int(round(px)), int(round(py)))


def test_zones_yaml_roundtrip():
    zones = load_zones(SAMPLE_ZONES)
    assert len(zones) >= 4
    assert default_zones_path_for_map('/tmp/my_map.yaml') == '/tmp/my_map.zones.yaml'
    assert find_zone_containing_point(0.0, 0.0, zones).id == 'home_base'
    assert polygon_area(zones[0].polygon) > 2.0

    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, 'saved.zones.yaml')
        save_zones(out, zones, map_yaml_path=SAMPLE_MAP)
        reloaded = load_zones(out)
        assert [z.name for z in reloaded] == [z.name for z in zones]
        assert [z.description for z in reloaded] == [z.description for z in zones]


def test_voice_command_parsing():
    zones = load_zones(SAMPLE_ZONES)

    # Exact & prefixed name match
    r1 = parse_voice_command('Hey Kerfus, please go to the kitchen', zones)
    assert r1.intent == 'navigate' and r1.zone.id == 'kitchen'

    # Alias match
    r2 = parse_voice_command('drive back to the charging dock', zones)
    assert r2.intent == 'navigate' and r2.zone.id == 'home_base'

    # Description semantic keyword match
    r3 = parse_voice_command('take me where the coffee station is', zones)
    assert r3.intent == 'navigate' and r3.zone.id == 'kitchen'
    assert 'description' in r3.matched_on

    # Fuzzy typo / STT mishearing match
    r4 = parse_voice_command('go to the offis', zones)
    assert r4.intent == 'navigate' and r4.zone.id == 'office'

    # Multi-stop sequence
    r5 = parse_voice_command('go to kitchen then office then home', zones)
    assert r5.intent == 'navigate_sequence'
    assert [z.id for z in r5.zones_sequence] == ['kitchen', 'office', 'home_base']

    # Area patrol & full patrol
    r6 = parse_voice_command('patrol the lounge', zones)
    assert r6.intent == 'patrol_zone' and r6.zone.id == 'lounge'
    assert parse_voice_command('start patrol', zones).intent == 'patrol_all'

    # Control intents
    assert parse_voice_command('stop right now', zones).intent == 'stop'
    assert parse_voice_command('where are you', zones).intent == 'where_am_i'
    assert parse_voice_command('list areas', zones).intent == 'list_zones'

    # Wake word gating
    assert parse_voice_command('go to kitchen', zones, wake_word='kerfus').intent == 'ignored'
    r_wake = parse_voice_command('kerfus go to kitchen', zones, wake_word='kerfus')
    assert r_wake.intent == 'navigate' and r_wake.zone.id == 'kitchen'


def test_energy_vad_segments_synthetic_speech():
    vad = EnergyVAD(
        sample_rate=SAMPLE_RATE,
        chunk_ms=50,
        energy_threshold=0.02,
        adaptive_noise_floor=False,
        silence_sec=0.25,
        min_speech_sec=0.15,
    )
    chunk_samples = int(SAMPLE_RATE * 0.05)
    quiet = np.zeros(chunk_samples, dtype=np.int16).tobytes()
    t = np.arange(chunk_samples) / SAMPLE_RATE
    tone = (np.sin(2.0 * np.pi * 440.0 * t) * 8000).astype(np.int16).tobytes()

    assert pcm_rms(quiet) == 0.0
    assert pcm_rms(tone) > 0.1

    utterances = []
    for chunk in [quiet] * 4 + [tone] * 6 + [quiet] * 8:
        utt = vad.process_chunk(chunk)
        if utt is not None:
            utterances.append(utt)

    assert len(utterances) == 1
    wav = pcm16_to_wav_bytes(utterances[0])
    assert wav[:4] == b'RIFF' and len(wav) > len(utterances[0])


def test_map_editor_offscreen_smoke():
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtWidgets import QApplication
    from kerfus_nav.map_editor import MapEditorWindow

    app = QApplication.instance() or QApplication([])
    win = MapEditorWindow(
        initial_map_yaml=SAMPLE_MAP,
        initial_zones_yaml=SAMPLE_ZONES,
        enable_ros=False,
    )
    assert len(win.zones) == 4
    win.cmd_edit.setText('go to where the coffee station is')
    win._run_text_command()
    assert 'Kitchen' in win.cmd_result_label.text()

    # Add, edit, undo
    win._add_point_area()
    assert len(win.zones) == 5
    win.undo()
    assert len(win.zones) == 4

    with tempfile.TemporaryDirectory() as td:
        win.zones_path = os.path.join(td, 'out.zones.yaml')
        assert win.save_current_zones()
        assert os.path.isfile(win.zones_path)
    win.close()
    app.processEvents()
