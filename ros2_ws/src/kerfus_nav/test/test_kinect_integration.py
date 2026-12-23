"""Unit tests for interchangeable Xbox 360 Kinect / RPLIDAR A1M8 CAD, driver, USB auto-detect, and configs."""

import math
import os
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from kerfus_nav.import_cad import classify_role, guess_material
from kerfus_nav.kinect_driver import (
    DEFAULT_DEPTH_CX,
    DEFAULT_DEPTH_FX,
    KINECT_HEIGHT,
    KINECT_WIDTH,
    depth_mm_to_laserscan_arrays,
    flip_image_180,
    make_pinhole_camera_info_dict,
)
from kerfus_nav.sensor_detect import (
    detect_usb_sensor,
    resolve_sensor_config_paths,
    resolve_sensor_type,
)

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def test_import_cad_classifies_interchangeable_roles():
    assert classify_role('Kinect_360_Sensor') == 'kinect'
    assert classify_role('Xbox_360_Cam') == 'kinect'
    assert classify_role('LidarAssembly') == 'lidar'
    assert classify_role('Chassis_06_Kinect_Bar_Cradle') == 'kinect_mount'
    assert classify_role('Chassis_07_RPLIDAR_QuickMount_Plate') == 'lidar_mount'
    assert classify_role('Chassis_03_Top_Cover') == 'chassis'

    urdf_mat, gz_mat = guess_material('Kinect_360_Sensor')
    assert urdf_mat == 'kerfus_dark'
    assert gz_mat == 'Gazebo/DarkGrey'


def test_usb_auto_detection_and_profile_selection():
    with tempfile.TemporaryDirectory() as td:
        usb_root = os.path.join(td, 'usb')
        dev_dir = os.path.join(td, 'dev')
        os.makedirs(usb_root)
        os.makedirs(dev_dir)

        # Neither connected -> None; falls back to CAD metadata ('kinect')
        assert detect_usb_sensor(sys_usb_root=usb_root, dev_dir=dev_dir) is None
        assert resolve_sensor_type(PKG_ROOT, 'auto', probe_usb=True, sys_usb_root=usb_root, dev_dir=dev_dir) == 'kinect'

        # RPLIDAR symlink present -> auto-detects 'lidar'
        lidar_dev = os.path.join(dev_dir, 'kerfus_lidar')
        with open(lidar_dev, 'w', encoding='utf-8') as f:
            f.write('')
        assert detect_usb_sensor(sys_usb_root=usb_root, dev_dir=dev_dir) == 'lidar'
        assert resolve_sensor_type(PKG_ROOT, 'auto', probe_usb=True, sys_usb_root=usb_root, dev_dir=dev_dir) == 'lidar'
        # Explicit override still wins
        assert resolve_sensor_type(PKG_ROOT, 'kinect', probe_usb=True, sys_usb_root=usb_root, dev_dir=dev_dir) == 'kinect'

        # Xbox 360 Kinect USB device present -> detects 'kinect'
        k_dev = os.path.join(usb_root, '1-1.2')
        os.makedirs(k_dev)
        with open(os.path.join(k_dev, 'idVendor'), 'w', encoding='utf-8') as f:
            f.write('045e\n')
        with open(os.path.join(k_dev, 'idProduct'), 'w', encoding='utf-8') as f:
            f.write('02ae\n')
        assert detect_usb_sensor(sys_usb_root=usb_root, dev_dir=dev_dir) == 'kinect'

    # Verify per-sensor config paths resolve distinctly
    nav2_k, slam_k = resolve_sensor_config_paths(PKG_ROOT, 'kinect')
    nav2_l, slam_l = resolve_sensor_config_paths(PKG_ROOT, 'lidar')
    assert nav2_k.endswith('nav2_params_kinect.yaml') and os.path.isfile(nav2_k)
    assert slam_k.endswith('mapper_params_kinect.yaml') and os.path.isfile(slam_k)
    assert nav2_l.endswith('nav2_params_lidar.yaml') and os.path.isfile(nav2_l)
    assert slam_l.endswith('mapper_params_lidar.yaml') and os.path.isfile(slam_l)


def test_depth_mm_to_laserscan_flat_wall_and_range_filtering():
    depth_mm = np.full((KINECT_HEIGHT, KINECT_WIDTH), 2000, dtype=np.uint16)
    depth_mm[KINECT_HEIGHT // 2, 320] = 1000
    depth_mm[KINECT_HEIGHT // 2, 100] = 200
    depth_mm[:, 50] = 0

    a_min, a_max, a_inc, ranges = depth_mm_to_laserscan_arrays(
        depth_mm,
        fx=DEFAULT_DEPTH_FX,
        cx=DEFAULT_DEPTH_CX,
        scan_height=20,
        range_min=0.45,
        range_max=4.5,
    )

    assert len(ranges) == KINECT_WIDTH
    assert a_min < 0.0 < a_max
    assert math.isclose(a_max - a_min, math.radians(57.3), abs_tol=0.05)
    assert a_inc > 0.0
    assert math.isclose(float(ranges[639 - 320]), 1.0, abs_tol=0.01)

    col100_theta = -math.atan2(100 - DEFAULT_DEPTH_CX, DEFAULT_DEPTH_FX)
    expected_r100 = 2.0 / math.cos(col100_theta)
    assert math.isclose(float(ranges[639 - 100]), expected_r100, abs_tol=0.02)
    assert math.isinf(float(ranges[639 - 50]))


def test_flip_image_180_preserves_contiguity_and_unmirrors_upside_down_scan():
    # Upside-down camera sees an obstacle on the robot's LEFT at the RIGHT side of raw image (col 540)
    raw_depth = np.full((KINECT_HEIGHT, KINECT_WIDTH), 3000, dtype=np.uint16)
    raw_depth[KINECT_HEIGHT // 2, 540] = 1200

    flipped_depth = flip_image_180(raw_depth)
    assert flipped_depth.flags['C_CONTIGUOUS']
    assert flipped_depth.shape == raw_depth.shape
    # After 180° flip, col 540 moves to col (639 - 540) = 99 (left side of image -> positive yaw!)
    assert flipped_depth[(KINECT_HEIGHT - 1) - (KINECT_HEIGHT // 2), 99] == 1200

    a_min, a_max, a_inc, ranges = depth_mm_to_laserscan_arrays(flipped_depth, scan_height=20)
    idx_left = 639 - 99  # positive angle index in LaserScan
    angle_left = a_min + idx_left * a_inc
    assert angle_left > 0.0
    assert ranges[idx_left] < 1.5

    # RGB 3D array also flips cleanly and stays C-contiguous
    rgb = np.zeros((4, 6, 3), dtype=np.uint8)
    rgb[0, 1] = [10, 20, 30]
    rgb_f = flip_image_180(rgb)
    assert rgb_f.flags['C_CONTIGUOUS']
    assert rgb_f[3, 4].tolist() == [10, 20, 30]


def test_pinhole_camera_info_dict():
    info = make_pinhole_camera_info_dict(640, 480, 585.0, 585.0, 319.5, 239.5)
    assert info['width'] == 640 and info['height'] == 480
    assert len(info['k']) == 9 and info['k'][0] == 585.0 and info['k'][2] == 319.5
    assert len(info['p']) == 12 and info['p'][0] == 585.0 and info['p'][5] == 585.0


def test_imported_cad_metadata_and_dual_configs():
    meta_path = os.path.join(PKG_ROOT, 'config', 'cad_metadata.yaml')
    with open(meta_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)

    assert meta['interchangeable_sensors'] is True
    assert set(meta['available_sensors']) == {'kinect', 'lidar'}
    for mesh_name in ('kinect.stl', 'kinect_mount.stl', 'lidar.stl'):
        assert os.path.isfile(os.path.join(PKG_ROOT, 'meshes', mesh_name))

    # Distinct footprints: Kinect (+/-150 mm wide) vs RPLIDAR (+/-101 mm wheel width)
    assert meta['nav2_footprints']['kinect'][1] >= 0.148
    assert meta['nav2_footprints']['lidar'][1] <= 0.110

    # Verify Kinect & RPLIDAR SLAM/Nav2 profiles
    with open(os.path.join(PKG_ROOT, 'config', 'mapper_params_kinect.yaml'), 'r', encoding='utf-8') as f:
        slam_k = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
        assert slam_k['max_laser_range'] <= 5.0
        # Narrow-FOV guards against 60-90 deg false wall-swap twists
        assert slam_k['do_loop_closing'] is False
        assert slam_k['use_response_expansion'] is False
        assert slam_k['coarse_search_angle_offset'] <= 0.15
    with open(os.path.join(PKG_ROOT, 'config', 'mapper_params_lidar.yaml'), 'r', encoding='utf-8') as f:
        assert yaml.safe_load(f)['slam_toolbox']['ros__parameters']['max_laser_range'] >= 10.0

    with open(os.path.join(PKG_ROOT, 'config', 'nav2_params_kinect.yaml'), 'r', encoding='utf-8') as f:
        nav2_k = yaml.safe_load(f)
        amcl_k = nav2_k['amcl']['ros__parameters']
        assert amcl_k['laser_min_range'] >= 0.40 and amcl_k['laser_max_range'] <= 5.0
        assert amcl_k['alpha1'] <= 0.05 and amcl_k['alpha3'] <= 0.05
        assert amcl_k['z_hit'] >= 0.80
        lmap_k = nav2_k['local_costmap']['local_costmap']['ros__parameters']
        assert 'static_layer' in lmap_k['plugins']
        assert lmap_k['inflation_layer']['inflation_radius'] >= 0.45
    with open(os.path.join(PKG_ROOT, 'config', 'nav2_params_lidar.yaml'), 'r', encoding='utf-8') as f:
        amcl_l = yaml.safe_load(f)['amcl']['ros__parameters']
        assert amcl_l['laser_min_range'] <= 0.20 and amcl_l['laser_max_range'] >= 10.0

    # Verify xacro XML files are well-formed
    for rel in ('urdf/kerfus.urdf.xacro', 'urdf/kerfus_gazebo.xacro', 'urdf/cad_geometry.xacro'):
        ET.parse(os.path.join(PKG_ROOT, rel))
