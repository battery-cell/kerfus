#!/usr/bin/env python3
"""Sensor auto-detection and profile selection for interchangeable Kinect 360 / RPLIDAR A1M8."""

import glob
import os
from typing import Optional, Tuple

import yaml

# Microsoft Xbox 360 Kinect v1 (Model 1414 & 1473) USB Vendor/Product IDs
KINECT_USB_VENDOR = '045e'
KINECT_USB_PRODUCTS = frozenset({'02ae', '02b0', '02ad', '02bf', '02c2', '02be'})


def detect_usb_sensor(
    sys_usb_root: str = '/sys/bus/usb/devices',
    dev_dir: str = '/dev',
) -> Optional[str]:
    """Probe connected USB devices to detect whether Xbox 360 Kinect or RPLIDAR is attached.

    Returns ``'kinect'``, ``'lidar'``, or ``None`` if neither can be positively identified.
    """
    if os.path.isdir(sys_usb_root):
        for vendor_path in glob.glob(os.path.join(sys_usb_root, '*', 'idVendor')):
            dev_path = os.path.dirname(vendor_path)
            prod_path = os.path.join(dev_path, 'idProduct')
            try:
                with open(vendor_path, 'r', encoding='utf-8') as f:
                    vid = f.read().strip().lower()
                with open(prod_path, 'r', encoding='utf-8') as f:
                    pid = f.read().strip().lower()
            except OSError:
                continue
            if vid == KINECT_USB_VENDOR and pid in KINECT_USB_PRODUCTS:
                return 'kinect'

    # Check persistent udev symlink created by 99-kerfus-usb.rules for RPLIDAR A1M8
    if os.path.exists(os.path.join(dev_dir, 'kerfus_lidar')):
        return 'lidar'

    return None


def resolve_sensor_type(
    pkg_share: str,
    requested: str = 'auto',
    probe_usb: bool = False,
    sys_usb_root: str = '/sys/bus/usb/devices',
    dev_dir: str = '/dev',
) -> str:
    """Resolve active sensor type (``'kinect'`` or ``'lidar'``).

    Resolution order:
      1. Explicit override (``requested`` is ``'kinect'`` or ``'lidar'``).
      2. Live USB detection when ``probe_usb=True`` (real hardware mode).
      3. ``sensor_type`` field in ``config/cad_metadata.yaml``.
      4. Default ``'kinect'``.
    """
    req = (requested or 'auto').strip().lower()
    if req in ('kinect', 'lidar'):
        return req

    if probe_usb:
        detected = detect_usb_sensor(sys_usb_root=sys_usb_root, dev_dir=dev_dir)
        if detected in ('kinect', 'lidar'):
            return detected

    meta_path = os.path.join(pkg_share, 'config', 'cad_metadata.yaml')
    if os.path.isfile(meta_path):
        try:
            with open(meta_path, 'r', encoding='utf-8') as f:
                meta = yaml.safe_load(f) or {}
            st = str(meta.get('sensor_type', '')).strip().lower()
            if st in ('kinect', 'lidar'):
                return st
        except Exception:
            pass

    return 'kinect'


def resolve_sensor_config_paths(pkg_share: str, sensor_type: str) -> Tuple[str, str]:
    """Return ``(nav2_params_path, slam_params_path)`` tailored to ``sensor_type``."""
    st = (sensor_type or 'kinect').strip().lower()
    cfg_dir = os.path.join(pkg_share, 'config')

    nav2_cand = os.path.join(cfg_dir, f'nav2_params_{st}.yaml')
    nav2_path = nav2_cand if os.path.isfile(nav2_cand) else os.path.join(cfg_dir, 'nav2_params.yaml')

    slam_cand = os.path.join(cfg_dir, f'mapper_params_{st}.yaml')
    slam_path = (
        slam_cand
        if os.path.isfile(slam_cand)
        else os.path.join(cfg_dir, 'mapper_params_online_async.yaml')
    )
    return nav2_path, slam_path
