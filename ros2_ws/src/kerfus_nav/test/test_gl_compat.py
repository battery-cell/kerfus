"""Unit tests for NVIDIA kernel/userspace GLX mismatch detection."""

import os

from kerfus_nav.gl_compat import detect_nvidia_glx_mismatch


def test_detect_mismatch_when_versions_differ(tmp_path):
    proc_file = tmp_path / 'version'
    proc_file.write_text(
        'NVRM version: NVIDIA UNIX x86_64 Kernel Module  580.178.04  Tue Jul  7 12:38:21 UTC 2026\n',
        encoding='utf-8',
    )
    lib_dir = tmp_path / 'libs'
    lib_dir.mkdir()
    real_lib = lib_dir / 'libGLX_nvidia.so.580.196.07'
    real_lib.write_text('', encoding='utf-8')
    os.symlink(real_lib.name, lib_dir / 'libGLX_nvidia.so.0')

    assert detect_nvidia_glx_mismatch(str(proc_file), [str(lib_dir)]) == (
        '580.178.04',
        '580.196.07',
    )


def test_no_mismatch_when_versions_match(tmp_path):
    proc_file = tmp_path / 'version'
    proc_file.write_text(
        'NVRM version: NVIDIA UNIX x86_64 Kernel Module  580.196.07  Tue Jul  7 12:38:21 UTC 2026\n',
        encoding='utf-8',
    )
    lib_dir = tmp_path / 'libs'
    lib_dir.mkdir()
    real_lib = lib_dir / 'libGLX_nvidia.so.580.196.07'
    real_lib.write_text('', encoding='utf-8')
    os.symlink(real_lib.name, lib_dir / 'libGLX_nvidia.so.0')

    assert detect_nvidia_glx_mismatch(str(proc_file), [str(lib_dir)]) is None


def test_no_mismatch_without_nvidia_driver(tmp_path):
    assert detect_nvidia_glx_mismatch(str(tmp_path / 'missing'), [str(tmp_path)]) is None
