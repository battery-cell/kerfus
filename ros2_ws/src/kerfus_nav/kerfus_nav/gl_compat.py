"""OpenGL / GLX compatibility helpers for Kerfus ROS 2 launch files.

After an Ubuntu/Debian NVIDIA driver upgrade (before rebooting), the running
kernel still has the previous ``nvidia`` kernel module loaded while userspace
``libGLX_nvidia.so`` has already been updated. When that happens, every GLX
client (``gzserver``, ``gzclient``, ``rviz2``) fails to create an OpenGL
context with ``BadValue (X_GLXCreateContext)``.

This module detects that exact version mismatch in <1 ms (without spawning any
subprocesses) and returns ROS 2 launch actions that temporarily fall back to
Mesa software rendering (``llvmpipe``) until the system is rebooted and the
kernel/userspace versions match again.
"""

import os
import re
from typing import Iterable, List, Optional, Tuple

DEFAULT_PROC_NVIDIA_VERSION = '/proc/driver/nvidia/version'
DEFAULT_GLX_LIB_DIRS = (
    '/usr/lib/x86_64-linux-gnu',
    '/usr/lib/aarch64-linux-gnu',
    '/usr/lib64',
    '/usr/lib',
)

_KERNEL_VER_RE = re.compile(r'Kernel Module\s+([0-9]+(?:\.[0-9]+)+)')
_LIB_VER_RE = re.compile(r'libGLX_nvidia\.so\.([0-9]+(?:\.[0-9]+)+)$')


def detect_nvidia_glx_mismatch(
    proc_version_path: str = DEFAULT_PROC_NVIDIA_VERSION,
    lib_dirs: Iterable[str] = DEFAULT_GLX_LIB_DIRS,
) -> Optional[Tuple[str, str]]:
    """Return ``(kernel_version, userspace_version)`` if NVIDIA GLX versions differ.

    Returns ``None`` on non-NVIDIA systems, when versions match, or when either
    version cannot be determined.
    """
    if not os.path.isfile(proc_version_path):
        return None
    try:
        with open(proc_version_path, 'r', encoding='utf-8', errors='ignore') as f:
            proc_text = f.read()
    except OSError:
        return None

    k_match = _KERNEL_VER_RE.search(proc_text)
    if not k_match:
        return None
    kernel_ver = k_match.group(1)

    userspace_ver = None
    for lib_dir in lib_dirs:
        cand = os.path.join(lib_dir, 'libGLX_nvidia.so.0')
        if os.path.exists(cand):
            real_name = os.path.basename(os.path.realpath(cand))
            u_match = _LIB_VER_RE.search(real_name)
            if u_match:
                userspace_ver = u_match.group(1)
                break

    if not userspace_ver or kernel_ver == userspace_ver:
        return None
    return (kernel_ver, userspace_ver)


def gl_fallback_launch_actions() -> List[object]:
    """Return ROS 2 launch actions enabling Mesa software GL if NVIDIA GLX is mismatched."""
    if (
        '__GLX_VENDOR_LIBRARY_NAME' in os.environ
        or 'LIBGL_ALWAYS_SOFTWARE' in os.environ
    ):
        return []

    mismatch = detect_nvidia_glx_mismatch()
    if not mismatch:
        return []

    kernel_ver, userspace_ver = mismatch
    from launch.actions import LogInfo, SetEnvironmentVariable

    return [
        LogInfo(
            msg=(
                f'[kerfus_nav] NVIDIA kernel/userspace GLX version mismatch detected '
                f'(kernel {kernel_ver} != userspace {userspace_ver}); '
                f'falling back to Mesa software OpenGL until reboot.'
            )
        ),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'mesa'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
    ]
