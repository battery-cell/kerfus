#!/usr/bin/env python3
"""Launch the Kerfus Tkinter Quick Start Wizard directly from the repo root.

How this script works
---------------------
This is a thin convenience wrapper so you can launch the Quick Start GUI from
the repository root without first sourcing ROS 2 or installing `kerfus_nav`
into your Python environment. It prepends `ros2_ws/src/kerfus_nav` to
`sys.path` and immediately delegates to `kerfus_nav.quick_start.main()`,
forwarding any CLI arguments (such as `--maps-dir`).

Usage:
  ./quick_start.py [--maps-dir DIR]
  python3 quick_start.py [--maps-dir DIR]
"""

import os
import sys

# --- Package Path Setup ---
# Add the ROS 2 package source directory so `kerfus_nav` can be imported even
# when the workspace has not been built or sourced yet.
_REPO_ROOT = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.join(_REPO_ROOT, 'ros2_ws', 'src', 'kerfus_nav')
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from kerfus_nav.quick_start import main  # noqa: E402


# --- CLI Entrypoint ---
if __name__ == '__main__':
    raise SystemExit(main())
