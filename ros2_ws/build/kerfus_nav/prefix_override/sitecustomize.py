import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/lemon/freecadprojects/kerfus/ros2_ws/install/kerfus_nav'
