import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'kerfus_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), [p for p in glob('meshes/*') if os.path.isfile(p)]),
        (os.path.join('share', package_name, 'meshes', 'parts'), glob('meshes/parts/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lemon',
    maintainer_email='lemon@kerfus.local',
    description='Autonomous mapping and traversal stack for Kerfus (ROS 2 Humble + Nav2 + Gazebo Classic 11 + RPi4)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'frontier_explorer = kerfus_nav.frontier_explorer:main',
            'area_traverser = kerfus_nav.area_traverser:main',
            'serial_diff_drive = kerfus_nav.serial_diff_drive:main',
            'kinect_driver = kerfus_nav.kinect_driver:main',
            'save_map = kerfus_nav.save_map:main',
            'import_cad = kerfus_nav.import_cad:main',
            'map_editor = kerfus_nav.map_editor:main',
            'voice_navigator = kerfus_nav.voice_navigator:main',
            'quick_start = kerfus_nav.quick_start:main',
        ],
    },
)
