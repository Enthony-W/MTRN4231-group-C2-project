from glob import glob

from setuptools import setup

package_name = 'fastener_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.npz')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Hex screw / hex bolt / washer detection with a Qt GUI',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'video_source = fastener_detector.video_source_node:main',
            'detector = fastener_detector.detector_node:main',
            'gui = fastener_detector.gui_node:main',
            'localiser = fastener_detector.localiser_node:main',
            'tray_localiser = fastener_detector.tray_localiser_node:main',
            'locate_tray = fastener_detector.tray_localiser_node:image_main',
            'bin_tags = fastener_detector.bin_tag_node:main',
            'sim_wrist_camera = fastener_detector.sim_wrist_camera_node:main',
            'workspace_guard = fastener_detector.workspace_guard_node:main',
        ],
    },
)
