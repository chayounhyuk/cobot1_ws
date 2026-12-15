import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'hmi_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='GItnerd-999',
    maintainer_email='jeonyuhan99@gmail.com',
    description='ROBOT KITCHEN HMI bridge for the Doosan M0609 + RG2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'real_stop_bridge = hmi_bridge.real_stop_bridge:main',
            'virtual_bridge = hmi_bridge.virtual_bridge:main',
            'stop_test_move = hmi_bridge.stop_test_move:main',
            'j1_stop_roundtrip = hmi_bridge.j1_stop_roundtrip:main',
        ],
    },
)
