import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'step2_place_on_griddle'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cha',
    maintainer_email='dltn702600@gmail.com',
    description='Takoyaki pick and place with RG2 gripper (Doosan M0609)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'takoyaki_pick_and_place = step2_place_on_griddle.takoyaki_pick_and_place:main',
        ],
    },
)
