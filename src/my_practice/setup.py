import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'my_practice'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cha',
    maintainer_email='dltn702600@gmail.com',
    description='Takoyaki pick and place with RG2 gripper (Doosan M0609)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'takoyaki_grip_pnp = my_practice.takoyaki_grip_pnp:main',
        ],
    },
)
