import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'step6_turn_gas_on_off'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cha',
    maintainer_email='dltn702600@gmail.com',
    description='Turn the gas burner on and off (Doosan M0609 + RG2)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gas_knob = step6_turn_gas_on_off.gas_knob:main',
        ],
    },
)
