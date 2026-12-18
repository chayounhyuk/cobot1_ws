from glob import glob

from setuptools import find_packages, setup

package_name = 'takoyaki_scenario'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cha',
    maintainer_email='dltn702600@gmail.com',
    description='Run the takoyaki steps in sequence (gas on, brush oil, place, flip, pack)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wait_driver = takoyaki_scenario.wait_driver:main',
        ],
    },
)
