from setuptools import find_packages, setup

package_name = 'step4_pack_to_box'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cha',
    maintainer_email='dltn702600@gmail.com',
    description='Pick flipped takoyaki with the skewer and drop them at the packing table',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pack_to_box = step4_pack_to_box.run:main',
            'record_pack_poses = step4_pack_to_box.record_poses:main',
        ],
    },
)
