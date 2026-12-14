from setuptools import find_packages, setup

package_name = 'takoyaki'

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
    maintainer='haji',
    maintainer_email='fugfv130@naver.com',
    description='Doosan M0609 RG2 skewer pick',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'skewer_pick = takoyaki.skewer_pick:main',
        ],
    },
)
