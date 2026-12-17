from setuptools import find_packages, setup

package_name = 'step3_flip_with_awl'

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
    description='송곳 집기와 타코야끼 뒤집기 시험',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'step3_run = step3_flip_with_awl.run_all:main',
            'roll_flip = step3_flip_with_awl.manual_tests.roll_trial:main',
            'record_roll_targets = step3_flip_with_awl.tools.record_roll_targets:main',
            'record_tcp_check = step3_flip_with_awl.tools.record_tcp_check:main',
        ],
    },
)
