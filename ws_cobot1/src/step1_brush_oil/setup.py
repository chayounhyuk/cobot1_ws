from setuptools import find_packages, setup

package_name = 'step1_brush_oil'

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
    description='열판 기름칠 경로와 붓질 시험',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 2026-12-16 (cha): 시나리오 launch 에서 ros2 run 으로 부르려고 등록
            'brush_oil = step1_brush_oil.manual_tests.brush_oil_real_trial:main',
        ],
    },
)
