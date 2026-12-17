from setuptools import setup

setup(
    name="robot_common",
    version="0.0.0",
    packages=["robot_common"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robot_common"]),
        ("share/robot_common", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    maintainer="haji",
    maintainer_email="fugfv130@naver.com",
    description="모든 step이 함께 쓰는 공통 기능(TCP, 운전 모드, 연결, RG2, 좌표 검사, DRL, 가상 시험)",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
)
