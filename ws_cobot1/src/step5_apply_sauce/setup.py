from setuptools import setup

setup(
    name="step5_apply_sauce",
    version="0.0.0",
    packages=[
        "step5_apply_sauce",
        "step5_apply_sauce.manual_tests",
        # 가쓰오부시 통 처리
        "step5_apply_sauce.katsuobushi",
        # 소스통 경로·RG2 부품
        "step5_apply_sauce.sauce",
    ],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/step5_apply_sauce"]),
        ("share/step5_apply_sauce", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    maintainer="haji",
    description="Step 5 소스 도포와 가쓰오부시 도포 (실물)",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    # 시나리오 launch 에서 ros2 run 으로 부른다
    entry_points={
        "console_scripts": [
            "sauce = step5_apply_sauce.manual_tests.no_grip_trial:main",
        ],
    },
)
