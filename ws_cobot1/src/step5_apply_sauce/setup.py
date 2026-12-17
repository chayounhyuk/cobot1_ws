from setuptools import setup

setup(
    name="step5_apply_sauce",
    version="0.0.0",
    packages=[
        "step5_apply_sauce",
        "step5_apply_sauce.manual_tests",
        # 가쓰오부시 통 처리 (2026-12-17 katsuobushi*.py 4개를 묶음)
        "step5_apply_sauce.katsuobushi",
        # 소스통 경로·RG2 부품(옛 step5_apply_sauce에서 실물 성공 경로에 필요한 모듈만 옮김)
        "step5_apply_sauce.sauce",
        # 가상 로봇(teamsodvir) 재생 부품
        "step5_apply_sauce.virtual",
    ],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/step5_apply_sauce"]),
        ("share/step5_apply_sauce", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    maintainer="haji",
    maintainer_email="fugfv130@naver.com",
    description="Step 5 소스 도포와 가쓰오부시 도포의 실물·가상 실행",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    # 2026-12-16 (cha): 시나리오 launch 에서 ros2 run 으로 부르려고 등록 (setup.cfg 도 같이 추가)
    entry_points={
        "console_scripts": [
            "sauce = step5_apply_sauce.manual_tests.no_grip_trial:main",
        ],
    },
)
