"""모듈 분리 후 독립 실행을 검사한다.
팀 환경에서 패키지 루트에서 python3 -m pytest test/test_roll_modules.py 실행.
ROS 없이 모의 응답만 사용한다.
"""
import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

from step3_flip_with_awl.roll import runner


def test_preflight_rejects_bad_start():
    """시작 관절각이 잘못되면 제어기에 묻기 전에 중단한다."""
    robot = Mock()
    with pytest.raises(SystemExit):
        runner.preflight(robot, [0, 0, 0, 0, float("nan"), 0], "T1-0")
    robot.call.assert_not_called()
    robot.start.assert_not_called()


def test_roll_imports():
    """새 프로세스에서 ROLL 을 읽어도 ROS 에 연결하거나 다른 시험 모듈을 불러오지 않아야 한다."""
    code = """
import sys
from step3_flip_with_awl import roll
from step3_flip_with_awl.roll import config
for name in config.ORDER:
    assert roll.build(config.plan(name))
assert 'rclpy' not in sys.modules
assert 'step3_flip_with_awl.flip' not in sys.modules
assert 'step3_flip_with_awl.takoyaki_flip' not in sys.modules
"""
    subprocess.run([sys.executable, "-B", "-c", code], check=True, cwd=Path(__file__).parents[1])
