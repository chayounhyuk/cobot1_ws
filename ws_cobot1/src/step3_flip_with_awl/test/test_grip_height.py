"""그립 높이 시험 흐름 (모의 로봇, ROS 없음)."""
from unittest.mock import Mock

import pytest

from step3_flip_with_awl.manual_tests import grip_height_trial as t
from step3_flip_with_awl.pick import runner
from step3_flip_with_awl.pick.config import HOME, P_GRIP, P_HOME, target_pose


def test_programs():
    code = t.programs(1)
    assert "down = posx(272.47, 223.52, 62.02, 41.32, -178.57, 41.61)" in code["descend"]
    assert "set_digital_output" not in "".join(code.values())
    assert t.ABOVE == [272.47, 223.52, P_HOME[2], 41.32, -178.57, 41.61]


@pytest.mark.parametrize("keys", [["", ""], ["q"], ["", "q"], ["x", "", "q"]])
def test_trial_waits_for_enter(monkeypatch, keys):
    """Enter 전에는 하강하지 않고, 잡은 뒤 Enter 일 때만 상승한다."""
    monkeypatch.setattr(runner.time, "sleep", Mock())
    robot = Mock()
    robot.call.return_value.robot_system = 0
    robot.get_mode.return_value = 1
    order = []
    robot.gripper.side_effect = lambda c: order.append(c)
    code = t.programs(1)
    names = {v: k for k, v in code.items()}
    robot.start.side_effect = lambda c: order.append(names[c])
    stops = iter([(HOME, P_HOME), ([0] * 6, t.ABOVE), ([0] * 6, P_GRIP), ([0] * 6, target_pose(None))])
    robot.wait_stopped.side_effect = lambda rec: next(stops)
    monkeypatch.setattr(runner, "read_pose", Mock(return_value=([0] * 6, [0] * 6)))
    monkeypatch.setattr("builtins.input", Mock(side_effect=keys))
    t.trial(robot, 1)
    moves = [o for o in order if o in code]
    if keys == ["q"]:
        assert moves == ["home", "approach"]
    elif "q" in keys:
        assert moves == ["home", "approach", "descend"] and order[-1] == "240"
    else:
        assert moves == ["home", "approach", "descend", "lift"]
    assert order.index("450") < order.index("approach")
