"""팀 환경에서 후퇴 오차와 통신 오류를 모의한다. 실물 연결은 없다.
teamsod 후 패키지 루트에서 python3 -m pytest -q test/test_handoff.py
정상이면 추가 이동이 없고, 확인된 오차만 재접근하며 실패를 반복하지 않아야 한다.
"""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from step5_apply_sauce import handoff as h, planning
from step5_apply_sauce.sauce import new_box_preview

START = h.flakes.k.approach_points()[0]
Q = h.flakes.START_JOINTS
GRIP = new_box_preview.active_plan()[1][-2][2][-1]


@pytest.fixture
def case(monkeypatch):
    """후퇴 완료 직후 상태를 준비하고 관절각 및 TCP 검사를 실제 함수로 수행한다."""
    robot = Mock()
    robot.call.return_value = SimpleNamespace(sol_space=2, conv_posj=Q)
    robot.forward.return_value = START
    hand = Mock(holding=False, target=h.real_config.SERVICE_OPEN_MM)
    plan = SimpleNamespace(retreat=START, phases=new_box_preview.active_plan()[1])
    monkeypatch.setattr(h.time, "sleep", Mock())
    monkeypatch.setattr(h.checks, "snapshot", Mock(return_value=(Q, START)))
    monkeypatch.setattr(h.arrival, "confirm", Mock())
    return robot, hand, plan, Mock()


def test_no_correction(case):
    """이미 맞는 경우 이동과 역기구학 요청이 없다."""
    robot = case[0]
    assert h.connect(*case) == (Q, START)
    robot.start.assert_not_called()
    robot.call.assert_not_called()


@pytest.mark.parametrize("axis,delta", [(1, 1.0), (1, -0.5), (0, 0.5)])
def test_within_tolerance(case, axis, delta):
    """위치 허용 범위 안에서는 추가 이동하지 않는다."""
    pose = START.copy()
    pose[axis] += delta
    assert h.correction(case[0], pose, Q, START, GRIP) == []


@pytest.mark.parametrize("offset,joint_delta", [(2, 0.3), (3, 1.2), (0, 1.2)])
def test_short_retreat(case, offset, joint_delta):
    """위치 또는 관절각만 벗어난 경우에도 현재점에서 한 번만 정렬한다."""
    robot = case[0]
    pose = START.copy()
    pose[1] += offset
    joints = Q.copy()
    joints[0] += joint_delta
    robot.forward.side_effect = [pose, pose, START, START]
    h.checks.snapshot.side_effect = [(joints, pose)] * 3 + [(Q, START)]
    assert h.connect(*case) == (Q, START)
    robot.start.assert_called_once()
    assert "movel" in robot.start.call_args.args[0]
    h.arrival.confirm.assert_called_once()


def test_external_approach(case, monkeypatch):
    """분리된 쪽의 큰 오차에는 기존 자동 접근 검사를 사용한다."""
    pose = START.copy()
    pose[1] -= 20
    joints = Q.copy()
    joints[0] += 2
    original = Mock(return_value=[("자동 접근", "approach_line", START, Q, None)])
    monkeypatch.setattr(h.flakes, "approach", original)
    assert h.correction(case[0], pose, joints, START, GRIP) == original.return_value
    original.assert_called_once()


def test_timeout(case):
    """조회 시간 초과가 위치 오차로 해석되지 않아야 한다."""
    h.checks.snapshot.side_effect = SystemExit("응답 없음")
    with pytest.raises(SystemExit, match="응답 없음"):
        h.connect(*case)
    case[0].start.assert_not_called()
    h.checks.snapshot.assert_called_once()


def test_failed_correction(case):
    """재접근의 실행 확인 실패는 같은 명령을 다시 보내지 않는다."""
    robot = case[0]
    pose = START.copy()
    pose[1] += 2
    robot.forward.side_effect = [pose, pose, START, START]
    h.checks.snapshot.return_value = Q, pose
    h.arrival.confirm.side_effect = SystemExit("도착 미확인")
    with pytest.raises(SystemExit, match="도착 미확인"):
        h.connect(*case)
    robot.start.assert_called_once()


@pytest.mark.parametrize("issue", ["holding", "width", "busy", "unstable", "off_line"])
def test_not_clear(case, issue):
    """미개방, 상태 불안정과 통 주변 이탈을 재접근으로 우회하지 않는다."""
    robot, hand, plan, log = case
    if issue == "holding":
        hand.holding = True
    if issue == "width":
        hand.target = 35
    if issue == "busy":
        hand.check.side_effect = SystemExit("동작 중")
    if issue == "unstable":
        pose = START.copy()
        pose[1] += 0.5
        h.checks.snapshot.side_effect = [(Q, START), (Q, pose)]
    if issue == "off_line":
        pose = START.copy()
        pose[0] += 20
        pose[1] += 30
        robot.forward.return_value = pose
        h.checks.snapshot.return_value = Q, pose
    with pytest.raises(SystemExit):
        h.connect(*case)
    robot.start.assert_not_called()


def test_kinematics():
    """같은 TCP와 목표, 팔 배치, 기준 좌표계에서만 역기구학 결과를 재사용한다."""
    robot = Mock(tcp="GripperDA_v1")
    robot.call.return_value.conv_posj = Q
    calc = planning.Calculations(robot)
    for space in (2, 2, 3):
        calc.call(robot.srv.Ikin, "motion/ikin", pos=START, sol_space=space, ref=0)
    robot.tcp = "Skewer"
    calc.call(robot.srv.Ikin, "motion/ikin", pos=START, sol_space=2, ref=0)
    assert (calc.hits, calc.requests) == (1, 3)
    calc.forward(Q)
    calc.forward(Q)
    assert robot.forward.call_count == 2
