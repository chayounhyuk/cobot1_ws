"""꼬치 집기 오프라인 검증. Python과 pytest만 필요하고 ROS와 로봇은 사용하지 않는다.

패키지 루트에서 python3 -m pytest -q test/test_pick.py 실행.
기존 DRL 일치, 잘못된 입력 및 전송 차단, 시간 분석 결과가 모두 통과해야 한다.
"""
from hashlib import sha256
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from takoyaki.skewer_pick import build_drl_code
from takoyaki.pick import runner
from takoyaki.pick.config import HOME, P_GRIP, P_HOME, TCP_NAME, target_pose
from takoyaki.pick.timing import analyze


def test_original_drl():
    """수정 전 생성한 60가지 DRL의 전체 지문과 비교한다."""
    digest = sha256()
    for speed in (1, 1.5, 3, 4, 5):
        for clearance in (10, 15, 20):
            for lift in (None, 0, 30, 147.11):
                code = build_drl_code(lift, speed, clearance)
                digest.update(code.encode())
    assert digest.hexdigest() == '97945906b7f5cb3154c3f220c06a285a26f1e11fd736c0086a1b38cf023be9cb'


def test_targets():
    """기본 높이와 지정한 거리의 차이, 잘못된 설정 거부를 확인한다."""
    assert target_pose(None)[2] == P_HOME[2]
    assert target_pose(0) == P_GRIP
    assert target_pose(30)[2] == P_GRIP[2] + 30
    for lift in (-1, 147.12, float('nan')):
        with pytest.raises(ValueError):
            build_drl_code(lift)
    with pytest.raises(ValueError):
        build_drl_code(scale=2)
    with pytest.raises(ValueError):
        build_drl_code(clearance_speed=25)


def test_pose_checks():
    """거치대 근처에서 잘못된 자세, 홈 정지와 오류 좌표를 거부한다."""
    joints = [0] * 6
    assert runner.check_start(HOME, P_HOME) == '홈 도착 상태'
    assert runner.check_start(joints, P_GRIP).startswith('거치대')
    bad = P_GRIP.copy()
    bad[0] += 2
    with pytest.raises(SystemExit):
        runner.check_start(joints, bad)
    with pytest.raises(SystemExit):
        runner.check_result(HOME, P_GRIP, P_GRIP)
    for x in (float('nan'), P_GRIP[0] + 2):
        bad[0] = x
        with pytest.raises(SystemExit):
            runner.check_result(joints, bad, P_GRIP)


def test_timing():
    """측정 범위 밖의 행과 짧은 움직임을 빼고 손가락 기록을 따로 집계한다."""
    rows = []
    for i in range(-1, 6):
        rows.append([i / 20] + [0] * 6 + [-1] * 6 + [i / 100])
    count, arm, fingers = analyze(rows, 0, 0.2)
    assert count == 5
    assert arm == [(0, 0.2)]
    assert fingers == [(0.05, 0.2)]
    assert analyze(rows, 0, 0.05) == (2, [], [])


@pytest.mark.parametrize("action", ["cancel", "tcp", "changed", "run", "busy", "manual", "timing"])
def test_submit(monkeypatch, action):
    """통신을 가짜 응답으로 대체해 전송 횟수, 자세 재확인과 자원 정리를 검증한다."""
    ros = Mock()
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    monkeypatch.setitem(sys.modules, "dsr_msgs2", SimpleNamespace(srv=Mock()))
    monkeypatch.setattr(runner.time, "sleep", Mock())
    monkeypatch.setattr("builtins.input", Mock(return_value="NO" if action == "cancel" else "GO"))
    poses = [(HOME, P_HOME), (HOME, P_HOME)]
    if action == "changed":
        poses[1] = ([0] * 6, P_GRIP)
    if action == "timing":
        poses.append((HOME, P_HOME))
    poses.append(([0] * 6, target_pose(None)))
    monkeypatch.setattr(runner, "read_pose", Mock(side_effect=poses))
    recorder = Mock()
    monkeypatch.setattr("takoyaki.pick.timing.PickTiming", recorder)
    states = [1, 0, 1]
    if action == "timing":
        states.insert(0, 1)
    if action == "busy":
        states[0] = 0
    sent = []

    def respond(self, service, path, **values):
        """서비스 경로별로 모의 응답을 반환하고 전송 요청만 기록한다."""
        if path == "drl/drl_start":
            sent.append(values)
        if path == "drl/get_drl_state":
            return SimpleNamespace(drl_state=states.pop(0))
        return SimpleNamespace(info=TCP_NAME, robot_state=1, robot_mode=int(action != "manual"))

    monkeypatch.setattr(runner.PickRobot, "call", respond)
    if action in ("changed", "busy", "manual"):
        with pytest.raises(SystemExit):
            runner.submit("test", TCP_NAME)
    else:
        runner.submit("test", TCP_NAME, tcp_only=action == "tcp", timing=action == "timing")
    if action in ("run", "timing"):
        assert sent == [dict(robot_system=0, code="test")]
    else:
        assert sent == []
    if action == "timing":
        recorder.return_value.save.assert_called_once()
    ros.create_node.return_value.destroy_node.assert_called_once()
