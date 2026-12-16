"""꼬치 집기 오프라인 검증. Python과 pytest만 필요하고 ROS와 로봇은 사용하지 않는다.

패키지 루트에서 python3 -m pytest -q test/test_pick.py 실행.
기존 DRL 일치, 잘못된 입력 및 전송 차단, 시간 분석 결과가 모두 통과해야 한다.
"""
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from step3_flip_with_awl.skewer_pick import build_steps, describe_steps, parse_options
from step3_flip_with_awl.pick.drl import Step
from step3_flip_with_awl.pick import runner
from step3_flip_with_awl.pick.config import HOME, P_GRIP, P_HOME, TCP_NAME, target_pose
from step3_flip_with_awl.pick.timing import analyze


def test_default_lift(monkeypatch):
    """옵션을 생략하면 실물 시험 경로와 같고 최종 XYZ와 자세도 일치해야 한다."""
    monkeypatch.setattr(sys, "argv", ["skewer_pick"])
    args, steps = parse_options()
    assert args.lift_mm == 304.43
    assert steps == build_steps() == build_steps(304.43)
    assert target_pose() == pytest.approx([272.47, 223.52, 366.45, 41.32, -178.57, 41.61])
    assert "up = posx(272.47, 223.52, 366.45, 41.32, -178.57, 41.61)" in steps[-1].value


@pytest.mark.parametrize("lift", [None, 0, 30, 304.43])
def test_modbus_steps(lift):
    """Modbus 단계: 홈 → 열기 → 접근·하강 → 닫기 → 상승. DO 명령이 없다."""
    steps = build_steps(lift)
    kinds = [(s.kind, s.value if s.kind == "grip" else s.check) for s in steps]
    expected = [("drl", "home"), ("grip", "open"), ("drl", "grip"), ("grip", "close")]
    if lift != 0:
        expected.append(("drl", None))
    assert kinds == expected
    code = "".join(s.value for s in steps if s.kind == "drl")
    assert "set_digital_output" not in code
    assert "down = posx(272.47, 223.52, 62.02, 41.32, -178.57, 41.61)" in code
    assert "movej(posj(0, 0, 90, 0, 90, 0)" in code
    assert "그리퍼 닫기 240" in describe_steps(steps)


@pytest.mark.parametrize("case", ["ok", "at_home", "not_home", "miss_grip", "lift0"])
def test_run_steps(monkeypatch, case):
    """그리퍼는 홈 도착 후에만 열고, 파지점 도착 후에만 닫으며, 열 때 힘을 0 → 40 N 으로 맞춘다."""
    monkeypatch.setattr(runner.time, "sleep", Mock())
    robot = Mock()
    order = []
    robot.gripper.side_effect = lambda cmd: order.append(cmd)
    robot.start.side_effect = lambda code: order.append("drl")
    start = (HOME, P_HOME) if case == "at_home" else ([0] * 6, P_GRIP)
    monkeypatch.setattr(runner, "read_pose", Mock(return_value=start))
    home = ([0] * 6, P_GRIP) if case == "not_home" else (HOME, P_HOME)
    grip = ([1] * 6, P_HOME) if case == "miss_grip" else ([1] * 6, P_GRIP)
    robot.wait_stopped.side_effect = [home, grip] if case != "at_home" else [grip]
    lift = 0 if case == "lift0" else 100
    steps = build_steps(lift)
    if case in ("not_home", "miss_grip"):
        with pytest.raises(SystemExit):
            runner.run_steps(robot, steps, target_pose(lift), None)
    else:
        if case == "lift0":
            monkeypatch.setattr(runner, "check_result", Mock())
        runner.run_steps(robot, steps, target_pose(lift), None)
    force = ["d"] * 16 + ["i"] * 16
    if case == "not_home":
        assert order == ["drl"]
    elif case == "miss_grip":
        assert order == ["drl", "450", *force, "drl"]
    elif case == "at_home":
        assert order == ["450", *force, "drl", "240", "drl"]
    elif case == "lift0":
        assert order == ["drl", "450", *force, "drl", "240"]
        runner.check_result.assert_called_once()
    else:
        assert order == ["drl", "450", *force, "drl", "240", "drl"]
        robot.wait_for_finish.assert_called_once_with(target_pose(lift), None)


def test_targets():
    """기본 높이와 지정한 거리의 차이, 잘못된 설정 거부를 확인한다."""
    assert target_pose(None)[2] == P_HOME[2]
    assert target_pose(0) == P_GRIP
    assert target_pose(30)[2] == P_GRIP[2] + 30
    for lift in (-1, 154.44, float('nan')):
        with pytest.raises(ValueError):
            build_steps(lift)
    with pytest.raises(ValueError):
        build_steps(scale=2)
    with pytest.raises(ValueError):
        build_steps(clearance_speed=25)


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


@pytest.mark.parametrize("action", ["tcp", "changed", "run", "busy", "manual", "timing"])
def test_submit(monkeypatch, action):
    """통신을 가짜 응답으로 대체해 전송 횟수, 자세 재확인과 자원 정리를 검증한다."""
    ros = Mock()
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    monkeypatch.setitem(sys.modules, "dsr_msgs2", SimpleNamespace(srv=Mock()))
    monkeypatch.setattr(runner.time, "sleep", Mock())
    monkeypatch.setattr("builtins.input", Mock(side_effect=AssertionError("PICK 입력 대기")))
    poses = [(HOME, P_HOME), (HOME, P_HOME)]
    if action == "changed":
        poses[1] = ([0] * 6, P_GRIP)
    if action == "timing":
        poses.append((HOME, P_HOME))
    poses.append(([0] * 6, target_pose(100)))
    monkeypatch.setattr(runner, "read_pose", Mock(side_effect=poses))
    recorder = Mock()
    monkeypatch.setattr("step3_flip_with_awl.pick.timing.PickTiming", recorder)
    states = [1, 0, 1]
    if action == "timing":
        states.insert(0, 1)
    if action == "busy":
        states[0] = 0
    sent = []

    state = {"tcp": TCP_NAME, "tool": "Tool Weight", "mode": int(action != "manual")}

    def respond(self, service, path, **values):
        """서비스 경로별로 모의 응답을 반환하고 전송 요청, TCP·Tool·모드 변경을 기록한다."""
        if path == "drl/drl_start":
            sent.append(values)
        if path == "drl/get_drl_state":
            return SimpleNamespace(drl_state=states.pop(0) if states else 1)
        if path == "system/set_robot_mode":
            state["mode"] = values["robot_mode"]
        if path == "tcp/set_current_tcp":
            state["tcp"] = values["name"]
        if path == "tool/set_current_tool":
            state["tool"] = values["name"]
        if path == "tool/get_current_tool":
            return SimpleNamespace(info=state["tool"])
        return SimpleNamespace(info=state["tcp"], robot_state=1, robot_mode=state["mode"])

    monkeypatch.setattr(runner.PickRobot, "call", respond)
    if action in ("changed", "busy", "manual"):
        with pytest.raises(SystemExit):
            runner.submit("test", TCP_NAME, 100)
    else:
        runner.submit("test", TCP_NAME, 100, tcp_only=action == "tcp", timing=action == "timing")
    if action in ("run", "timing"):
        assert sent == [dict(robot_system=0, code="test")]
        # 집기 완료 후 송곳 끝 TCP 와 송곳 무게 Tool 로 바뀌고 자동 모드로 돌아온다.
        assert state == {"tcp": "Skewer", "tool": "Skewer_Weight", "mode": 1}
    else:
        assert sent == []
        if action == "tcp":
            assert state == {"tcp": TCP_NAME, "tool": "Tool Weight", "mode": 1}
    if action == "timing":
        recorder.return_value.save.assert_called_once()
    ros.create_node.return_value.destroy_node.assert_called_once()


@pytest.mark.parametrize("case", ["ok", "virtual", "wrong_tcp", "cancel", "miss", "tcp_only"])
def test_high_submit(monkeypatch, case):
    """모의 제어기로 기본 PICK의 시작 TCP 준비와 도착 검사 후 TCP를 바꾸지 않는지 확인한다."""
    ros = Mock()
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    robot = Mock()
    monkeypatch.setattr(runner, "PickRobot", Mock(return_value=robot))
    robot.call.return_value.robot_system = int(case == "virtual")
    robot.get_mode.return_value = 1
    robot.confirm_execution.return_value = (None, None) if case == "cancel" else ("home", HOME)
    if case == "wrong_tcp":
        robot.check_controller.side_effect = SystemExit("TCP 불일치")
    if case == "miss":
        robot.wait_for_finish.side_effect = SystemExit("목표 불일치")
    code = build_steps()
    # 단계 실행은 test_run_steps 에서 따로 검사한다. 여기서는 마지막 도착 확인만 흉내 낸다.
    monkeypatch.setattr(runner, "run_steps", lambda rb, steps, target, rec: rb.wait_for_finish(target, rec))
    if case in ("virtual", "wrong_tcp", "miss"):
        with pytest.raises(SystemExit):
            runner.submit(code, TCP_NAME)
    else:
        runner.submit(code, TCP_NAME, tcp_only=case == "tcp_only")
    if case in ("ok", "miss"):
        robot.wait_for_finish.assert_called_once_with(target_pose(), None)
    else:
        robot.wait_for_finish.assert_not_called()
    methods = [entry[0] for entry in robot.method_calls]
    if case == "ok":
        # 도착 확인 뒤에만 Skewer / Skewer_Weight 로 바꾼다.
        robot.change_tcp.assert_called_once()
        assert methods.index("wait_for_finish") < methods.index("change_tcp")
        assert robot.tcp == "Skewer" and robot.tool == "Skewer_Weight"
    else:
        robot.change_tcp.assert_not_called()
    if case == "virtual":
        robot.prepare_tcp.assert_not_called()
    else:
        robot.prepare_tcp.assert_called_once()
    if case == "ok":
        assert methods.index("prepare_tcp") < methods.index("check_controller") < methods.index("confirm_execution")
    ros.create_node.return_value.destroy_node.assert_called_once()


@pytest.mark.parametrize("case", ["ready", "skewer", "busy", "manual", "failed", "timeout", "wrong", "restore"])
def test_default_start_tcp(monkeypatch, case):
    """기본 PICK의 실행 전 TCP 선택과 자동 복귀를 모의하고 실패 시 전송 차단을 확인한다."""
    monkeypatch.setitem(sys.modules, "rclpy", Mock())
    monkeypatch.setitem(sys.modules, "dsr_msgs2", SimpleNamespace(srv=Mock()))
    monkeypatch.setattr(runner.time, "sleep", Mock())
    active = TCP_NAME if case == "ready" else "Skewer"
    mode = 0 if case == "manual" else 1
    selected = []
    modes = []

    def respond(self, service, path, **fields):
        """모의 제어기의 TCP와 운전 모드를 기록하고 허용하지 않은 요청은 거부한다."""
        nonlocal active, mode, tool
        if path == "system/get_robot_system":
            return SimpleNamespace(robot_system=0)
        if path == "drl/get_drl_state":
            return SimpleNamespace(drl_state=0 if case == "busy" else 1)
        if path == "system/get_robot_state":
            return SimpleNamespace(robot_state=1)
        if path == "system/get_robot_mode":
            return SimpleNamespace(robot_mode=mode)
        if path == "system/set_robot_mode":
            modes.append(fields["robot_mode"])
            if case != "restore" or fields["robot_mode"] == 0:
                mode = fields["robot_mode"]
            return
        if path == "tcp/get_current_tcp":
            return SimpleNamespace(info=active)
        if path == "tcp/set_current_tcp":
            assert mode == 0
            selected.append(fields["name"])
            if case in ("failed", "timeout"):
                raise SystemExit("응답 없음" if case == "timeout" else "요청 실패")
            if case != "wrong":
                active = fields["name"]
            return
        if path == "tool/get_current_tool":
            return SimpleNamespace(info=tool)
        if path == "tool/set_current_tool":
            assert mode == 0
            tool = fields["name"]
            return
        pytest.fail(path)

    tool = "Tool Weight" if case == "ready" else "Skewer_Weight"
    monkeypatch.setattr(runner.PickRobot, "call", respond)
    confirm = Mock(return_value=(None, None))
    monkeypatch.setattr(runner.PickRobot, "confirm_execution", confirm)
    if case in ("ready", "skewer"):
        runner.submit("test", TCP_NAME)
        confirm.assert_called_once_with(target_pose(), require_go=False)
        assert active == TCP_NAME and mode == 1 and tool == "Tool Weight"
    else:
        with pytest.raises(SystemExit):
            runner.submit("test", TCP_NAME)
        confirm.assert_not_called()
    if case in ("ready", "busy", "manual"):
        assert selected == modes == []
    else:
        assert selected == [TCP_NAME]
        assert modes == [0, 1]


def test_pick_preview(monkeypatch):
    """정식 PICK 인자 생략 시 로봇에 연결하거나 입력을 기다리지 않는다."""
    from step3_flip_with_awl import skewer_pick
    submit = Mock()
    monkeypatch.setattr(runner, "submit", submit)
    monkeypatch.setattr(sys, "argv", ["skewer_pick"])
    monkeypatch.setattr("builtins.input", Mock(side_effect=AssertionError("입력 대기")))
    skewer_pick.main()
    submit.assert_not_called()


def test_separate_pick_trial_cancel(monkeypatch):
    """별도 시험의 기본 확인 절차는 GO가 아니면 취소한다."""
    robot = Mock()
    monkeypatch.setattr(runner, "read_pose", Mock(return_value=(HOME, P_HOME)))
    monkeypatch.setattr("builtins.input", Mock(return_value="NO"))
    assert runner.PickRobot.confirm_execution(robot, target_pose()) == (None, None)
    robot.start.assert_not_called()
