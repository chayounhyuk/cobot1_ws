"""실물용 통합 코드(execution.cycle, 기본 NoGripHand 판정)를 모의 서비스로 실행해 DRL, TCP, 개방 순서와 중단을 확인한다.
teamsod 후 패키지 루트에서 python3 -m pytest -q test/test_integration.py
실물 연결을 하지 않는다. 검사에서는 쓰기가 없고 실행에서는 두 공정이 한 번 이어져야 한다.
"""
from unittest.mock import Mock

import pytest
from robot_common.poses import HOME, P_HOME
from step5_apply_sauce.sauce import box_140_short, real_config, real_rg2
from step5_apply_sauce import execution as run, planning


@pytest.fixture
def rig(monkeypatch):
    """실제 소스 목표와 축약한 가쓰오부시 경로를 사용하고 장치 응답만 모의한다."""
    robot = Mock(tcp=run.config.GRIP_TCP, clients={})
    robot.node.count_services.return_value = 1
    robot.forward.return_value = run.flakes.k.approach_points()[0]
    robot.width = real_config.SERVICE_OPEN_MM
    robot.pos = run.flakes.START_JOINTS
    monkeypatch.setattr(run.flakes, "environment", Mock())
    monkeypatch.setattr(run.connection, "discover", Mock())
    monkeypatch.setattr(run, "prepare_tcp", Mock(return_value=False))
    monkeypatch.setattr(run.arrival, "RunLog", Mock())
    monkeypatch.setattr(run.arrival, "wait_stop", Mock())
    monkeypatch.setattr(run.arrival, "confirm", Mock())
    monkeypatch.setattr(run.controller, "unchanged", Mock())
    monkeypatch.setattr(run.controller, "wait_home", Mock(return_value=(HOME, P_HOME)))
    monkeypatch.setattr(run.handoff.time, "sleep", Mock())
    start, phases = planning.new_box_preview.active_plan()
    retreat = phases[-1][2][-1]
    grip = list(run.flakes.k.GRIP_TCP)
    q = run.flakes.START_JOINTS
    moves = [
        ("개방", "preopen", retreat, q, None),
        ("진입", "line", grip, q, None),
        ("파지", "hold", grip, q, None),
        ("도포", "spline", grip, q, [q, q]),
        ("반납", "open", grip, q, None),
        ("홈", "joint", P_HOME, HOME, None),
    ]
    monkeypatch.setattr(run.flakes, "plan", Mock(return_value=moves))
    monkeypatch.setattr(run.box_140_path, "preflight", Mock(return_value=(q, [q]*9)))
    robot.first = True

    def snapshot(arm, expected=None):
        """시작, 도착, 후퇴 위치를 모의한다."""
        if robot.first:
            robot.first = False
            return HOME, P_HOME
        if expected == P_HOME:
            return HOME, P_HOME
        if expected is None:
            return q, retreat
        return q, expected

    def status(arm):
        """그리퍼가 요청한 폭과 파지 상태에 도달한 것으로 모의한다."""
        return False, arm.width < real_config.SERVICE_OPEN_MM, arm.width

    def call(service, path, **fields):
        """예상한 서비스만 허용하고 그리퍼 요청 폭을 mm 단위로 기록한다."""
        if path == "aux_control/get_solution_space":
            return Mock(sol_space=2)
        assert path == "/onrobot/sendCommand"
        robot.width = int(fields["command"]) / 10

    def wait(target, tracker, timeout_sec):
        """도포 중 1 mm 단위로 조임을 진행한다."""
        if tracker:
            for i in range(1, 6):
                tracker.update(tracker.stroke.length * i / 5)

    robot.call.side_effect = call
    robot.wait_for_finish.side_effect = wait
    monkeypatch.setattr(run.checks, "snapshot", snapshot)
    monkeypatch.setattr(real_rg2, "read_status", status)
    return robot


def commands(robot):
    """전송한 그리퍼 폭만 0.1 mm 단위로 모은다."""
    result = []
    for request in robot.call.call_args_list:
        if request.args[1] == "/onrobot/sendCommand":
            result.append(request.kwargs["command"])
    return result


def test_read_only(rig):
    """검사에서는 이동, 폭 변경과 TCP 변경이 없다."""
    run.cycle(rig)
    run.prepare_tcp.assert_called_once_with(rig, run.config.GRIP_TCP, allow_change=False)
    rig.start.assert_not_called()
    assert commands(rig) == []
    run.arrival.RunLog.assert_not_called()


def test_cycle(rig, monkeypatch):
    """소스 구간별 DRL 원문과 파지 순서 및 가쓰오부시 변경 없는 DRL 재사용을 검사한다."""
    generator = Mock(wraps=run.flakes.drl)
    monkeypatch.setattr(run.flakes, "drl", generator)
    run.cycle(rig, True, True)
    run.prepare_tcp.assert_called_once_with(rig, run.config.GRIP_TCP, allow_change=True)
    assert generator.call_count == 5
    start, phases = planning.new_box_preview.active_plan()
    expected = [run.box_140_path.travel_drl([start])]
    before = start
    for number, phase in enumerate(phases, 1):
        expected.append(run.cycle_motion.program(number, before, phase, False))
        before = phase[2][-1]
    sent = [item.args[0] for item in rig.start.call_args_list]
    assert sent[:10] == expected
    assert len(sent) == 13
    # 2026-12-18 cha: 도포는 사인파 경유점 48개를 movesx 한 줄로 (예전 지그재그 movel 7개)
    assert sent[5].startswith("movesx(") and sent[5].count("posx(") == box_140_short.SEGMENTS == 48
    assert sent[-2].startswith("movesj(")
    assert commands(rig) == ["650", "350", "340", "330", "320", "310", "300",
                             "350", "650", "350", "650"]
    run.controller.wait_home.assert_called_once_with(rig)


@pytest.mark.parametrize("error", ["tcp", "service", "ik", "timeout", "busy"])
def test_abort(rig, monkeypatch, error):
    """구간 오류와 초기 검사 실패는 수동 우회나 후속 전송 없이 끝나야 한다."""
    if error == "tcp":
        run.prepare_tcp.side_effect = SystemExit("TCP 불일치")
    if error == "service":
        run.connection.discover.side_effect = SystemExit("서비스 중복")
    if error == "ik":
        run.flakes.plan.side_effect = SystemExit("가쓰오부시 경로 불일치")
    if error == "timeout":
        run.arrival.wait_stop.side_effect = SystemExit("후퇴 시간 초과")
    if error == "busy":
        # 실물 판정(NoGripHand)은 파지 감지를 보지 않으므로 시작 시 RG2 동작 중이면 막는지 검사한다.
        monkeypatch.setattr(real_rg2, "read_status", Mock(return_value=(True, False, 65)))
    with pytest.raises(SystemExit):
        run.cycle(rig, True)
    if error == "timeout":
        assert rig.start.call_count == 10
        run.arrival.wait_stop.assert_called_once()
    else:
        rig.start.assert_not_called()
    run.controller.wait_home.assert_not_called()


def test_reject_change_in_check(rig):
    """조회와 TCP 변경 옵션을 동시에 지정하면 서비스 조회 전 차단한다."""
    with pytest.raises(SystemExit):
        run.cycle(rig, False, True)
    run.prepare_tcp.assert_not_called()
    rig.start.assert_not_called()

