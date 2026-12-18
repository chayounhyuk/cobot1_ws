"""팀 ROS 패키지 설치 후 teamsod 환경에서 실물·가상 경로 일치와 실물 차단을 확인한다.
cd ~/team_project/ws_cobot1/src/step5_apply_sauce
python3 -m pytest -q test/test_step5_cycle.py
모의 로봇만 사용하며 회전 방향과 지그재그, 재사용 및 이상 시 차단을 검증한다.
"""
from unittest.mock import Mock

import pytest

from step5_apply_sauce.manual_tests import virtual_trial as cycle
from step5_apply_sauce.virtual import step5_plan as plan
from step5_apply_sauce.sauce import cycle_motion, new_box_preview


def test_shared(monkeypatch):
    """실물 경로 생성 결과와 가상 시험의 모든 TCP 목표 및 회전 부호를 대조한다."""
    # 실물 실행의 planning.CyclePlan과 같은 순서로 소스 경로를 만든다.
    start, phases = new_box_preview.active_plan(plan.P_HOME[2])
    cycle_motion.validate(start, phases, False)
    assert plan.source() == (start, phases)
    targets = list(plan.targets(*plan.source()))
    assert [t[3] for t in targets] == [start] + [g for _, _, goals in phases for g in goals]
    assert [t[2] for t in targets if t[2]] == [-180, 180]
    stroke = [t for t in targets if t[0] == 5]
    # 2026-12-18 cha: 사인파 48점. 예전 지그재그 꼭짓점(반 주기마다, ±20 mm)을 그대로 지나고 중심선에서 끝난다.
    offsets = [t[3][0] - phases[3][2][-1][0] for t in stroke]
    assert len(offsets) == 48
    assert [round(offsets[i]) for i in range(3, 48, 8)] == [20, -20]*3
    assert round(offsets[-1], 9) == 0 and max(abs(v) for v in offsets) <= 20 + 1e-9
    assert stroke[-1][4] == plan.real_config.profile("squeeze")
    assert targets[-1][3] == cycle.flakes.katsuobushi.approach_points()[0]


def test_reuse(monkeypatch):
    """홈과 교시점이 같을 때만 저장한 결과를 쓰고 변경 시 다시 계산한다."""
    robot = Mock()
    robot.forward.return_value = plan.P_HOME.copy()
    robot.call.return_value.sol_space = 2
    builder = Mock(return_value=[])
    monkeypatch.setattr(plan, "build", builder)
    planner = plan.Plan(robot)
    planner.prepare()
    planner.prepare()
    assert builder.call_count == 1
    robot.forward.return_value[0] += 1
    planner.prepare()
    robot.call.return_value.sol_space = 3
    planner.prepare()
    start, phases = plan.source()
    phases[4][2][0][0] += 1
    monkeypatch.setattr(plan.new_box_preview, "active_plan", Mock(return_value=(start, phases)))
    planner.prepare()
    assert builder.call_count == 4


def test_domain(monkeypatch):
    """실물 도메인에서는 노드 조회도 이동도 허용하지 않는다."""
    robot = Mock()
    monkeypatch.setenv("ROS_DOMAIN_ID", "31")
    with pytest.raises(SystemExit):
        cycle.trial(robot, True, True)
    assert not robot.mock_calls


def test_real_system():
    """로컬 환경에서도 실물 시스템 응답이면 첫 조회 후 차단한다."""
    robot = cycle.virtual.VirtualCycle(Mock())
    robot.call = Mock(return_value=Mock(robot_system=0))
    with pytest.raises(SystemExit, match="가상 모드"):
        cycle.trial(robot, True, True)
    assert robot.call.call_count == 1


def test_transition(monkeypatch):
    """공정 연결점에서 관절각이 다르면 가쓰오부시 계획을 중단한다."""
    pose = plan.P_HOME
    monkeypatch.setattr(cycle.flakes, "plan", Mock(return_value=([pose], [[0]*6])))
    with pytest.raises(SystemExit, match="관절각 불일치"):
        last = Mock(width_before=plan.real_config.SERVICE_OPEN_MM, flange=pose, joints=plan.HOME)
        cycle.next_process(Mock(), last)


def test_no_run(monkeypatch):
    """검사 전용에서는 가상 재생도 하지 않는다."""
    planner = Mock()
    monkeypatch.setattr(cycle, "Plan", planner)
    robot = Mock()
    cycle.trial(robot, False, False)
    assert not robot.mock_calls


def test_upright_keeps_tip(monkeypatch):
    """플랜지에서 벗어난 TCP가 통을 세우는 모든 표본에서 고정되는지 확인한다."""
    robot = Mock()
    robot.call.return_value.sol_space = 2
    home = plan.P_HOME.copy()
    home[0] += 2
    robot.forward.return_value = home
    offset = plan.rotation(home).inv().apply([-2, 0, 0])
    start = [300, 0, 200, 0, 90, 150]
    tip = plan.rotation(start).apply(offset) + start[:3]
    end = start.copy()
    end[5] = 0
    end[:3] = (tip - plan.rotation(end).apply(offset)).tolist()
    moves = [("도포", "spline", start, plan.HOME, []),
             ("세우기", "line", end, plan.HOME, None)]

    def solve(arm, space, point, previous):
        """관절 계산 대신 모든 목표에서 TCP가 유지되는지 확인한다."""
        assert plan.rotation(point).apply(offset) + point[:3] == pytest.approx(tip)
        return previous

    monkeypatch.setattr(plan, "solve", solve)
    plan.upright_path(robot, moves)
    assert moves[1][1] == "entry"
    assert 1 < len(moves[1][4]) <= 100


def test_changed_plan(monkeypatch):
    """계산 이후 경로가 바뀌면 재생 및 다음 공정을 시작하지 않는다."""
    planner = Mock()
    planner.prepare.side_effect = [[1], [2]]
    monkeypatch.setattr(cycle, "Plan", Mock(return_value=planner))
    monkeypatch.setattr(cycle, "next_process", Mock())
    robot = Mock()
    with pytest.raises(SystemExit, match="경로 변경"):
        cycle.trial(robot, True, True)
    assert not robot.mock_calls


def test_disconnected(monkeypatch):
    """소스 재생 오류가 있어도 다음 공정을 강제로 시작하지 않는다."""
    planner = Mock()
    planner.prepare.return_value = [1]
    monkeypatch.setattr(cycle, "Plan", Mock(return_value=planner))
    monkeypatch.setattr(cycle, "next_process", Mock())
    monkeypatch.setattr(cycle, "play", Mock(side_effect=SystemExit("도착 미확인")))
    following = Mock()
    monkeypatch.setattr(cycle, "continue_flakes", following)
    with pytest.raises(SystemExit, match="도착 미확인"):
        cycle.trial(Mock(), True, True)
    following.assert_not_called()


def test_single_point():
    """경유점 하나는 가상 관절 이동 한 번으로 보내고 도착을 확인한다."""
    robot = Mock()
    cycle.virtual.spline(robot, [plan.HOME], plan.P_HOME, 1.5)
    robot.call.assert_called_once()
    assert robot.call.call_args.args[1] == "motion/move_joint"
    robot.arrived.assert_called_once_with(plan.P_HOME)


def test_no_second_open(monkeypatch):
    """소스 후퇴점에서 가쓰오부시 파지 전까지 추가 개방 요청이 없어야 한다."""
    robot = Mock()
    monkeypatch.setattr(cycle.flakes, "check_arrival", Mock())
    monkeypatch.setattr(cycle.flakes, "finish", Mock())
    cycle.continue_flakes(robot, ([plan.P_HOME]*4, [plan.HOME]*4, []))
    robot.grip.assert_called_once_with(cycle.flakes.finger_angle(plan.real_config.profile("hold")))


def test_missing_release():
    """반납 시 개방하는 계획이 없으면 연결을 거부한다."""
    with pytest.raises(SystemExit, match="개방 계획"):
        cycle.next_process(Mock(), Mock(width_before=None))


def test_signed_rotation():
    """회전 경유점이 각 실물 DRL 회전의 부호와 각도를 유지하는지 검사한다."""
    start, phases = plan.source()
    before = start
    for number, width, turn, goal, after in plan.targets(start, phases):
        if turn:
            points = plan.tcp_samples(before, goal, turn)
            previous = before
            for point in points:
                assert (point[5] - previous[5]) * turn > 0
                previous = point
            plan.verify(points[-1], goal)
        before = goal


def test_reuse_without_kinematics(monkeypatch):
    """같은 목표를 재사용할 때 역기구학 요청이 추가되지 않는지 확인한다."""
    robot = Mock()
    robot.forward.return_value = plan.P_HOME
    robot.call.return_value.sol_space = 2
    robot.call.return_value.conv_posj = plan.HOME
    monkeypatch.setattr(plan, "source", lambda: (plan.P_HOME, []))
    planner = plan.Plan(robot)
    first = planner.prepare()
    assert first[0].joints == plan.HOME
    assert first[0].width_before == plan.real_config.SERVICE_OPEN_MM
    robot.reset_mock()
    assert planner.prepare() is first
    robot.call.assert_called_once()
    assert robot.call.call_args.args[1] == "aux_control/get_solution_space"
    robot.forward.assert_called_once_with(plan.HOME)
