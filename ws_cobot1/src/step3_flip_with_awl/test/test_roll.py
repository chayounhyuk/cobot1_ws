"""칸별 굴리기 경로, 힘 감지 DRL, 실행 절차를 오프라인에서 검사한다. 실물과 ROS 연결은 불필요하다.
ws_dsr 환경을 불러온 뒤 패키지 루트에서 python3 -m pytest -q test/test_roll.py 실행. SciPy가 필요하다.
모델 로봇(URDF 정·역기구학)으로 4칸 전체 사전 검사가 통과하는지도 확인한다.
"""
import math
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from robot_model import model
from step3_flip_with_awl.roll import runner as roll
from step3_flip_with_awl.roll import config as c
from step3_flip_with_awl.roll.drl import build
from step3_flip_with_awl.roll.path import exit_stages, stop_heights
from step3_flip_with_awl.common import checks
from step3_flip_with_awl.common.geometry import rotation, tool_z_axis
from step3_flip_with_awl.manual_tests import roll_trial
from step3_flip_with_awl.pick import runner as pick_runner

SKEWER_MM = 337.5  # 펜던트 Skewer TCP Z (2026-12-16 송곳 교체, 예전 354.72)
PICK_END_J = [38.4, 3.5, 62.3, -0.1, 115.7, 38.7]  # 송곳 집기 후 상승 끝 관절각 (모델 계산)
FRAMES = model()


def fk(joints):
    """모델 정기구학: 관절각(도) → Skewer 끝 Base 좌표(mm, ZYZ 도)."""
    xyz = np.zeros(3)
    rot = Rotation.identity()
    for (origin, fixed), angle in zip(FRAMES, joints):
        xyz += rot.apply(origin)
        rot = rot * fixed * Rotation.from_euler("z", angle, degrees=True)
    tip = xyz + rot.apply([0, 0, SKEWER_MM])
    return tip.tolist() + rot.as_euler("ZYZ", degrees=True).tolist()


class ModelRobot:
    """제어기의 motion/ikin, motion/fkin 을 모델로 흉내 낸다.

    팔 자세 해(sol_space)마다 마지막 해를 기억해 다음 역기구학의 초기값으로 쓴다.
    T1-0·1 쪽 해는 2번, T1-2·3 쪽 해는 5번으로 두고 나머지 번호는 해가 없다고 응답한다.
    """

    def __init__(self):
        self.srv = SimpleNamespace(Ikin="Ikin", Fkin="Fkin")
        self.seeds = {2: list(c.CELLS["T1-0"].ref_j), 5: list(c.CELLS["T1-2"].ref_j)}

    def call(self, service, path, **fields):
        if path == "motion/fkin":
            return SimpleNamespace(conv_posx=fk(fields["pos"]))
        assert path == "motion/ikin"
        space = fields["sol_space"]
        if space not in self.seeds:
            raise SystemExit("motion/ikin 요청 실패")
        goal = fields["pos"]
        goal_rot = rotation(goal)

        def residual(joints):
            pose = fk(joints)
            turn = (rotation(pose).inv() * goal_rot).as_rotvec()
            return np.r_[np.array(pose[:3]) - goal[:3], turn * 200]

        result = least_squares(residual, self.seeds[space])
        if np.linalg.norm(result.fun) > 0.01:
            raise SystemExit("motion/ikin 요청 실패")
        angles = [math.remainder(a, 360) for a in result.x]
        self.seeds[space] = angles
        return SimpleNamespace(conv_posj=angles)


def test_plan_geometry():
    """삽입은 송곳 축 +10 mm, 상승은 Base Z +20 mm, 회전은 C +180도, 최대 하강은 삽입 높이 −8 mm."""
    for name in c.ORDER:
        p = c.plan(name)
        assert p.above[:2] == p.target[:2] and p.above[2] == c.SAFE_Z and p.above[3:] == p.target[3:]
        local = rotation(p.target).inv().apply(np.subtract(p.insert[:3], p.target[:3]))
        assert local == pytest.approx([0, 0, c.INSERT_MM], abs=1e-8)
        back = rotation(p.target).inv().apply(np.subtract(p.hold[:3], p.insert[:3]))
        assert back == pytest.approx([0, 0, -c.BACK_MM], abs=1e-8)
        assert p.lift[2] == pytest.approx(p.hold[2] + c.LIFT)
        assert p.lift[:2] == p.hold[:2]
        turn = rotation(p.lift) * Rotation.from_euler("z", c.TURN, degrees=True)
        assert (turn.inv() * rotation(p.turn)).magnitude() < 1e-9
        assert -180 <= p.turn[5] <= 180
        assert p.bottom[2] == pytest.approx(p.hold[2] - c.MAX_DROP)
        if c.ENTRY_TILT_DEG is None:
            assert p.target[:2] == p.recorded[:2] and p.target[3:] == p.recorded[3:]
            assert p.target[2] == pytest.approx(p.recorded[2] + c.ENTRY_Z_OFFSET)
        assert p.bottom[:2] == p.turn[:2] and p.bottom[3:] == p.turn[3:]
    with pytest.raises(SystemExit):
        c.plan("T9-9")


def test_exit_stages():
    """정지 높이와 상관없이 후퇴는 회전한 송곳 축 −25 mm, 끝은 SAFE_Z 의 같은 XY 다."""
    p = c.plan("T1-1")
    ends = []
    for stop_z in stop_heights(p):
        stages = exit_stages(p, stop_z)
        assert [s for s, _, _ in stages][-2:] == ["후퇴", "안전 높이"]
        _, stop, back = stages[-2]
        assert stop[2] == pytest.approx(stop_z)
        delta = np.subtract(back[:3], stop[:3])
        assert delta == pytest.approx(-c.RETRACT_MM * np.array(tool_z_axis(p.turn)), abs=1e-9)
        ends.append(stages[-1][2])
    assert ends[0][2] == c.SAFE_Z
    for end in ends[1:]:
        assert end == pytest.approx(ends[0])
    assert [s for s, _, _ in exit_stages(p, p.start[2])] == ["회전 후 하강", "후퇴", "안전 높이"]
    assert [s for s, _, _ in exit_stages(p, p.bottom[2])][:2] == ["회전 후 하강", "보호 하강"]
    # 100 mm 올려서 회전하고, 찌른 높이 +20 mm 까지 내린 뒤 찌른 높이까지 보호 하강 (2026-12-16 힘 감지 → 좌표).
    assert p.bottom[2] == pytest.approx(p.hold[2] - 3) and c.MAX_DROP == 3
    assert c.INSERT_MM == 10 and c.BACK_MM == 8 and c.RETRACT_MM == 25 and c.CONTACT_FORCE == 6
    assert p.lift[2] == pytest.approx(p.hold[2] + 90)
    assert p.start[2] == pytest.approx(p.hold[2] + c.FORCE_START_ABOVE)


def test_drl_force_descent():
    """회전 후 좌표 하강 대신 힘 감시 하강, 감지 시 정지, 송곳 축 상대 후퇴가 들어가는지 확인한다."""
    p = c.plan("T1-2")
    code = build(p, [1, 2, 3, 4, 5, 6])
    lines = code.splitlines()
    mid = "movej(posj(-10.000, 20.000, 26.000, 0.000, 134.000, -10.000), v=20, a=20)"
    assert lines[1] == mid and lines[-2] == mid
    assert "movej(posj(1.000, 2.000, 3.000, 4.000, 5.000, 6.000), v=20, a=20)" in lines
    assert "movej(posj(0, 0, 0, 0, 0, 180), v=50, a=10, mod=DR_MV_MOD_REL)" in lines
    # 접촉점 → 삽입 → 2 mm 되돌아 나옴 → 상승 → 회전 순서
    order = [f"movel(posx({', '.join(f'{v:.3f}' for v in pose)}), v=25, a=10, ref=DR_BASE)"
             for pose in (p.target, p.insert, p.hold, p.lift)]
    index = [lines.index(line) for line in order]
    assert index == sorted(index) and index[-1] + 1 == lines.index("movej(posj(0, 0, 0, 0, 0, 180), v=50, a=10, mod=DR_MV_MOD_REL)")
    assert f"{p.bottom[2]:.3f}, here[3]" in code and "v=5, a=20, ref=DR_BASE)" in code
    assert "amovel(" in code and "get_tool_force(DR_BASE)[2]" in code
    assert f">= {c.CONTACT_FORCE}:" in code and code.count("stop(DR_SSTOP)") == 2
    assert "movel(posx(0, 0, -25.000, 0, 0, 0), v=25, a=10, ref=DR_TOOL, mod=DR_MV_MOD_REL)" in lines
    # 힘 감시는 회전 뒤, 후퇴는 감시 뒤
    start_line = f"movel(posx({', '.join(f'{v:.3f}' for v in p.start)}), v=25, a=10, ref=DR_BASE)"
    assert code.index("mod=DR_MV_MOD_REL") < code.index(start_line) < code.index("amovel(") < code.index("ref=DR_TOOL")
    preview = build(p)
    assert "<접근 관절각" in preview


@pytest.fixture(scope="module")
def model_results():
    """송곳 집기 직후 자세에서 4칸을 차례로 모델 로봇에서 사전 검사한다."""
    robot = ModelRobot()
    joints = PICK_END_J
    results = []
    for name in c.ORDER:
        results.append(roll.preflight(robot, joints, name))
        joints = list(c.MID_J)
    return results


def test_model_preflight(model_results):
    """4칸 모두 관절 급변, 관절 한계, 송곳 끝 최저 높이 검사를 통과하고 기록한 팔 자세를 쓴다."""
    assert [r.plan.name for r in model_results] == list(c.ORDER)
    assert [r.space for r in model_results] == [2, 2, 5, 5]
    for r in model_results:
        assert r.mid_pose[2] == pytest.approx(318, abs=5)  # 경유 자세 송곳 끝 높이 (송곳 337.5 mm, 예전 354.72 은 300)
        assert abs(r.approach_j[0] - r.plan.ref_j[0]) < 5
        # J6 은 칸 하나 동안 |J6| 최댓값이 가장 작은 360도 표현
        assert abs(math.remainder(r.approach_j[5] - r.plan.ref_j[5], 360)) < 30
        assert max(abs(r.approach_j[5]), abs(r.approach_j[5] + c.TURN)) < 300


def test_direct_transit_dips():
    """경유 자세 없이 T1-1 → T1-2 로 관절 이동하면 송곳 끝이 판 근처까지 내려가 거부된다."""
    robot = ModelRobot()
    t1 = roll.ikin(robot, c.plan("T1-1").above, 2)
    t2 = roll.ikin(robot, c.plan("T1-2").above, 5)
    with pytest.raises(SystemExit, match="송곳 끝"):
        roll.check_transit(robot, t1, t2, "직접 이동")
    roll.check_transit(robot, c.MID_J, t2, "경유 후 이동")


def test_choose_space_rejects_far_reference(monkeypatch):
    """기록 관절각과 맞는 해가 없으면 중단한다."""
    p = c.plan("T1-1")._replace(ref_j=(0, 0, 0, 0, 0, 0))
    with pytest.raises(SystemExit, match="팔 자세 해"):
        roll.choose_space(ModelRobot(), p)


@pytest.mark.parametrize("case", ["ok", "limit", "offset"])
def test_turn(case):
    """관절 한계 초과와 회전 중 송곳 끝 이탈을 차단하고 J6 부호를 확인한다."""
    robot = Mock()
    lift = list(c.plan("T1-0").lift)
    lifted = [-68.6, 36.2, 84.2, 49.1, 118.6, -131.4]
    if case == "limit":
        lifted[5] = 190

    def forward(service, path, **fields):
        assert path == "motion/fkin"
        joints = fields["pos"]
        assert joints[:5] == lifted[:5]
        delta = joints[5] - lifted[5]
        pose = list(lift)
        pose[5] += delta
        if case == "offset" and abs(delta - 90) < 0.01:
            pose[0] += 2
        return SimpleNamespace(conv_posx=pose)

    robot.call.side_effect = forward
    if case == "ok":
        assert roll.check_turn(robot, lifted, lift)[5] == pytest.approx(lifted[5] + 180)
        assert robot.call.call_count == 12
    else:
        with pytest.raises(SystemExit):
            roll.check_turn(robot, lifted, lift)


def fake_checked(name):
    p = c.plan(name)
    return roll.Checked(p, 2, list(p.ref_j), [400.0, -64.0, 300.0, 0.0, 180.0, 0.0])


@pytest.mark.parametrize("case", ["ok", "fail_second", "changed", "timeout", "wrong_end", "step_ok", "step_cancel"])
def test_trial(monkeypatch, case):
    """칸마다 검사 → 한 번 전송 → 경유 자세 확인. 실패하면 다음 칸으로 가지 않는다."""
    robot = Mock()
    monkeypatch.setattr(roll, "prepare_tcp", Mock())
    calls = []

    def preflight(_robot, joints, name):
        calls.append(name)
        if case == "fail_second" and name == "T1-1":
            raise SystemExit("검사 실패")
        return fake_checked(name)

    monkeypatch.setattr(roll, "preflight", preflight)
    start_pose = [400.0, -64.0, 300.0, 0.0, 180.0, 0.0]
    snaps = []

    def snapshot(_robot, expected=None):
        snaps.append(expected)
        joints = list(c.MID_J)
        if case == "changed" and len(snaps) == 2:
            joints[0] += 1
        if case == "wrong_end" and len(snaps) == 3:
            joints[1] += 2
        return joints, start_pose

    monkeypatch.setattr(roll, "snapshot", snapshot)
    if case == "timeout":
        robot.wait_for_finish.side_effect = SystemExit("시간 초과")
    answers = iter(["", "", "", ""] if case == "step_ok" else ["q"])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(answers))
    step = case.startswith("step")
    cells = ["T1-0", "T1-1", "T1-2"]
    if case in ("ok", "step_ok"):
        roll_trial.trial(robot, cells, step=step)
        assert calls == cells
        assert robot.start.call_count == 3
        for (args, _), name in zip(robot.start.call_args_list, cells):
            assert args[0] == build(c.plan(name), list(c.CELLS[name].ref_j))
        args, kwargs = robot.wait_for_finish.call_args
        assert args[0] == start_pose and isinstance(args[1], roll_trial.DepthMonitor)
        assert kwargs == {"timeout_sec": None}
    else:
        with pytest.raises(SystemExit):
            roll_trial.trial(robot, cells, step=step)
        expected_starts = {"fail_second": 1, "changed": 0, "timeout": 1, "wrong_end": 1, "step_cancel": 0}[case]
        assert robot.start.call_count == expected_starts
    robot.change_tcp.assert_not_called()


@pytest.mark.parametrize("case", ["roll", "pick", "connection"])
def test_wait_limit(monkeypatch, case):
    """모의 시간으로 300초 후 굴리기 완료, PICK 기본 제한과 통신 오류 시 중단을 확인한다."""
    robot = Mock()
    clock = Mock()
    clock.monotonic.side_effect = [0, 1, 300, 301]
    goal = [400.0, -64.0, 300.0, 0.0, 180.0, 0.0]
    monkeypatch.setattr(pick_runner, "time", clock)
    monkeypatch.setattr(pick_runner, "read_pose", Mock(return_value=(list(c.MID_J), goal)))
    playing = SimpleNamespace(drl_state=0)
    stopped = SimpleNamespace(drl_state=1)
    robot.call.side_effect = [playing, playing, stopped]
    # wait_for_finish 는 정지 대기(wait_stopped)를 거친다. 모의 robot 에 실제 메서드를 연결한다.
    robot.wait_stopped = lambda *args, **kw: pick_runner.PickRobot.wait_stopped(robot, *args, **kw)
    if case == "roll":
        pick_runner.PickRobot.wait_for_finish(robot, goal, None, timeout_sec=None)
        assert robot.call.call_count == 3
    elif case == "pick":
        with pytest.raises(SystemExit, match="시간 초과"):
            pick_runner.PickRobot.wait_for_finish(robot, goal, None)
    else:
        robot.call.side_effect = [playing, SystemExit("응답 없음")]
        with pytest.raises(SystemExit, match="응답 없음"):
            pick_runner.PickRobot.wait_for_finish(robot, goal, None, timeout_sec=None)
        assert robot.call.call_count == 2
    robot.start.assert_not_called()


def test_roll_modes(monkeypatch, capsys):
    """미리보기는 연결하지 않고 --check는 조회만 하며 --run으로만 전송 절차에 진입한다."""
    connect = Mock()
    monkeypatch.setattr(roll, "connect", connect)
    monkeypatch.setattr("builtins.input", Mock(side_effect=AssertionError("입력 대기")))
    monkeypatch.setattr(sys, "argv", ["roll"])
    roll.main()
    out = capsys.readouterr().out
    assert all(f"--- {name} ---" in out for name in c.ORDER)
    monkeypatch.setattr(sys, "argv", ["roll_trial"])
    with pytest.raises(SystemExit):
        roll_trial.main()
    connect.assert_not_called()
    monkeypatch.setattr(sys, "argv", ["roll", "--check", "--cells", "T1-2"])
    roll.main()
    connect.assert_called_once()
    connect.reset_mock()
    monkeypatch.setattr(sys, "argv", ["roll_trial", "--run", "--cells", "T1-3", "T1-0"])
    roll_trial.main()
    connect.assert_called_once()
    monkeypatch.setattr(sys, "argv", ["roll_trial", "--run", "--cells", "T2-0"])
    with pytest.raises(SystemExit):
        roll_trial.main()


@pytest.mark.parametrize("case", [
    "ready", "switch", "check", "virtual", "busy", "manual", "missing", "timeout", "wrong", "restore",
    "ready_manual", "unsupported", "manual_failed", "manual_timeout", "empty",
])
def test_roll_start_tcp(monkeypatch, case, capsys):
    """실행 시 TCP 전환과 자동 복귀 후에만 좌표를 읽고 조회 모드에서는 설정을 보존한다."""
    monkeypatch.setitem(sys.modules, "dsr_msgs2", SimpleNamespace(srv=Mock()))
    monkeypatch.setattr(pick_runner.time, "sleep", Mock())
    robot = roll.PickRobot(None, "Skewer")
    active = "Skewer" if case in ("ready", "ready_manual") else "GripperDA_v1"
    if case == "empty":
        active = ""
    mode = 0 if case in ("manual", "ready_manual", "manual_timeout") else 1
    if case == "unsupported":
        mode = 2
    requests = []
    selected = []
    modes = []

    def respond(service, path, **fields):
        """모의 제어기에서 선택 횟수와 모드 전환 순서를 기록한다."""
        nonlocal active, mode
        requests.append(path)
        if path == "tcp/get_current_tcp":
            return SimpleNamespace(info=active)
        if path == "system/get_robot_system":
            return SimpleNamespace(robot_system=int(case == "virtual"))
        if path == "drl/get_drl_state":
            return SimpleNamespace(drl_state=0 if case == "busy" else 1)
        if path == "system/get_robot_state":
            return SimpleNamespace(robot_state=1)
        if path == "system/get_robot_mode":
            return SimpleNamespace(robot_mode=mode)
        if path == "system/set_robot_mode":
            modes.append(fields["robot_mode"])
            if fields["robot_mode"] == 1:
                assert active == "Skewer"
            if case == "manual_failed":
                return
            if case != "restore" or fields["robot_mode"] == 0:
                mode = fields["robot_mode"]
            return
        if path == "tcp/set_current_tcp":
            assert mode == 0
            selected.append(fields["name"])
            if case in ("missing", "timeout", "manual_timeout"):
                raise SystemExit("응답 없음" if case == "timeout" else "요청 실패")
            if case != "wrong":
                active = fields["name"]
            return
        pytest.fail(path)

    def read_after_switch(call):
        """새 TCP가 활성화되고 자동 모드로 돌아온 시점의 좌표만 반환한다."""
        assert active == "Skewer" and mode == 1
        return list(c.MID_J), [400.0, -64.0, 300.0, 0.0, 180.0, 0.0]

    robot.call = respond
    read = Mock(side_effect=read_after_switch)
    monkeypatch.setattr(checks, "read_pose", read)
    monkeypatch.setattr(roll, "preflight", Mock(side_effect=lambda r, j, name: fake_checked(name)))
    if case in ("ready", "switch", "manual", "empty"):
        roll.check(robot, ["T1-0"], auto_tcp=True)
        read.assert_called_once()
    else:
        with pytest.raises(SystemExit):
            if case == "check":
                roll.check(robot, ["T1-0"])
            else:
                roll_trial.trial(robot, ["T1-0"])
        read.assert_not_called()
    assert requests[0] == "tcp/get_current_tcp"
    if case in ("ready", "ready_manual", "check", "virtual", "busy", "unsupported"):
        assert selected == modes == []
    elif case == "manual_failed":
        assert selected == [] and modes == [0]
    else:
        assert selected == ["Skewer"]
        if case == "manual":
            assert modes == [1]
        elif case == "manual_timeout":
            assert modes == []
        elif case in ("missing", "timeout", "wrong"):
            assert modes == [0]
        else:
            assert modes == [0, 1]
    if case == "check":
        output = capsys.readouterr().out
        assert "GripperDA_v1" in output and "Skewer" in output


@pytest.mark.parametrize("lowest,verdict", [
    (math.inf, "unknown"), (None, "done"), ("mid", "stopped"), ("start", "stopped"),
])
def test_report_depth(lowest, verdict, capsys):
    """최저 높이로 찌른 높이까지 내려옴 / 안전 힘으로 먼저 정지를 구분한다."""
    p = c.plan("T1-0")
    value = {None: p.bottom[2], "mid": (p.start[2] + p.bottom[2]) / 2, "start": p.start[2]}.get(lowest, lowest)
    assert roll_trial.report_depth(p, value) == verdict


def test_depth_monitor(monkeypatch):
    """감시 중 읽기 실패는 무시하고 최저 Z 만 기록한다."""
    monkeypatch.setattr(roll_trial.time, "sleep", Mock())
    robot = Mock()
    values = [SimpleNamespace(task_pos_info=[SimpleNamespace(data=[0, 0, z, 0, 0, 0])]) for z in (150, 130.5, 140)]
    robot.call.side_effect = [values[0], SystemExit("응답 없음"), values[1], values[2]]
    monitor = roll_trial.DepthMonitor(robot)
    for _ in range(4):
        monitor.collect(0.1)
    assert monitor.lowest == 130.5


@pytest.mark.parametrize("tilt", [0, 5, 8])
def test_entry_tilt(tilt):
    """찌르는 각도를 바꿔도 공 중심(조준점)과 송곳의 수평 방향·축 회전은 유지된다."""
    for name in c.ORDER:
        recorded = c.CELLS[name].target
        p = c.plan(name, tilt=tilt)
        axis = tool_z_axis(p.target)
        assert math.degrees(math.asin(-axis[2])) == pytest.approx(tilt, abs=1e-6)
        old_axis = tool_z_axis(recorded)
        assert math.atan2(axis[1], axis[0]) == pytest.approx(math.atan2(old_axis[1], old_axis[0]), abs=1e-9)
        center_old = np.add(recorded[:3], c.BALL_R * np.array(old_axis))
        center_new = np.add(p.target[:3], c.BALL_R * np.array(axis))
        assert center_new == pytest.approx(np.add(center_old, [0, 0, c.ENTRY_Z_OFFSET]), abs=1e-3)
        assert p.target[3] == recorded[3] and p.target[5] == recorded[5]
        assert p.recorded == tuple(recorded)


def test_choose_j6():
    """같은 자세의 J6 표현 중 접근·접촉·회전 후 |J6| 최댓값이 가장 작은 쪽을 고른다."""
    # 기록 −295 (접근 −317): −317 → −295 → −115 보다 43 → 65 → 245 가 작다
    assert roll.choose_j6(-317.0, -295.56) == pytest.approx(43.0)
    # 기록 −230 (접근 −214): −214 → −230 → −50 이 146 → 130 → 310 보다 작다
    assert roll.choose_j6(-214.0, -230.18) == pytest.approx(-214.0)
    assert roll.choose_j6(10.0, 20.0) == pytest.approx(-350.0 + 360)
