"""붓 공정 정리본(brush_oil 패키지)을 오프라인으로 검증한다.

목적:
  1) 정리본이 2026-12-16 실물에서 성공한 기존 코드(brush_cycle 등, 지금은 verified_snapshot.json)와
     로봇에 보내는 DRL·그리퍼 명령이 글자 하나까지 같은지
  2) 경로 규칙(빼내기 순서, 반납이 정반대, J6 흔들기 각도, 붓 수직)이 그대로인지
  3) 그리퍼(멈춤 대기, 열기 재전송, 힘 맞추기)와 실행 순서(GO 한 번)가 그대로인지
실행 환경: 오프라인. ROS 노드나 로봇에 연결하지 않는다(가짜 로봇·가짜 그리퍼 사용).
준비 조건: teamsod로 팀 환경을 불러온다.
실행 방법: 패키지 루트(ws_cobot1/src/step1_brush_oil)에서
    python3 -m pytest -q test/test_brush_oil.py
기대 결과: 모든 검사 통과.
"""
import json
import math
import os
from types import SimpleNamespace

import pytest

from robot_common import config as common_config, gripper as common_gripper, rg2
from step1_brush_oil.brush_oil import config, cycle, frames, gripper, paint, pick, put_back, robot_link, stages


# ── 1. 기존(실물 성공) 코드와 같은지 ─────────────────────────────
# 기존 코드(brush_cycle·brush_pick·brush_paint·brush_return)는 2026-12-17 삭제하고, 그 코드가 만든 값을
# test/verified_snapshot.json 에 저장해 두었다 (삭제 직전에 이 테스트들이 기존 코드와 직접 비교해 통과한 상태에서 저장).
SNAPSHOT = json.load(open(os.path.join(os.path.dirname(__file__), "verified_snapshot.json"), encoding="utf-8"))


def plain(value):
    """튜플·numpy 값을 JSON 과 같은 형태(리스트·float)로 바꾼다."""
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if hasattr(value, "item"):
        return value.item()
    return value


# 2026-12-17 HMI: 이동만 하는 구간 속도를 1.5배로 올렸다. 실물 성공본과 비교할 때만 예전 값으로 맞춘다.
OLD_TRAVEL = dict(TRAVEL_V=100.0, TRAVEL_ROT_V=40.0, AIR_V=30.0, START_JOINT_V=30.0, NEAR_MM=0.0,  # NEAR_MM 0 = 한 번에 진입
                  CELL_ORDER=("①(5번)", "②", "③", "④"), BALLS=4, RELEASE_ABOVE=False)  # 예전: 꽂고 놓기  # 예전 칠 순서 C D B A, 4칸


def use_old_travel(monkeypatch):
    for name, value in OLD_TRAVEL.items():
        monkeypatch.setattr(config, name, value)


def test_stages_are_identical_to_verified_code(monkeypatch):
    """전체 속도 비율만 빼면 단계 이름, 동작 순서, DRL 문자열, 끝 목표, TCP, 그리퍼 폭·힘이 기존 brush_cycle과 같은지 확인한다.

    정리본은 2026-12-16 속도를 50%로 올렸고 기존(실물 성공본)은 30%다. 비교할 때만 기존 비율로 맞춘다.
    """
    monkeypatch.setattr(config, "SPEED_PERCENT", SNAPSHOT["speed_percent"])
    use_old_travel(monkeypatch)
    assert plain(stages.stages()) == SNAPSHOT["stages"]


def test_speed_is_50_percent_in_every_program():
    """정리본의 모든 DRL 프로그램이 전체 속도 50%로 시작하는지 확인한다(2026-12-16 사용자 지정)."""
    for _, actions in stages.stages():
        for action in actions:
            if action[0] == "drl":
                assert action[2].splitlines()[0] == "change_operation_speed(50)"


def test_settings_are_identical_to_verified_code():
    """옮겨 적은 설정값이 기존 설정 파일들의 값과 같은지 확인한다(값을 바꾸지 않았는지)."""
    old = SNAPSHOT["settings"]
    new = {
        "BRUSH_TCP_OFFSET": config.BRUSH_TCP_OFFSET, "GRIP_TCP_OFFSET": config.GRIP_TCP_OFFSET,
        "BRUSH_GRIP": config.BRUSH_GRIP, "HOLES": config.HOLES, "LIFT_MM": config.LIFT_MM,
        "SHIFT_MM": config.SHIFT_MM, "LOWER_MM": config.LOWER_MM, "PULL_OUT_MM": config.PULL_OUT_MM,
        "GRIP_WIDTH_MM": config.GRIP_WIDTH_MM, "OPEN_WIDTH_MM": config.OPEN_WIDTH_MM,
        "GRIP_FORCE_N": config.GRIP_FORCE_N, "SWING_DEG": config.SWING_DEG,
        "LAST_HOLE_SWING_DEG": config.LAST_HOLE_SWING_DEG,
        "GRIPPER_STABLE_COUNT": common_config.GRIPPER_STABLE_COUNT,
        "OPEN_RESEND_COUNT": common_config.OPEN_RESEND_COUNT, "CONVERTED_TOL_MM": config.CONVERTED_TOL_MM,
    }
    for name, value in new.items():
        assert plain(value) == old[name], name


def test_virtual_moves_match_verified_virtual_trial(monkeypatch):
    """가상 재생 목표·속도가 기존 가상 시험과 같은지 확인한다. 첫 단계 이름과 새로 넣은 힘 단계만 다르다."""
    use_old_travel(monkeypatch)
    from step1_brush_oil.manual_tests import brush_oil_virtual_trial as new_trial

    old = SNAPSHOT["virtual_moves"]
    new = []
    for move in new_trial.virtual_moves():
        if move[0] != "force":
            new.append(plain(move))
    assert len(new) == len(old)
    for index in range(len(old)):
        if index == 0:
            assert new[0][2:] == old[0][2:]  # 이름만 "관절 이동"으로 다르다
        else:
            assert new[index] == old[index]


# ── 2. 경로 규칙 ────────────────────────────────────────────────
def test_pull_out_order_z10_x20_z5_y100():
    """잡은 뒤 Z+10 → X+20 → Z-5 → -Y100 순서로 빼내고, 자세(A, B, C)는 그대로인지 확인한다."""
    x, y, z = config.BRUSH_GRIP[:3]
    angles = list(config.BRUSH_GRIP[3:])
    goals = []
    for step in pick.pull_out_steps():
        if step[0] == "move":
            goals.append(step[2])
    assert goals[0] == [x, y, pytest.approx(z + 10.0)] + angles
    assert goals[1] == [pytest.approx(x + 20.0), y, pytest.approx(z + 10.0)] + angles
    assert goals[2] == [pytest.approx(x + 20.0), y, pytest.approx(z + 5.0)] + angles
    assert goals[3] == [pytest.approx(x + 20.0), pytest.approx(y - 100.0), pytest.approx(z + 5.0)] + angles


def test_put_back_is_exact_reverse_of_pull_out():
    """반납의 마지막 네 이동이 빼내기 자리들을 거꾸로 지나 파지점에서 끝나는지 확인한다."""
    goals = []
    for step in put_back.plant_steps():
        if step[0] == "move":
            goals.append(step[2])
    # 2026-12-17 HMI: 마지막 꽂기(파지점으로 Z -10)는 빼고 lifted 에서 놓는다
    assert goals[-3:] == [pick.lowered_pose(), pick.shifted_pose(), pick.lifted_pose()]
    assert put_back.leave_steps()[-1][2] == list(config.HOME_POSE)


def test_tcp_switches_to_brush_and_back():
    """빼낸 뒤 TCP·툴 무게를 붓으로, 반납 전에 그리퍼로 되돌리는지 확인한다."""
    names = []
    for step in pick.pull_out_steps() + put_back.plant_steps():
        if step[0] == "tcp" or step[0] == "tool":
            names.append(step[2])
    assert names == ["Brush", "Brush_Weight", "GripperDA_v1", "Tool Weight"]


def test_swing_is_5_degrees_and_last_hole_3():
    """①~③은 J6 ±5도, 마지막 ④만 ±3도로 흔들고, 흔들기는 구멍마다 3번(+, -, 0)인지 확인한다."""
    labels = []
    for step in paint.paint_steps():
        if step[0] == "j6":
            labels.append(step[1])
    assert len(labels) == 4 * 3
    # 2026-12-17 HMI: 칠 순서 A(④)→B(③)→C(①)→D(②), A 칸만 ±3도
    assert labels[0] == "2판 ④ · J6 +3도"
    assert labels[1] == "2판 ④ · J6 -3도"
    assert labels[6] == "2판 ①(5번) · J6 +5도"
    assert labels[7] == "2판 ①(5번) · J6 -5도"
    assert labels[9] == "2판 ② · J6 +5도"


def test_brush_is_vertical_while_painting():
    """붓칠 자세에서 붓 축(TCP Z축)이 Base 바로 아래를 향하는지 확인한다(기울기 0.01도 이내)."""
    axis = frames.rotation(paint.vertical_angles()).apply([0.0, 0.0, 1.0])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -axis[2]))))
    assert tilt < 0.01


def test_frames_round_trip():
    """그리퍼 → 붓 끝 → 그리퍼로 바꾸면 원래 자세로 돌아오는지 확인한다."""
    start = pick.carry_pose()
    back = frames.brush_to_grip(frames.grip_to_brush(start))
    for index in range(6):
        assert back[index] == pytest.approx(start[index], abs=1e-4)


def test_first_program_is_joint_move_from_current_pose():
    """첫 DRL이 속도 50%, 그리퍼 툴 무게·TCP 선택 뒤 접근점으로 관절 이동(movejx, 해 2)하는지 확인한다."""
    first = stages.stages()[0][1][0]
    assert first[2].splitlines() == [
        "change_operation_speed(50)",
        'set_tool("Tool Weight")',
        'set_tcp("GripperDA_v1")',
        "movejx(posx(300.690000, 494.880000, 243.170000, 93.900000, 90.280000, 91.070000), "
        "v=45.0, a=60.0, ref=DR_BASE, sol=2)",  # 2026-12-17 HMI START_JOINT_V 30 → 45
    ]


def test_drl_has_no_korean():
    """로봇에 보내는 DRL 문자열에 한글 등 ASCII가 아닌 글자가 없는지 확인한다."""
    for _, actions in stages.stages():
        for action in actions:
            if action[0] == "drl":
                assert action[2].isascii()


def test_settings_complete():
    """설정 미정 항목이 없는지, 여는 폭이 잡는 폭보다 좁으면 잡아내는지 확인한다."""
    assert config.missing_settings() == []


def test_open_width_not_wider_than_grip_is_caught(monkeypatch):
    """여는 폭이 잡는 폭 이하이면 OPEN_WIDTH_MM을 미정으로 알리는지 확인한다."""
    monkeypatch.setattr(config, "OPEN_WIDTH_MM", 12.0)
    assert "OPEN_WIDTH_MM" in config.missing_settings()


# ── 3. 그리퍼와 실행 순서 (가짜 로봇) ────────────────────────────
class FakeRg2:
    """RG2 흉내. 명령마다 정해 둔 상태 목록을 차례로 돌려주고, 보낸 명령 글자를 기록한다."""

    def __init__(self, replies_per_command):
        """replies_per_command: 명령마다 돌려줄 (동작 중, 파지 감지, 폭 mm) 목록의 리스트."""
        self.replies_per_command = replies_per_command
        self.commands = []
        self.replies = []

    def send(self, robot, command):
        """명령을 기록하고, 숫자 폭 명령이면 그 뒤에 돌려줄 상태 목록을 준비한다."""
        self.commands.append(command)
        if command not in ("i", "d"):
            count = len(self.commands_with_width())
            self.replies = list(self.replies_per_command[count - 1])

    def commands_with_width(self):
        """보낸 명령 중 폭 명령(숫자)만 반환한다."""
        result = []
        for command in self.commands:
            if command not in ("i", "d"):
                result.append(command)
        return result

    def read(self, robot):
        """다음 상태를 돌려준다. 목록 끝에서는 마지막 상태를 계속 돌려준다."""
        if len(self.replies) > 1:
            return self.replies.pop(0)
        return self.replies[0]


def use_fake_rg2(monkeypatch, fake):
    """그리퍼 동작(robot_common.gripper)이 실제 서비스 대신 FakeRg2를 쓰게 한다. 기다리는 시간과 상태 검사도 없앤다."""
    monkeypatch.setattr(common_gripper.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(common_gripper, "require_ready", lambda robot: None)
    monkeypatch.setattr(rg2, "send", fake.send)
    monkeypatch.setattr(rg2, "read_status", fake.read)


def test_wait_ignores_early_not_busy_while_width_changes(monkeypatch):
    """동작 중 표시가 꺼져 있어도 폭이 바뀌는 중이면 기다렸다가 멈춘 폭(30 mm)을 읽는지 확인한다."""
    fake = FakeRg2([[(False, False, 12.0), (False, False, 20.0), (False, False, 27.4), (False, False, 30.0)]])
    use_fake_rg2(monkeypatch, fake)
    gripper.set_width(None, "열기", 30.0)
    assert fake.commands == ["300"]


def test_open_resends_when_short_then_stops_after_limit(monkeypatch):
    """덜 열리면 같은 열기 명령을 다시 보내고, 3번 모두 덜 열리면 중단하는지 확인한다."""
    fake = FakeRg2([[(False, False, 27.4)], [(False, False, 30.0)]])
    use_fake_rg2(monkeypatch, fake)
    gripper.set_width(None, "열기", 30.0)
    assert fake.commands == ["300", "300"]

    fake = FakeRg2([[(False, False, 27.4)]] * 3)
    use_fake_rg2(monkeypatch, fake)
    with pytest.raises(SystemExit):
        gripper.set_width(None, "열기", 30.0)
    assert fake.commands == ["300"] * 3


def test_open_tolerance_2mm(monkeypatch):
    """열기 허용 오차는 2 mm: 실물에서 반복된 28.8 mm(30 mm 요청)는 재전송 없이 통과, 27.9 mm는 3번 뒤 중단."""
    assert common_config.OPEN_TOL_MM == 2.0
    fake = FakeRg2([[(False, False, 28.8)]])
    use_fake_rg2(monkeypatch, fake)
    gripper.set_width(None, "열기", 30.0)
    assert fake.commands == ["300"]

    fake = FakeRg2([[(False, False, 27.9)]] * 3)
    use_fake_rg2(monkeypatch, fake)
    with pytest.raises(SystemExit):
        gripper.set_width(None, "열기", 30.0)
    assert fake.commands == ["300"] * 3


def test_grip_is_not_resent(monkeypatch):
    """붓 잡기(12 mm)는 손잡이 때문에 넓게 멈춰도 다시 보내지 않는지 확인한다."""
    fake = FakeRg2([[(False, True, 18.0)]])
    use_fake_rg2(monkeypatch, fake)
    gripper.set_width(None, "잡기", 12.0)
    assert fake.commands == ["120"]


def test_force_30n_goes_to_zero_then_up(monkeypatch):
    """힘 30 N은 "d" 16번(0 N) 뒤 "i" 12번으로 맞추는지, 맞출 수 없는 값은 아무것도 보내지 않는지 확인한다."""
    fake = FakeRg2([])
    use_fake_rg2(monkeypatch, fake)
    gripper.set_force(None, "힘", 30.0)
    assert fake.commands == ["d"] * 16 + ["i"] * 12
    for force in (0.0, 31.0, 45.0):
        fake.commands = []
        with pytest.raises(SystemExit):
            gripper.set_force(None, "힘", force)
        assert fake.commands == []


def fake_cycle(monkeypatch, answer):
    """run_brush_oil의 점검을 건너뛰고, 실행되는 동작 종류를 기록하는 목록을 반환한다. answer는 작업자 입력이다."""
    done = []
    monkeypatch.setattr(cycle, "check_robot", lambda robot: None)
    monkeypatch.setattr("builtins.input", lambda prompt: done.append("asked") or answer)
    monkeypatch.setattr(cycle, "run_action", lambda robot, action: done.append(action[0]))
    return done


def test_run_brush_oil_asks_go_once_then_runs_everything(monkeypatch):
    """GO를 한 번만 묻고, 모든 동작을 순서대로 실행한 뒤 True를 반환하는지 확인한다."""
    done = fake_cycle(monkeypatch, "GO")
    assert cycle.run_brush_oil(None) is True
    expected = ["asked"]
    for _, actions in stages.stages():
        for action in actions:
            expected.append(action[0])
    assert done == expected


def test_run_brush_oil_without_go_moves_nothing(monkeypatch):
    """GO가 아니면 아무 동작도 실행하지 않고 False를 반환하는지 확인한다."""
    done = fake_cycle(monkeypatch, "no")
    assert cycle.run_brush_oil(None) is False
    assert done == ["asked"]


def test_run_brush_oil_confirm_false_skips_question(monkeypatch):
    """상위 공정에서 confirm=False로 부르면 묻지 않고 바로 실행하는지 확인한다."""
    done = fake_cycle(monkeypatch, "GO")
    assert cycle.run_brush_oil(None, confirm=False) is True
    assert "asked" not in done


class FakeArm:
    """관절각·TCP·현재 자세 조회와 역기구학만 흉내 내는 가짜 로봇. 이동 명령을 받으면 시험 실패다."""

    def __init__(self, tcp, pose=None):
        """현재 TCP 이름과 현재 자세를 저장한다."""
        self.tcp = tcp
        self.pose = pose
        self.requests = []
        self.srv = SimpleNamespace(GetCurrentPosj="posj", GetCurrentTcp="tcp", Ikin="ikin", GetCurrentPosx="posx")

    def call(self, service, path, **fields):
        """서비스 종류에 따라 미리 정한 값을 돌려준다."""
        self.requests.append((path, fields))
        if service == "posj":
            return SimpleNamespace(pos=[0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
        if service == "ikin":
            return SimpleNamespace(conv_posj=[23.3, 18.0, 121.0, 104.8, 76.9, -46.4])
        if service == "posx":
            return SimpleNamespace(task_pos_info=[SimpleNamespace(data=self.pose)])
        return SimpleNamespace(info=self.tcp)

    def start(self, code):
        """이동 명령은 허용하지 않는다."""
        raise AssertionError("조회만 하는 함수가 이동 명령을 보냈습니다.")


def test_show_start_reports_largest_joint_change():
    """접근점(해 2, Base 기준)을 역기구학으로 물어 가장 크게 도는 관절의 이동량(도)을 반환하는지 확인한다."""
    arm = FakeArm("GripperDA_v1")
    assert cycle.show_start(arm) == pytest.approx(104.8)
    ikin = []
    for path, fields in arm.requests:
        if path == "motion/ikin":
            ikin.append(fields)
    assert ikin[0]["pos"] == pick.approach_pose()
    assert ikin[0]["sol_space"] == 2
    assert ikin[0]["ref"] == 0


def test_arrival_converts_when_tcp_differs():
    """붓 끝 목표인데 그리퍼 TCP로 읽히면 계산으로 바꿔 비교하고, 3 mm 넘게 다르면 중단하는지 확인한다."""
    goal = paint.end_pose()
    same_place = frames.brush_to_grip(goal)
    robot_link.check_arrival(FakeArm("GripperDA_v1", same_place), goal, "Brush")
    far = list(same_place)
    far[0] += 5.0
    with pytest.raises(SystemExit):
        robot_link.check_arrival(FakeArm("GripperDA_v1", far), goal, "Brush")


# ── 4. robot_common 공용 함수 재사용 ─────────────────────────────
class FakeController:
    """실물 여부, 정지·대기, 운전 모드만 흉내 내는 가짜 로봇. robot_common 검사 함수가 부르는 것만 있다."""

    def __init__(self, system, mode):
        """system: 0이면 실물, 그 밖은 가상. mode: 1 자동, 0 수동."""
        self.system = system
        self.mode = mode
        self.idle_checked = False
        self.srv = SimpleNamespace(GetRobotSystem="system")

    def call(self, service, path, **fields):
        """실물 여부 조회에 답한다."""
        return SimpleNamespace(robot_system=self.system)

    def check_idle(self):
        """정지·대기 확인을 했다고 기록한다."""
        self.idle_checked = True

    def get_mode(self):
        """운전 모드를 돌려준다."""
        return self.mode


def test_robot_link_uses_robot_common_functions():
    """현재 TCP 조회와 상태 검사가 robot_common 공용 함수를 그대로 쓰는지 확인한다(중복 코드 없음)."""
    from robot_common import robot_mode, tcp

    assert robot_link.current_tcp is tcp.current_tcp
    assert robot_link.require_real is robot_mode.require_real
    assert robot_link.require_idle_mode is robot_mode.require_idle_mode


def test_check_ready_passes_real_idle_automatic():
    """실물 + 정지·대기 + 자동 모드면 통과하고, 정지·대기 확인을 했는지 확인한다."""
    robot = FakeController(0, 1)
    robot_link.check_ready(robot)
    assert robot.idle_checked


@pytest.mark.parametrize("system, mode", [(1, 1), (0, 0)])
def test_check_ready_stops_on_virtual_or_manual(system, mode):
    """가상 제어기(robot_system 1)이거나 수동 모드(0)이면 중단하는지 확인한다."""
    with pytest.raises(SystemExit):
        robot_link.check_ready(FakeController(system, mode))


def painted(monkeypatch, balls):
    from step1_brush_oil.brush_oil import paint
    monkeypatch.setattr(config, "BALLS", balls)
    downs = [s for s in paint.paint_steps() if s[1].endswith("더 내려가기")]
    swings = [s for s in paint.paint_steps() if s[0] == "j6" and "흔들기 끝" not in s[1]]
    return [s[1].split()[1] for s in downs], swings


def test_paints_ordered_count_in_step2_order(monkeypatch):
    """2026-12-17 HMI: 주문 개수만큼 step2 놓는 순서 A(④)→B(③)→C(①)→D(②)로 칠한다."""
    assert painted(monkeypatch, 1)[0] == ["④"]
    assert painted(monkeypatch, 2)[0] == ["④", "③"]
    assert painted(monkeypatch, 3)[0] == ["④", "③", "①(5번)"]
    assert painted(monkeypatch, 4)[0] == ["④", "③", "①(5번)", "②"]


def test_a_cell_swings_3_degrees(monkeypatch):
    from step1_brush_oil.brush_oil import paint
    assert paint.swing_degree("④") == config.LAST_HOLE_SWING_DEG == 3.0
    assert paint.swing_degree("③") == config.SWING_DEG == 5.0
    _, swings = painted(monkeypatch, 2)
    assert [s[1].split("J6 ")[1] for s in swings] == ["+3도", "-3도", "+5도", "-5도"]


def test_brush_released_10mm_above_without_planting():
    """2026-12-17 HMI: 반납은 X -20 뒤 그 높이(파지점 + 10 mm)에서 그리퍼를 열고, 같은 높이로 빠져나온다."""
    from step1_brush_oil.brush_oil import pick, put_back
    plant = put_back.plant_steps()
    assert plant[-1][2] == pick.lifted_pose()
    assert plant[-1][2][2] == pytest.approx(pick.grip_pose()[2] + 10.0)
    assert not any("내려 붓 꽂기" in s[1] for s in plant)
    leave = put_back.leave_steps()[0][2]
    assert leave[2] == pytest.approx(plant[-1][2][2]) and leave[1] == pytest.approx(plant[-1][2][1] - 50.0)
