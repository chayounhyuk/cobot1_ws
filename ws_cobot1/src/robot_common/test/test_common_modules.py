"""robot_common에 새로 모은 공통 모듈(2026-12-16)을 로봇 없이 검증한다.

목적: 옮긴 값이 원본(step3·step5·step1)과 같은지, 그리퍼 열기·잡기·힘, DRL 문장, 환경 검사, 가상 계산이 그대로 동작하는지 확인한다.
실행 환경: 오프라인. ROS 노드나 로봇에 연결하지 않는다(가짜 객체 사용).
준비 조건: teamsod로 팀 환경을 불러온다.
실행 방법 (ws_cobot1/src/robot_common에서): python3 -m pytest -q test
기대 결과: 모든 검사 통과.
"""
import importlib
import math

import pytest

from robot_common import (checks, config, connection, geometry, gripper, motion_settings, poses, rg2,
                          virtual, virtual_motion)


# ── 1. 값 고정 (원본과 같은 숫자) ───────────────────────────────
def test_values_match_originals():
    """홈 자세, 경로 검사 설정, RG2 서비스와 그리퍼 기준이 옮기기 전 값과 같다."""
    assert poses.HOME == [0, 0, 90, 0, 90, 0]
    assert poses.P_HOME == [366.11, 5.08, 216.45, 89.96, -179.91, 90.04]
    assert (motion_settings.ANGLE_STEP, motion_settings.STEP, motion_settings.MAX_CHANGE) == (2.0, 5, 10)
    assert motion_settings.LIMITS == (360, 360, 150, 360, 360, 360) and motion_settings.MARGIN == 5
    assert (motion_settings.BASE_ROT_V, motion_settings.ROT_A) == (3, 6)
    assert checks.CLASSROOM_SERVER == "172.24.3.240:11811"
    assert config.RG2_COMMAND_SERVICE == "/onrobot/sendCommand"
    assert (config.RG2_STATUS_SERVICE, config.RG2_UNIT) == ("/dsr01/rg2/status", 65)
    assert (config.OPEN_TOL_MM, config.OPEN_RESEND_COUNT, config.FORCE_DOWN_COUNT) == (2.0, 2, 16)
    assert (virtual.JOINT_SPEED, virtual.JOINT_ACCEL) == (25.0, 30.0)


def test_import_moves_nothing():
    """모듈을 불러오기만 해서는 ROS(rclpy)를 초기화하지 않는다."""
    for name in ("connection", "gripper", "rg2", "virtual", "virtual_motion"):
        importlib.import_module(f"robot_common.{name}")
    import rclpy
    assert not rclpy.ok()


# ── 2. RG2 그리퍼 (가짜 서비스) ─────────────────────────────────
class FakeRg2:
    """RG2 흉내. 폭 명령마다 정해 둔 상태 목록을 차례로 돌려주고, 보낸 명령 글자를 기록한다."""

    def __init__(self, replies_per_command):
        """replies_per_command: 폭 명령마다 돌려줄 (동작 중, 파지 감지, 폭 mm) 목록의 리스트."""
        self.replies_per_command = replies_per_command
        self.commands = []
        self.replies = []

    def send(self, robot, command):
        """명령을 기록하고, 숫자 폭 명령이면 그 뒤에 돌려줄 상태 목록을 준비한다."""
        self.commands.append(command)
        if command not in ("i", "d"):
            count = 0
            for sent in self.commands:
                if sent not in ("i", "d"):
                    count += 1
            self.replies = list(self.replies_per_command[count - 1])

    def read(self, robot):
        """다음 상태를 돌려준다. 목록 끝에서는 마지막 상태를 계속 돌려준다."""
        if len(self.replies) > 1:
            return self.replies.pop(0)
        return self.replies[0]


def use_fake(monkeypatch, fake):
    """gripper.py가 실제 서비스 대신 FakeRg2를 쓰게 하고 기다리는 시간과 상태 검사를 없앤다."""
    monkeypatch.setattr(gripper.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(gripper, "require_ready", lambda robot: None)
    monkeypatch.setattr(rg2, "send", fake.send)
    monkeypatch.setattr(rg2, "read_status", fake.read)


def test_open_waits_for_still_width(monkeypatch):
    """동작 중 표시가 꺼져 있어도 폭이 바뀌는 중이면 기다렸다가 멈춘 폭(30 mm)을 읽는다."""
    fake = FakeRg2([[(False, False, 12.0), (False, False, 20.0), (False, False, 27.4), (False, False, 30.0)]])
    use_fake(monkeypatch, fake)
    gripper.open_gripper(None, "열기", 30.0)
    assert fake.commands == ["300"]


def test_open_tolerance_and_resend(monkeypatch):
    """기본 허용 2 mm: 28.8 mm는 통과, 27.9 mm는 3번 보낸 뒤 중단. tol_mm으로 step마다 바꿀 수 있다."""
    fake = FakeRg2([[(False, False, 28.8)]])
    use_fake(monkeypatch, fake)
    gripper.open_gripper(None, "열기", 30.0)
    assert fake.commands == ["300"]

    fake = FakeRg2([[(False, False, 27.4)], [(False, False, 30.0)]])
    use_fake(monkeypatch, fake)
    gripper.open_gripper(None, "열기", 30.0)
    assert fake.commands == ["300", "300"]

    fake = FakeRg2([[(False, False, 27.9)]] * 3)
    use_fake(monkeypatch, fake)
    with pytest.raises(SystemExit):
        gripper.open_gripper(None, "열기", 30.0)
    assert fake.commands == ["300"] * 3

    fake = FakeRg2([[(False, False, 28.8)]] * 3)
    use_fake(monkeypatch, fake)
    with pytest.raises(SystemExit):
        gripper.open_gripper(None, "열기", 30.0, tol_mm=1.0)


def test_grip_is_not_resent(monkeypatch):
    """잡기는 물체 때문에 넓게 멈춰도 다시 보내지 않는다(45 mm 같은 넓은 잡기 폭도 마찬가지)."""
    fake = FakeRg2([[(False, True, 18.0)]])
    use_fake(monkeypatch, fake)
    gripper.grip(None, "잡기", 12.0)
    assert fake.commands == ["120"]
    fake = FakeRg2([[(False, True, 50.0)]])
    use_fake(monkeypatch, fake)
    gripper.grip(None, "넓게 잡기", 45.0)
    assert fake.commands == ["450"]


def test_force_goes_to_zero_then_up(monkeypatch):
    """힘 30 N은 "d" 16번(0 N) 뒤 "i" 12번, 맞출 수 없는 값은 아무것도 보내지 않는다."""
    fake = FakeRg2([])
    use_fake(monkeypatch, fake)
    gripper.set_force(None, "힘", 30.0)
    assert fake.commands == ["d"] * 16 + ["i"] * 12
    for force in (0.0, 31.0, 45.0):
        fake.commands = []
        with pytest.raises(SystemExit):
            gripper.set_force(None, "힘", force)
        assert fake.commands == []


def test_read_status_format():
    """상태 응답(JSON)을 (동작 중, 파지 감지, 폭)으로 바꾸고, 장치 번호나 비트가 다르면 중단한다."""
    class Reply:
        """가짜 Trigger 응답."""

        def __init__(self, message):
            """응답 글자를 저장한다."""
            self.success = True
            self.message = message

    class Robot:
        """정해 둔 응답 하나를 돌려주는 가짜 로봇."""

        def __init__(self, message):
            """응답 글자를 저장한다."""
            self.message = message

        def call(self, service, path):
            """상태 서비스 경로를 확인하고 응답을 돌려준다."""
            assert path == "/dsr01/rg2/status"
            return Reply(self.message)

    ok = '{"type": "rg2/v1", "unit": 65, "flags": 2, "width_mm": 28.8}'
    assert rg2.read_status(Robot(ok)) == (False, True, 28.8)
    with pytest.raises(SystemExit):
        rg2.read_status(Robot(ok.replace("65", "64")))
    with pytest.raises(SystemExit):
        rg2.read_status(Robot(ok.replace('"flags": 2', '"flags": 4')))


# ── 4. 환경·좌표 검사 ──────────────────────────────────────────
def test_check_environment(monkeypatch, capsys):
    """도메인 30 로컬, 또는 강의실 서버를 쓰는 도메인 30·31 을 허용한다 (2026-12-16 cha: step3 기준과 맞춤).

    강의실 서버를 쓸 때 SUBNET(/opt/ros/jazzy 기본값)은 허용하고 LOCALHOST 는 막는다.
    """
    for name in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_LOCALHOST_ONLY"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("ROS_DOMAIN_ID", "30")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    checks.check_environment()
    monkeypatch.setenv("ROS_DISCOVERY_SERVER", checks.CLASSROOM_SERVER)
    monkeypatch.setenv("ROS_SUPER_CLIENT", "TRUE")
    with pytest.raises(SystemExit, match="unset ROS_AUTOMATIC_DISCOVERY_RANGE"):
        checks.check_environment()
    for domain in ("30", "31"):
        monkeypatch.setenv("ROS_DOMAIN_ID", domain)
        monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
        checks.check_environment()
        monkeypatch.delenv("ROS_AUTOMATIC_DISCOVERY_RANGE")
        checks.check_environment()
    monkeypatch.setenv("ROS_DOMAIN_ID", "32")
    with pytest.raises(SystemExit):
        checks.check_environment()
    assert "강의실 서버" in capsys.readouterr().out


def test_limits_and_geometry():
    """관절 한계·손목 특이점 거부, 회전 차이 계산, 1 mm·1도 검사와 보간 개수를 확인한다."""
    checks.limits(poses.HOME)
    with pytest.raises(SystemExit):
        checks.limits([0, 0, 146, 0, 90, 0])
    with pytest.raises(SystemExit):
        checks.limits([0, 0, 90, 0, 2, 0])
    assert geometry.angle_between([0, 180, 0], [90, 180, 90]) == pytest.approx(0.0, abs=1e-6)
    assert geometry.angle_between([0, 0, 0], [0, 0, 90]) == pytest.approx(90.0)
    geometry.verify(list(poses.P_HOME), poses.P_HOME)
    moved = list(poses.P_HOME)
    moved[0] += 1.5
    with pytest.raises(SystemExit):
        geometry.verify(moved, poses.P_HOME)
    goal = list(poses.P_HOME)
    goal[2] += 50
    assert len(list(geometry.samples(poses.P_HOME, goal))) == 10


def test_check_result_and_same_joints():
    """정지 뒤 목표 XYZ 1 mm 검사와 홈 정지 거부, 관절 0.2도 비교를 확인한다."""
    target = [500.0, 0.0, 200.0, 0, 180, 0]
    connection.check_result([10, 0, 90, 0, 90, 0], [500.5, 0.0, 200.0, 0, 180, 0], target)
    with pytest.raises(SystemExit):
        connection.check_result(poses.HOME, target, target)
    with pytest.raises(SystemExit):
        connection.check_result([10, 0, 90, 0, 90, 0], [502.0, 0.0, 200.0, 0, 180, 0], target)
    assert connection.same_joints(poses.HOME, [0.1, 0, 90, 0, 90, 0])
    assert not connection.same_joints(poses.HOME, [0.3, 0, 90, 0, 90, 0])


# ── 5. 가상 시험 도구 계산 ─────────────────────────────────────
def test_virtual_helpers():
    """플랜지 변환(홈은 그대로), 가상 그리퍼 각도, 재생 시간, 경유점 나누기를 확인한다."""
    home_flange = [366.11, 5.08, 8.0, 89.96, -179.91, 90.04]
    flange = virtual.flange_target(poses.P_HOME, home_flange)
    assert flange[:3] == pytest.approx(home_flange[:3])
    assert geometry.angle_between(flange[3:], home_flange[3:]) == pytest.approx(0.0, abs=1e-6)
    with pytest.raises(ValueError):
        virtual.finger_angle(200.0)
    seconds = virtual.duration([0, 0, 0], [100, 0, 0], [0] * 6, [[10.0] * 6], 50.0)
    assert seconds == pytest.approx(max(1.0, 2.0, 10.0 / 25.0) * 1.5)
    points = []
    for i in range(107):
        points.append([float(i)] * 6)
    assert [len(c) for c in virtual_motion.split_points(points)] == [100, 7]
    assert virtual_motion.line_speed([50.0, 20.0]) == 50.0
    assert virtual_motion.joints_close([0.0] * 6, [0.005] + [0.0] * 5, 0.01)
    assert math.isfinite(float(virtual.finger_angle(10.0)))


def test_virtual_solve_picks_nearest_turn():
    """역기구학 답이 360도 넘어가도 직전 관절각에 가까운 쪽(±180도 안)을 고르고, 10도 넘게 바뀌면 중단한다."""
    class Robot:
        """정해 둔 역기구학·순기구학 답을 돌려주는 가짜 가상 로봇."""

        def __init__(self, answer):
            """역기구학 답(관절각 도)을 저장한다."""
            self.answer = answer

        def call(self, service, path, **fields):
            """역기구학 응답 흉내."""
            return type("Reply", (), {"conv_posj": self.answer})()

        def forward(self, joints):
            """순기구학 흉내: 항상 같은 플랜지 자세."""
            return [400.0, 0.0, 300.0, 0.0, 180.0, 0.0]

    flange = [400.0, 0.0, 300.0, 0.0, 180.0, 0.0]
    previous = [0.0, 0.0, 90.0, 0.0, 90.0, 170.0]
    joints = virtual.solve(Robot([0.0, 0.0, 90.0, 0.0, 90.0, -185.0]), 2, flange, previous)
    assert joints[5] == pytest.approx(175.0)
    with pytest.raises(SystemExit):
        virtual.solve(Robot([0.0, 0.0, 90.0, 0.0, 90.0, 150.0]), 2, flange, previous)


def test_first_call_waits_once_per_service(monkeypatch):
    """처음 쓰는 서비스는 1초 쉬고 첫 요청을 보낸다. 같은 서비스는 다시 쉬지 않는다 (2026-12-18 cha)."""
    import sys
    from types import SimpleNamespace
    from unittest import mock
    sleeps = []
    monkeypatch.setattr(connection.time, "sleep", sleeps.append)
    reply = SimpleNamespace(success=True)
    future = mock.Mock(**{"done.return_value": True, "result.return_value": reply})
    client = mock.Mock(**{"service_is_ready.return_value": True, "wait_for_service.return_value": True,
                          "call_async.return_value": future})
    node = mock.Mock(**{"create_client.return_value": client})
    monkeypatch.setitem(sys.modules, "rclpy", mock.Mock())
    monkeypatch.setitem(sys.modules, "dsr_msgs2", SimpleNamespace(srv=mock.Mock()))
    robot = connection.RobotLink(node, "GripperDA_v1")
    kind = mock.Mock()
    for _ in range(3):
        assert robot.call(kind, "system/get_robot_system") is reply
    robot.call(kind, "system/get_robot_mode")
    assert sleeps == [1.0, 1.0]


def test_read_only_query_is_asked_again_but_commands_are_not(monkeypatch):
    """읽기 전용 조회는 응답이 사라지면 최대 3번 다시 묻고, 동작 시작 같은 명령은 다시 보내지 않는다 (2026-12-18 cha)."""
    import sys
    from types import SimpleNamespace
    from unittest import mock
    monkeypatch.setattr(connection.time, "sleep", lambda s: None)
    reply = SimpleNamespace(success=True)
    lost = mock.Mock(**{"done.return_value": False})
    ok = mock.Mock(**{"done.return_value": True, "result.return_value": reply})
    client = mock.Mock(**{"service_is_ready.return_value": True, "wait_for_service.return_value": True})
    node = mock.Mock(**{"create_client.return_value": client})
    monkeypatch.setitem(sys.modules, "rclpy", mock.Mock())
    monkeypatch.setitem(sys.modules, "dsr_msgs2", SimpleNamespace(srv=mock.Mock()))
    robot = connection.RobotLink(node, "GripperDA_v1")
    kind = mock.Mock()
    client.call_async.side_effect = [lost, lost, ok]
    assert robot.call(kind, "system/get_robot_system") is reply      # 두 번 사라져도 세 번째에 받음
    client.call_async.side_effect = [lost, lost, lost]
    with pytest.raises(SystemExit, match="3번"):
        robot.call(kind, "drl/get_drl_state")
    client.call_async.reset_mock()
    client.call_async.side_effect = [lost, ok]
    with pytest.raises(SystemExit):
        robot.call(kind, "drl/drl_start", robot_system=0, code="x")   # 명령은 한 번만
    assert client.call_async.call_count == 1


def test_failure_before_motion_exits_3(monkeypatch):
    """팔 이동 명령(DRL)을 보내기 전 실패면 종료 코드 3, 보낸 뒤 실패는 원래대로 (2026-12-18 cha)."""
    monkeypatch.setattr(connection, "MOTION_SENT", False)

    def comm_fail():
        raise SystemExit("system/get_robot_system 응답 없음")
    with pytest.raises(SystemExit) as caught:
        connection.run_safely(comm_fail)
    assert caught.value.code == 3
    with pytest.raises(SystemExit) as caught:          # GO 미입력 같은 다른 코드는 그대로
        connection.run_safely(lambda: (_ for _ in ()).throw(SystemExit(4)))
    assert caught.value.code == 4
    monkeypatch.setattr(connection, "MOTION_SENT", True)
    with pytest.raises(SystemExit) as caught:
        connection.run_safely(comm_fail)
    assert caught.value.code == "system/get_robot_system 응답 없음"
