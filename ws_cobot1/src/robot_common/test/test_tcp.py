"""TCP와 모드 변경을 모의하고 잘못된 상태에서 후속 요청이 없는지 확인한다.
ws_dsr·ws_cobot1 의 setup.bash 를 source 한 뒤 실행한다.
cd ws_cobot1/src/robot_common
python3 -m pytest -q test/test_tcp.py
실제 노드나 장비 없이 조회 전용, 성공 순서, 오류 차단 테스트가 통과해야 한다.
"""
from types import SimpleNamespace

import pytest
from dsr_msgs2 import srv

from robot_common.config import AUTOMATIC, GRIPPER_TCP, MANUAL, SKEWER_TCP
from robot_common.tcp import prepare_tcp


class Robot:
    """ROS 메시지 형식과 변경 순서를 확인하는 가짜 로봇이다."""

    def __init__(self):
        """자동 대기 중인 꼬치 TCP에서 그리퍼 공정을 준비한다."""
        self.srv = srv
        self.tcp = GRIPPER_TCP
        self.active = SKEWER_TCP
        self.mode = AUTOMATIC
        self.system = 0
        self.idle = True
        self.writes = []
        self.fault = None

    def call(self, service, path, **fields):
        """실제 ROS 요청 형식을 검사하고 설정한 오류를 재현한다."""
        service.Request(**fields)
        if path == "system/get_robot_system":
            return SimpleNamespace(robot_system=self.system)
        if path == "tcp/get_current_tcp":
            return SimpleNamespace(info=self.active)
        assert path == "tcp/set_current_tcp"
        assert self.mode == MANUAL
        self.writes.append(fields["name"])
        if self.fault == "timeout":
            raise SystemExit("응답 없음")
        if self.fault != "ignored":
            self.active = fields["name"]
        if self.fault == "busy":
            self.idle = False
        return SimpleNamespace(success=True)

    def check_idle(self):
        """대기 상태가 아니면 중단한다."""
        if not self.idle:
            raise SystemExit("대기 미확인")

    def get_mode(self):
        """모의 제어기 운전 모드를 반환한다."""
        return self.mode

    def set_mode(self, mode):
        """모드 변경 무시와 외부 TCP 변경을 모의한다."""
        self.writes.append(mode)
        if self.fault == "manual" and mode == MANUAL:
            return
        if self.fault == "auto" and mode == AUTOMATIC:
            return
        self.mode = mode
        if self.fault == "external" and mode == MANUAL:
            self.active = "other"
        if self.fault == "late" and mode == AUTOMATIC:
            self.active = "other"


@pytest.mark.parametrize("target,active", [(GRIPPER_TCP, SKEWER_TCP), (SKEWER_TCP, GRIPPER_TCP)])
def test_success(target, active):
    """양방향 전환 뒤 동일한 TCP를 다시 준비할 때는 변경하지 않는다."""
    robot = Robot()
    robot.tcp = target
    robot.active = active
    assert prepare_tcp(robot, target, allow_change=True)
    assert not prepare_tcp(robot, allow_change=True)
    assert not prepare_tcp(robot)
    assert robot.writes == [MANUAL, target, AUTOMATIC]


@pytest.mark.parametrize("flag", [False, None, "True", 1])
def test_read_only(flag):
    """명시적인 참값 이외에는 변경 요청을 보내지 않는다."""
    robot = Robot()
    with pytest.raises(SystemExit, match="조회 전용"):
        prepare_tcp(robot, allow_change=flag)
    assert not robot.writes


@pytest.mark.parametrize("field,value", [
    ("system", 1), ("system", 2), ("mode", MANUAL), ("mode", 2),
    ("idle", False), ("tcp", "unknown"),
])
def test_blocked(field, value):
    """가상 환경, 잘못된 모드, 미정지, 미등록 목표는 변경 전에 차단한다."""
    robot = Robot()
    setattr(robot, field, value)
    with pytest.raises(SystemExit):
        prepare_tcp(robot, allow_change=True)
    assert not robot.writes


def test_wrong_process():
    """허용된 TCP라도 공정에 지정된 목표와 다르면 차단한다."""
    robot = Robot()
    with pytest.raises(SystemExit):
        prepare_tcp(robot, SKEWER_TCP, allow_change=True)
    assert not robot.writes


@pytest.mark.parametrize("fault,count", [
    ("manual", 1), ("external", 1), ("timeout", 2), ("ignored", 2),
    ("busy", 2), ("auto", 3), ("late", 3),
])
def test_abort(fault, count):
    """변경 도중의 실패는 자동 재시도와 후속 모드 전환 없이 중단한다."""
    robot = Robot()
    robot.fault = fault
    with pytest.raises(SystemExit, match="TCP 준비 중단"):
        prepare_tcp(robot, allow_change=True)
    assert robot.writes == [MANUAL, GRIPPER_TCP, AUTOMATIC][:count]
