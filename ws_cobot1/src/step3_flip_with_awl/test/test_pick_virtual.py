"""가상 집기의 모의 통신 시험. 실제 ROS 통신, 팔 이동, 그리퍼 구동은 없다.

teamsod 후 패키지 루트에서 python3 -m pytest -q test/test_pick_virtual.py 실행.
가상 환경만 허용하며 조회 전용, 동작 순서, 도중 실물 응답 차단을 확인한다.
"""
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from step3_flip_with_awl.pick import virtual
from step3_flip_with_awl.pick.config import P_HOME

pytest.importorskip("dsr_msgs2.srv")
pytest.importorskip("onrobot_rg_msgs.srv")


class FakeRobot(virtual.VirtualPick):
    """실제 ROS 서비스 메시지를 만들되 전송은 가짜 응답으로 대체한다."""

    def __init__(self):
        """가상 플랜지와 그리퍼 서비스 정보를 준비한다."""
        node = Mock()
        node.get_service_names_and_types_by_node.return_value = [
            (virtual.GRIPPER, ["onrobot_rg_msgs/srv/SetCommand"])]
        super().__init__(node)
        self.system = 1
        self.events = []
        self.home = [366., 5., 420., 90., 179., 90.]
        self.pose = self.home

    def call(self, service, path, **fields):
        """요청 형식을 검사하고 이동과 그리퍼 명령만 순서대로 기록한다."""
        request = service.Request(**fields)
        if path == "motion/fkin":
            if list(request.pos) == virtual.HOME:
                return SimpleNamespace(conv_posx=self.home)
            return SimpleNamespace(conv_posx=self.goal)
        if path == "motion/ikin":
            self.goal = list(request.pos)
            return SimpleNamespace(conv_posj=[1.] * 6)
        if path == "motion/move_joint":
            self.events.append("home")
        if path == "motion/move_line":
            self.pose = list(request.pos)
            self.events.append("line")
        if path == virtual.GRIPPER:
            self.events.append(request.command)
        return SimpleNamespace(robot_system=self.system, robot_state=1, robot_mode=1,
                               info="", task_pos_info=[SimpleNamespace(data=self.pose)])


def test_environment(monkeypatch):
    """다른 도메인에서는 ROS를 시작하기 전에 중단한다."""
    monkeypatch.setenv("ROS_DOMAIN_ID", "31")
    with pytest.raises(SystemExit):
        virtual.check_environment()


def test_home():
    """홈에서 그리퍼 좌표를 변환하면 가상 플랜지 기준점으로 돌아와야 한다."""
    home = FakeRobot().home
    virtual.verify(virtual.flange_target(P_HOME, home), home)


def test_default_lift(monkeypatch):
    """가상 명령의 기본 상승량과 최종 자세를 실제 ROS 연결 없이 확인한다."""
    robot = FakeRobot()
    import rclpy
    for name in ("init", "create_node", "ok", "shutdown"):
        monkeypatch.setattr(rclpy, name, Mock())
    monkeypatch.setattr(virtual, "check_environment", Mock())
    monkeypatch.setattr(virtual, "VirtualPick", Mock(return_value=robot))
    monkeypatch.setattr(virtual.time, "sleep", Mock())
    monkeypatch.setattr(sys, "argv", ["pick_virtual", "--run"])
    virtual.main()
    down, up = robot.plan(100)[-2:]
    assert robot.pose == pytest.approx(up)
    assert robot.pose[2] - down[2] == pytest.approx(100)


@pytest.mark.parametrize("lift", [None, 0, 30, 100])
def test_sequence(monkeypatch, lift):
    """계산 중에는 움직이지 않고 0 mm 설정에서는 마지막 상승을 생략한다."""
    monkeypatch.setattr(virtual.time, "sleep", Mock())
    robot = FakeRobot()
    targets = robot.plan(lift)
    assert not robot.events
    robot.run(targets, 5, lift)
    expected = ["home", "o", "line", "line", "line", "c"]
    if lift != 0:
        expected.append("line")
    assert robot.events == expected


def test_real_blocked():
    """계획 후 가상 모드가 해제되면 첫 명령도 보내지 않는다."""
    robot = FakeRobot()
    targets = robot.plan(None)
    robot.system = 0
    with pytest.raises(SystemExit, match="가상 모드"):
        robot.run(targets, 5, None)
    assert not robot.events


def test_gripper_blocked():
    """가상 그리퍼 소유 관계가 확인되지 않으면 중단한다."""
    robot = FakeRobot()
    robot.node.get_service_names_and_types_by_node.return_value = []
    with pytest.raises(SystemExit, match="가상 그리퍼"):
        robot.plan(None)
    assert not robot.events
