"""teamsod 후 python3 -m pytest -q test/test_katsuobushi_virtual.py 실행.
가상 ROS에 접속하지 않고 M0609 모델로 가상 실행의 가쓰오부시 연결 경로를 검사한다.
이 파일의 robot 준비 함수는 test_model.py도 사용한다.
"""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from robot_common.geometry import rotation
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from step5_apply_sauce.virtual import katsuobushi_virtual as demo


@pytest.fixture
def robot(monkeypatch):
    """팀 M0609 관절 모델과 실제 ROS 요청 형식으로 가상 서비스 응답을 모의한다."""
    monkeypatch.setenv("ROS_DOMAIN_ID", "30")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    for key in ("ROS_STATIC_PEERS", "ROS_SUPER_CLIENT", "ROS_DISCOVERY_SERVER"):
        monkeypatch.delenv(key, raising=False)
    from robot_common.m0609_model import model
    frames = model()
    seed = demo.RETREAT_JOINTS.copy()
    arm = Mock()
    arm.events = []
    arm.line_ends = []
    arm.current = demo.HOME

    def forward(joints):
        """관절각으로 플랜지 위치(mm)와 ZYZ 자세(도)를 계산한다."""
        xyz = np.zeros(3)
        rot = Rotation.identity()
        for (origin, fixed), angle in zip(frames, joints):
            xyz += rot.apply(origin)
            rot = rot * fixed * Rotation.from_euler("z", angle, degrees=True)
        return xyz.tolist() + rot.as_euler("ZYZ", degrees=True).tolist()

    def solve(pose):
        """직전 관절각에서 시작해 다음 플랜지 자세를 계산한다."""
        def error(joints):
            """목표와의 거리 및 회전 오차를 반환한다."""
            actual = forward(joints)
            delta = rotation(actual).inv() * rotation(pose)
            return np.r_[np.subtract(actual[:3], pose[:3]), delta.as_rotvec()*200]
        seed[:] = least_squares(error, seed).x.tolist()
        return seed.copy()

    def call(service, path, **fields):
        """요청 메시지를 생성해 필드와 자료형을 확인한다."""
        service.Request(**fields)
        if path == "aux_control/get_solution_space":
            return SimpleNamespace(sol_space=2)
        if path == "motion/ikin":
            return SimpleNamespace(conv_posj=solve(fields["pos"]))
        if path == "motion/move_spline_joint":
            arm.current = list(fields["pos"][-1].data)
            seed[:] = arm.current
            arm.events.append("spline")
            return
        if path == "motion/move_joint":
            arm.current = fields["pos"]
            arm.events.append("init")
            seed[:] = arm.current
            return
        assert path == "aux_control/get_current_posj"
        return SimpleNamespace(pos=arm.current)

    def line(label, point, speed, accel):
        """모의 팔의 실제 자세에서 출발해 직선 구간을 따라 관절각을 연속 계산한다."""
        # 조회용 IK의 마지막 계산값은 실제 팔의 시작 자세가 아니다.
        seed[:] = arm.current
        for sample in demo.samples(forward(arm.current), point):
            arm.current = solve(sample)
        arm.line_ends.append(arm.current.copy())
        arm.events.append(label)

    arm.forward.side_effect = forward
    arm.call.side_effect = call
    arm.line.side_effect = line
    arm.grip.side_effect = arm.events.append
    return arm


def test_continue_flakes(robot):
    """가상 실행(virtual_trial)의 가쓰오부시 연결을 실제 finish까지 재생해 경로와 J6를 검사한다.

    소스 반납·후퇴가 끝난 상태(가상 팔이 후퇴점 관절각)에서 시작한다. 소스 반납 때 이미 열었으므로
    다시 열지 않는다. 기존 test_full(삭제한 demo.trial 사용)의 검사 항목을 그대로 옮겼다.
    """
    from step5_apply_sauce.sauce import real_config
    from step5_apply_sauce.manual_tests import virtual_trial as cycle
    goals, ends = demo.plan(robot)
    robot.current = list(ends[0])  # 소스 후퇴점에 도착한 상태
    last = SimpleNamespace(width_before=real_config.SERVICE_OPEN_MM, flange=goals[0], joints=ends[0])
    following = cycle.next_process(robot, last)
    cycle.continue_flakes(robot, following)
    lines = [c.args[1] for c in robot.line.call_args_list]
    assert robot.events[:4] == ["가쓰오부시 접근"]*3 + [demo.finger_angle(35)]
    assert len(lines) == 10
    assert lines[3][2] - lines[2][2] == pytest.approx(241.70-123.02)
    assert lines[-4] == pytest.approx(lines[3])  # 들어 올린 높이로 돌아와 반납
    assert lines[-3] == pytest.approx(lines[2])
    assert lines[-2] == pytest.approx(lines[1])
    assert np.subtract(lines[-1], lines[-2]) == pytest.approx([0, 0, 100, 0, 0, 0])
    assert robot.events[-4:] == [demo.finger_angle(65), "가상 직선 이동", "가상 직선 이동", "init"]
    turns = [c.kwargs["pos"] for c in robot.call.call_args_list if c.args[1]=="motion/move_joint"]
    splines = [c for c in robot.call.call_args_list if c.args[1]=="motion/move_spline_joint"]
    entry, stroke, upright = [c.kwargs["pos"] for c in splines]
    reference = robot.line_ends[4][5]
    assert len(turns) == 2  # J6 회전, 홈 복귀. 후퇴점 초기화는 하지 않는다.
    assert turns[0][5] - reference == pytest.approx(140)
    assert turns[-1] == demo.HOME
    for point in entry:
        assert point.data[5] - reference == pytest.approx(140)
    assert len(stroke) == 40
    for index, point in enumerate(stroke, 1):
        assert point.data[5] - reference == pytest.approx(140 + index*0.25)
    assert splines[1].kwargs["vel"] == [60]*6
    assert splines[1].kwargs["acc"] == [30]*6
    # step5_plan.upright_path가 통 세우기를 관절 경유점으로 바꿔 TCP 위치를 유지한다.
    from robot_common.poses import P_HOME
    home = robot.forward(demo.HOME)
    offset = rotation(home).inv().apply(np.subtract(P_HOME[:3], home[:3]))
    before, after = robot.forward(stroke[-1].data), robot.forward(upright[-1].data)
    assert rotation(after).apply(offset) + after[:3] == pytest.approx(
        rotation(before).apply(offset) + before[:3], abs=1)
    assert (rotation(after).inv() * rotation(lines[3])).magnitude() == pytest.approx(0, abs=1e-3)
