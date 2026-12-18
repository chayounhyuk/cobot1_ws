"""step5 테스트 공용 준비 함수: URDF M0609 모형으로 제어기 응답을 흉내 내 실물 경로 계획을 검사한다.

로봇에 접속하지 않는다. ws_dsr 의 M0609 URDF 가 필요하다 (robot_common.m0609_model).
"""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from dsr_msgs2 import srv
from robot_common.geometry import rotation, samples
from robot_common.poses import HOME, P_HOME
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# 소스 후퇴 시 실측 J1~J6(도). 모형 역기구학의 첫 출발점으로 쓴다.
RETREAT_JOINTS = [-17.65, 57.62, 70.44, 77.61, 105.52, -34.63]


def flange_target(pose, home_flange):
    """그리퍼 TCP 자세 pose를 모형 플랜지 자세로 바꾼다. 홈에서 잰 그리퍼 끝과 플랜지의 고정 관계를 쓴다."""
    change = rotation(pose) * rotation(P_HOME).inv()
    offset = [home_flange[i] - P_HOME[i] for i in range(3)]
    xyz = change.apply(offset) + pose[:3]
    angles = (change * rotation(home_flange)).as_euler("ZYZ", degrees=True)
    return xyz.tolist() + angles.tolist()


@pytest.fixture
def model_robot(monkeypatch):
    """URDF M0609 관절 모델로 제어기 서비스(역기구학·관절 이동·현재 관절각) 응답을 흉내 낸다."""
    monkeypatch.setenv("ROS_DOMAIN_ID", "30")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    for key in ("ROS_STATIC_PEERS", "ROS_SUPER_CLIENT", "ROS_DISCOVERY_SERVER"):
        monkeypatch.delenv(key, raising=False)
    from robot_common.m0609_model import model
    frames = model()
    seed = RETREAT_JOINTS.copy()
    arm = Mock()
    arm.events = []
    arm.line_ends = []
    arm.current = HOME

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
        for sample in samples(forward(arm.current), point):
            arm.current = solve(sample)
        arm.line_ends.append(arm.current.copy())
        arm.events.append(label)

    arm.forward.side_effect = forward
    arm.call.side_effect = call
    arm.line.side_effect = line
    arm.grip.side_effect = arm.events.append
    return arm


@pytest.fixture
def model_arm(model_robot):
    """플랜지 모형에 실물 TCP를 적용해 전체 관절 경로와 도포 각도를 검사한다."""
    arm = Mock(srv=srv)
    home = model_robot.forward(HOME)

    def forward(joints):
        """플랜지에서 활성 TCP 위치와 방향을 복원한다."""
        flange = model_robot.forward(joints)
        change = rotation(flange) * rotation(home).inv()
        xyz = change.apply(np.subtract(P_HOME[:3], home[:3])) + flange[:3]
        abc = (change * rotation(P_HOME)).as_euler("ZYZ", degrees=True)
        return xyz.tolist() + abc.tolist()

    def call(service, path, **fields):
        """활성 TCP 목표를 플랜지 모델로 전달한다."""
        service.Request(**fields)
        if path == "aux_control/get_current_solution_space":
            return SimpleNamespace(sol_space=2)
        if path == "motion/ikin":
            fields["pos"] = flange_target(fields["pos"], home)
        return model_robot.call(service, path, **fields)

    arm.forward.side_effect = forward
    arm.call.side_effect = call
    return arm
