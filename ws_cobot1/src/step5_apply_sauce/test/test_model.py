"""팀 M0609 모형으로 가쓰오부시 전체 경로와 DRL 재사용을 비교한다.
같은 ws_cobot1/src에 Step 3, ws_dsr에 팀 URDF가 있어야 한다. 모형 준비 함수는 이 폴더의 test_katsuobushi_virtual에 있다.
teamsod 후 패키지 루트에서 python3 -m pytest -qs test/test_model.py
로봇에 접속하지 않는다. 단독 시험의 초기 개방만 빠지고 나머지 DRL은 같아야 한다.
"""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from dsr_msgs2 import srv
from robot_common.geometry import rotation
from robot_common.poses import HOME, P_HOME
from robot_common.virtual import flange_target
from step5_apply_sauce import planning
from test_katsuobushi_virtual import robot  # noqa: F401  (pytest 준비 함수)


# 옛 step5_apply_sauce/test/test_katsuobushi_real.py의 model_arm을 옮겨 왔다.
@pytest.fixture
def model_arm(robot):
    """플랜지 모형에 실물 TCP를 적용해 전체 관절 경로와 도포 각도를 검사한다."""
    arm = Mock(srv=srv)
    home = robot.forward(HOME)

    def forward(joints):
        """플랜지에서 활성 TCP 위치와 방향을 복원한다."""
        flange = robot.forward(joints)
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
        return robot.call(service, path, **fields)

    arm.forward.side_effect = forward
    arm.call.side_effect = call
    return arm


def test_complete_topping(model_arm):
    """실측 후퇴점과 같은 모형 자세에서 재검사 시 중복 역기구학 호출이 없는지 확인한다."""
    arm = model_arm
    arm.tcp = "GripperDA_v1"
    pose = planning.flakes.k.approach_points()[0]
    joints = arm.call(arm.srv.Ikin, "motion/ikin", pos=pose, sol_space=2, ref=0).conv_posj
    calc = planning.Calculations(arm)
    predicted = planning.PredictedRetreat(calc, joints)
    first = planning.topping_moves(predicted, pose, joints)
    requests = calc.requests
    hits = calc.hits
    second = planning.topping_moves(calc, pose, joints)
    assert calc.requests == requests
    assert calc.hits > hits
    assert first == second
    print("최초 역기구학 요청", requests, "재검사에서 재사용한 횟수", calc.hits - hits)
    original = planning.flakes.plan(arm, pose, joints)
    assert original[0][1] == "preopen"
    assert planning.programs(original[1:]) == planning.programs(second)
    assert len(second) == len(original) - 1
    assert len(second) == 17
    assert planning.programs(second).count(None) == 2
    assert second[-1][3] == planning.HOME
    arm.start.assert_not_called()
