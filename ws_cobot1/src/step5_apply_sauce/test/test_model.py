"""URDF M0609 모형으로 가쓰오부시 전체 경로 계획과 역기구학 답 재사용을 확인한다.
로봇에 접속하지 않는다. 모형 준비 함수(model_arm)는 conftest.py 에 있다.
"""
from step5_apply_sauce import planning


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
