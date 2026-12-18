"""저장된 기구학 답으로 만든 소스·가쓰오부시 계획이 제어기에 직접 물어 만든 계획과 똑같은지 (2026-12-18 cha).
모형 로봇(test_model.model_arm)으로 홈에서 CyclePlan 을 세 번 만든다: 저장 없이 / 처음 저장 / 저장된 답으로.
teamsod 환경에서 패키지 루트에서 python3 -m pytest -q test/test_cache_same_plan.py
"""
from types import SimpleNamespace

from robot_common.poses import HOME, P_HOME
from step5_apply_sauce import kinematics_cache as kc
from step5_apply_sauce import planning
from step5_apply_sauce.katsuobushi import real
from test_katsuobushi_virtual import robot  # noqa: F401  (pytest 준비 함수)
from test_model import model_arm  # noqa: F401  (pytest 준비 함수)


def cached_robot(arm, cache, counter):
    bot = real.Robot.__new__(real.Robot)
    bot.tcp = "GripperDA_v1"
    bot.srv = arm.srv
    bot.kin_cache = cache

    def live(service, path, **fields):
        counter.append(path)
        if path == "motion/fkin":
            return SimpleNamespace(success=True, conv_posx=arm.forward(list(fields["pos"])))
        return arm.call(service, path, **fields)
    bot.call_live = live
    return bot


def build(arm, cache, counter):
    """가쓰오부시 계획 전체(파지 → 도포 → 반납 → 홈)와, 소스 경로 계획의 결과(성공 값 또는 중단 이유)."""
    bot = cached_robot(arm, cache, counter)
    pose = planning.flakes.k.approach_points()[0]
    joints = bot.call(bot.srv.Ikin, "motion/ikin", pos=pose, sol_space=2, ref=0).conv_posj
    calc = planning.Calculations(bot)
    moves = planning.topping_moves(planning.PredictedRetreat(calc, joints), pose, joints)
    try:   # 모형은 실제 제어기와 약 1 mm 달라 소스 도포 구간에서 멈춘다. 저장 여부와 관계없이 같은 결과여야 한다
        sauce = planning.CyclePlan(planning.Calculations(bot), P_HOME, list(HOME)).codes
    except SystemExit as error:
        sauce = str(error)
    if cache:
        cache.save()
    return moves, planning.programs(moves), sauce


def close(a, b):
    """숫자는 1e-6 이내면 같다고 본다. 모형 역기구학은 직전 답을 출발점으로 수치 계산을 해서 같은 질문에도
    1e-14 정도 다른 답을 줄 수 있다 (실제 제어기와 무관). 글자·순서·구조는 정확히 같아야 한다."""
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(close(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        return abs(a - b) <= 1e-6
    return a == b


def test_saved_answers_make_the_same_plan(model_arm, tmp_path):  # noqa: F811
    path = str(tmp_path / "cache.json")
    plain_calls, first_calls, second_calls = [], [], []
    plain = build(model_arm, None, plain_calls)
    first = build(model_arm, kc.KinematicsCache(path), first_calls)
    second = build(model_arm, kc.KinematicsCache(path), second_calls)
    assert close(first, plain) and close(second, plain)
    assert first[1] == plain[1] and second[1] == plain[1]   # 로봇에 보내는 DRL 글자는 정확히 같다
    assert first[2] == plain[2] and second[2] == plain[2]   # 소스 계획 결과(여기선 모형 오차로 같은 중단 이유)
    assert len(plain[0]) == 17
    kinematic = [p for p in second_calls if p in kc.PATHS]
    print(f"\n제어기 질문: 저장 없이 {len(plain_calls)}번 → 저장 후 {len(second_calls)}번 (기구학 {len(kinematic)}번 = 홈 대조)")
    assert kinematic == ["motion/fkin"]
