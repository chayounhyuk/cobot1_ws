"""Step 5 두 공정(소스 도포 → 가쓰오부시 도포)을 한 번 실행하는 순서와 단계별 함수.

cycle()이 전체 순서다: 시작 조건 확인 → 경로 계산 → (필요하면 홈 이동) → 소스 도포·반납 → 가쓰오부시 도포·반납 → 홈 확인.
로봇은 cycle(execute=True)일 때만 움직인다. 기본은 읽기 전용이다.
"""
import math
from time import perf_counter

from robot_common import checks
from robot_common.poses import HOME, P_HOME
from robot_common.tcp import prepare_tcp
from step5_apply_sauce.katsuobushi import arrival
from step5_apply_sauce import rg2_connection as connection
from step5_apply_sauce.katsuobushi import real as flakes
from step5_apply_sauce.sauce import box_140_path, config, controller
from step5_apply_sauce.sauce import cycle_motion, production, rg2_hand
from . import grip_hands, handoff, planning


def start_conditions(robot, allow_change, hand_class):
    """RG2와 공통 TCP를 준비하고 변경 이후의 실측 자세를 새로 읽는다.

    hand_class는 그리퍼 판정 클래스(grip_hands 안의 클래스)다. 반환값은 (판정 객체, 관절각, TCP 자세)다.
    """
    flakes.environment()
    rg2_hand.validate()
    connection.discover(robot)
    hand = hand_class(robot)
    changed = prepare_tcp(robot, config.GRIP_TCP, allow_change=allow_change)
    if changed:
        print("그리퍼 TCP 전환 확인 · 새 자세로 계산")
    joints, pose = checks.snapshot(robot)
    hand.check()
    return hand, joints, pose


def release_and_retreat(robot, hand, plan, joints, log):
    """기존 반납점에서 개방하고 후퇴한다. DRL 실행과 정지를 확인한 뒤 오차를 판별한다."""
    phase = plan.phases[-1]
    name, turn, goals = phase
    grip = plan.phases[-2][2][-1]
    code = cycle_motion.program(len(plan.phases), grip, phase, False)
    controller.unchanged(robot, grip, joints)
    hand.prepare(name, grip, goals, joints)
    controller.unchanged(robot, grip, joints)
    handoff.require_open(hand)
    log.write("소스 개방 후 후퇴", target=plan.retreat)
    robot.start(code)
    arrival.wait_stop(robot)
    return handoff.connect(robot, hand, plan, log)


def apply_sauce(robot, hand, plan, log):
    """소스 진입부터 반납까지 기존 구간별 검사와 도포 중 폭 추적을 유지한다."""
    joints, _ = production.move(robot, plan.approach_code, plan.start, plan.above)
    ends = plan.recheck_sauce(joints)
    production.apply(robot, hand, plan.start, plan.phases[:-1], ends[:-1], joints, False)
    grip = plan.phases[-2][2][-1]
    actual, _ = checks.snapshot(robot, grip)
    if math.dist(actual, ends[-2]) > 1:
        raise SystemExit("소스 반납점 관절각 불일치")
    return release_and_retreat(robot, hand, plan, actual, log)


def apply_topping(robot, hand, plan, joints, pose, log):
    """재개방 없이 가쓰오부시 통에 접근하고 도포·반납·후퇴 및 홈 도착을 검사한다."""
    moves, codes = plan.recheck_topping(pose, joints)
    handoff.require_open(hand)
    for index, move in enumerate(moves):
        label, kind, target, expected, points = move
        print(label, flush=True)
        log.write("계획", label=label, kind=kind, target=target, expected=expected)
        controller.unchanged(robot, pose, joints)
        hand.check()
        if kind in ("hold", "open"):
            flakes.change_grip(hand, kind == "hold", expected)
        else:
            robot.start(codes[index])
            if expected == HOME:
                controller.wait_home(robot)
            else:
                arrival.confirm(robot, log, label, target, expected)
        joints, pose = checks.snapshot(robot, target)
        log.write("도착", label=label, pose=pose, joints=joints)
        tolerance = 1.0
        if expected == HOME:
            tolerance = 0.2
        if math.dist(joints, expected) > tolerance:
            raise SystemExit(f"{label} 도착 관절각 불일치")
        hand.check()
    checks.verify(pose, P_HOME)
    handoff.require_open(hand)


def cycle(robot, execute=False, change_tcp=False, hand_class=None, replan_after_home=False):
    """기본은 읽기 전용이다. 실행 요청 때만 TCP 선택을 허용하고 두 공정을 한 번 진행한다.

    기본값은 2026-12-16 실물 성공 설정이다(그리퍼 NoGripHand, 홈 복귀 뒤 재계산 생략).
    hand_class: 그리퍼 판정 클래스. None이면 grip_hands.NoGripHand를 쓴다.
    replan_after_home: True이면 홈 복귀 뒤 실측 홈에서 전체 경로를 다시 계산한다.
        False이면 홈 관절각(0.2도 이내)과 홈 좌표만 확인하고 이동 전 예상 홈으로 만든 계획을 쓴다.
    """
    if hand_class is None:
        hand_class = grip_hands.NoGripHand
    if change_tcp and not execute:
        raise SystemExit("조회 중 TCP 변경 금지")
    hand, joints, pose = start_conditions(robot, change_tcp, hand_class)
    goals = controller.route(joints, pose)
    calc = planning.Calculations(robot)
    if goals:
        home = controller.predict_home(robot, joints, pose, goals)
        plan = planning.CyclePlan(calc, P_HOME, home)
    else:
        # 2026-12-18 cha: 홈(관절 0.2도·TCP 1 mm 이내, controller.route 가 확인)이면 실측값 대신 정확한 홈 값으로 계획한다.
        # 실측값은 실행마다 소수점 아래가 조금씩 달라 같은 경로라도 제어기에 새로 물어야 했다. 이렇게 하면 매번 같은
        # 계산이 되어 저장된 기구학 답(kinematics_cache)을 그대로 쓴다. 홈 밖에서 시작할 때(위 goals)와 같은 방식.
        plan = planning.CyclePlan(calc, P_HOME, list(HOME))
    controller.unchanged(robot, pose, joints)
    hand.check()
    if not plan.phases or plan.phases[0][0] != "open":
        raise SystemExit("소스 첫 단계 개방 누락")
    print("첫 개방 전 실측 폭", hand.initial_mm, "mm · 접근 경로와 개방 공간은 현장 확인 필요")
    if not execute:
        print("두 공정 경로 검사 완료 · TCP 변경 및 이동 없음")
        return

    production.approve(False, goals, plan.phases, True)
    log = arrival.RunLog()
    begin = perf_counter()
    try:
        controller.unchanged(robot, pose, joints)
        hand.check()
        if goals:
            robot.start(box_140_path.travel_drl(goals))
            joints, pose = controller.wait_home(robot)
            checks.verify(pose, P_HOME)
            if replan_after_home:
                plan = planning.CyclePlan(calc, pose, joints)
            else:
                print("홈 도착 확인 · 이동 전 예상 홈에서 계산한 경로 사용", flush=True)
            controller.unchanged(robot, pose, joints)
            hand.check()
        joints, pose = apply_sauce(robot, hand, plan, log)
        apply_topping(robot, hand, plan, joints, pose, log)
        log.write("통합 홈 도착", seconds=perf_counter()-begin)
        print("가쓰오부시 반납 후 홈 도착 확인 · 실제 도포와 분리는 현장 확인 필요")
    except (SystemExit, Exception, KeyboardInterrupt) as error:
        log.write("통합 중단", reason=str(error))
        raise
