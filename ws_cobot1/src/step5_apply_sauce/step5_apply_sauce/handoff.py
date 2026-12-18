"""소스통 반납 후에만 쓰는 연결 검사. 정상 후퇴점에서는 추가 이동하지 않는다."""
import math
import time

from robot_common import checks
from robot_common.geometry import rotation
from step5_apply_sauce.katsuobushi import arrival
from step5_apply_sauce.katsuobushi import real as flakes
from step5_apply_sauce.sauce import approach, controller, real_config
from .planning import verify_retreat


def require_open(hand):
    """개방 명령 이력과 RG2 실측 정지·비파지·폭을 함께 확인한다."""
    if hand.holding or hand.target != real_config.SERVICE_OPEN_MM:
        raise SystemExit("소스 반납 후 개방 미확인")
    hand.check()


def stable_pose(robot, hand):
    """새 측정 두 번으로 정지와 개방을 확인한다. 위치는 Base mm, 각도는 도다."""
    require_open(hand)
    first, before = checks.snapshot(robot)
    time.sleep(arrival.INTERVAL)
    joints, pose = checks.snapshot(robot)
    require_open(hand)
    angle = math.degrees((rotation(before).inv() * rotation(pose)).magnitude())
    if math.dist(first, joints) > arrival.STABLE_DEG or angle > arrival.STABLE_DEG:
        raise SystemExit("후퇴 후 관절각 또는 자세가 안정되지 않음")
    if math.dist(before[:3], pose[:3]) > arrival.STABLE_MM:
        raise SystemExit("후퇴 후 위치가 안정되지 않음")
    checks.verify(robot.forward(joints), pose)
    return joints, pose


def correction(robot, pose, joints, start, grip):
    """후퇴가 덜 끝났으면 남은 직선을 검사하고, 그 외는 기존 접근 경로를 검사한다."""
    checks.limits(joints)
    checks.check_values(pose)
    on_target = not approach.route(pose, start)
    if on_target and math.dist(joints, flakes.START_JOINTS) <= 1:
        return []

    # 소스통과 같은 높이에서 아직 후퇴 중인 구간은 통 옆에서 위로 들지 않는다.
    projected = start.copy()
    projected[1] = pose[1]
    on_line = not approach.route(pose, projected)
    if on_target or (on_line and start[1] <= pose[1] <= grip[1]):
        space = robot.call(robot.srv.GetCurrentSolutionSpace,
                           "aux_control/get_current_solution_space").sol_space
        if not 0 <= space <= 7:
            raise SystemExit("재접근 팔 배치 미확인")

        def inverse(point):
            """현재 팔 배치에서 후퇴 직선의 관절각(도)을 조회한다."""
            reply = robot.call(robot.srv.Ikin, "motion/ikin", pos=point, sol_space=space, ref=0)
            return reply.conv_posj

        end = approach.predict(pose, joints, [start], inverse, robot.forward)
        verify_retreat(start, end)
        return [("후퇴점 재정렬", "approach_line", start, end, None)]

    if pose[1] > start[1] + 1:
        raise SystemExit("소스통 쪽에서 교시 후퇴 직선을 벗어남 · 통과 받침의 간섭 여부를 확인하세요")
    if math.dist(joints, flakes.START_JOINTS) <= 1:
        # 관절각은 비슷해도 TCP가 범위를 벗어난 경우 접근 생략 분기를 피한다.
        return flakes.linear_approach(robot, pose, joints, start)
    return flakes.approach(robot, pose, joints, start)


def connect(robot, hand, plan, log):
    """소스 후퇴가 끝난 뒤 오차가 있을 때만 한 번 재접근하고 실제 시작 자세를 반환한다."""
    joints, pose = stable_pose(robot, hand)
    grip = plan.phases[-2][2][-1]
    moves = correction(robot, pose, joints, plan.retreat, grip)
    if moves:
        print("후퇴점 오차 확인 · 검증한 경로로 재접근", flush=True)
        verify_retreat(moves[-1][2], moves[-1][3])
        for label, kind, target, expected, points in moves:
            code = flakes.drl(kind, target, expected, points)
            controller.unchanged(robot, pose, joints)
            require_open(hand)
            log.write("재접근", label=label, target=target, expected=expected)
            robot.start(code)
            arrival.confirm(robot, log, label, target, expected)
            joints, pose = checks.snapshot(robot, target)
            if math.dist(joints, expected) > 1:
                raise SystemExit("재접근 관절각 불일치")
            require_open(hand)
    else:
        print("소스 후퇴점 일치 · 재접근 생략")
    verify_retreat(pose, joints)
    log.write("공정 연결", corrected=bool(moves), pose=pose, joints=joints)
    return joints, pose
