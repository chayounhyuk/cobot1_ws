"""붓 반납과 홈 복귀 경로. 붓 집기·빼내기의 정확한 반대 순서다. 로봇과 통신하지 않는다.

좌표는 Base 기준 그리퍼 TCP(GripperDA_v1)의 [X, Y, Z(mm), A, B, C(도)]다.
단계 한 줄은 (종류, 설명, 값, 속도, 가속도)다.
"""
from . import config, frames, paint, pick


def start_pose():
    """반납 시작 자세: 붓칠이 끝난 자리(붓 끝 자세)를 그리퍼 좌표로 바꾼 값."""
    return frames.brush_to_grip(paint.end_pose())


def plant_steps():
    """TCP·툴 무게를 그리퍼로 되돌리고, 빼낸 자리 위로 가서 빼내기의 반대 순서로 붓을 꽂는 단계를 반환한다.

    순서: TCP·툴 무게 되돌리기 → (낮으면 수직 상승) → 빼낸 자리 위로 수평 이동 → (높으면 수직 하강)
          → +Y 100 → Z +5 → X -20 → Z -10(붓 꽂기). 끝은 파지점이다.
    거치대로 갈 때는 붓칠 끝 높이와 빼낸 자리 높이 중 높은 쪽으로 움직인다(거치대에 걸리지 않게).
    """
    start = start_pose()
    carry = pick.carry_pose()
    high_z = max(start[2], carry[2])
    v = config.LINE_V
    a = config.LINE_A
    steps = [
        ("tcp", f"TCP를 {config.GRIP_TCP}로 되돌리기", config.GRIP_TCP, None, None),
        ("tool", "툴 무게를 그리퍼로 되돌리기", config.GRIP_TOOL_WEIGHT, None, None),
    ]
    if start[2] < high_z:
        rise = list(start)
        rise[2] = high_z
        steps.append(("move", "거치대 높이로 수직 상승", rise, config.AIR_V, a))
    above = list(carry)
    above[2] = high_z
    steps.append(("move", "거치대 위로 수평 이동 (집기 자세 복원)", above,
                  [config.TRAVEL_V, config.TRAVEL_ROT_V], [config.LINE_A, config.ROT_A]))
    if high_z > carry[2]:
        steps.append(("move", "붓 꽂기 전 높이로 수직 하강", carry, config.AIR_V, a))
    if 0 < config.NEAR_MM < config.PULL_OUT_MM:  # 빠르게 가다가 마지막 NEAR_MM 은 천천히
        steps.append(("move", f"+Y {config.PULL_OUT_MM - config.NEAR_MM:g} mm 거치대 쪽으로 빠르게",
                      pick.moved(pick.lowered_pose(), 0.0, -config.NEAR_MM, 0.0), config.ENTRY_FAST_V, a))
        steps.append(("move", f"마지막 {config.NEAR_MM:g} mm 천천히 들어가기", pick.lowered_pose(), v, a))
    else:
        steps.append(("move", f"+Y {config.PULL_OUT_MM:g} mm 거치대 쪽으로 들어가기", pick.lowered_pose(), v, a))
    steps.append(("move", f"Z +{config.LOWER_MM:g} mm 올리기", pick.shifted_pose(), v, a))
    steps.append(("move", f"X -{config.SHIFT_MM:g} mm 되돌아가기", pick.lifted_pose(), v, a))
    if not config.RELEASE_ABOVE:  # 2026-12-17 HMI: 기본은 꽂지 않고 LIFT_MM 위에서 놓는다
        steps.append(("move", f"Z -{config.LIFT_MM:g} mm 내려 붓 꽂기", pick.grip_pose(), v, a))
    return steps


def release_steps():
    """그리퍼를 열어 붓을 놓는 단계를 반환한다. 값은 목표 폭(mm)이다."""
    return [("gripper", f"그리퍼 {config.OPEN_WIDTH_MM:g} mm 열어 붓 놓기", config.OPEN_WIDTH_MM, None, None)]


def leave_pose():
    """놓은 높이 그대로 -Y 로 빠져나오는 자리 (RELEASE_ABOVE 면 접근점보다 LIFT_MM 위: 내려가며 붓에 닿지 않게)."""
    if config.RELEASE_ABOVE:
        return pick.moved(pick.approach_pose(), 0.0, 0.0, config.LIFT_MM)
    return pick.approach_pose()


def leave_steps():
    """빈 그리퍼로 접근점까지 빠져나온 뒤 홈으로 돌아가는 단계를 반환한다."""
    return [
        ("move", f"빈 그리퍼로 {config.APPROACH_MM:g} mm 이탈", leave_pose(), config.LINE_V, config.LINE_A),
        ("move", "홈 복귀", list(config.HOME_POSE), [config.TRAVEL_V, config.TRAVEL_ROT_V],
         [config.LINE_A, config.ROT_A]),
    ]
