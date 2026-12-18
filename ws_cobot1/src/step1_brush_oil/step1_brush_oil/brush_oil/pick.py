"""붓 집기와 거치대에서 빼내기 경로. 로봇과 통신하지 않는다.

좌표는 Base 기준 그리퍼 TCP(GripperDA_v1)의 [X, Y, Z(mm), A, B, C(도)]다. 자세(A, B, C)는 파지점과 같게 유지한다.
단계 한 줄은 (종류, 설명, 값, 속도, 가속도)다. 그리퍼 단계의 속도·가속도 칸은 None이다.
"""
from . import config


def moved(pose, dx, dy, dz):
    """자세 pose를 Base X, Y, Z 방향으로 dx, dy, dz(mm)만큼 옮긴 새 리스트를 반환한다(소수 6자리, 자세 그대로)."""
    result = list(pose)
    result[0] = round(pose[0] + dx, 6)
    result[1] = round(pose[1] + dy, 6)
    result[2] = round(pose[2] + dz, 6)
    return result


def grip_pose():
    """붓 파지점(= 반납 때 붓을 놓는 자리)을 리스트로 반환한다."""
    return list(config.BRUSH_GRIP)


def approach_pose():
    """붓 앞 접근점: 파지점에서 Base -Y(로봇 쪽)로 APPROACH_MM 떨어진 자리."""
    return moved(config.BRUSH_GRIP, 0.0, -config.APPROACH_MM, 0.0)


def lifted_pose():
    """빼내기 1: 파지점에서 Base +Z로 LIFT_MM 올린 자리."""
    return moved(config.BRUSH_GRIP, 0.0, 0.0, config.LIFT_MM)


def shifted_pose():
    """빼내기 2: 올린 자리에서 Base +X로 SHIFT_MM 옮긴 자리."""
    return moved(lifted_pose(), config.SHIFT_MM, 0.0, 0.0)


def lowered_pose():
    """빼내기 3: 옮긴 자리에서 Base -Z로 LOWER_MM 다시 내린 자리."""
    return moved(shifted_pose(), 0.0, 0.0, -config.LOWER_MM)


def carry_pose():
    """빼내기 4: 내린 자리에서 Base -Y로 PULL_OUT_MM 빼낸 자리. 붓 집기가 끝나고 TCP를 붓으로 바꾸는 자리다."""
    return moved(lowered_pose(), 0.0, -config.PULL_OUT_MM, 0.0)


def approach_steps():
    """현재 자세(어디든)에서 붓 앞 접근점까지 관절 이동하는 단계 하나를 리스트로 반환한다."""
    return [("joint", "현재 자세 → 붓 앞 접근점 (관절 이동)", approach_pose(),
             config.START_JOINT_V, config.START_JOINT_A)]


def open_steps():
    """진입 전 그리퍼를 열고 파지 힘을 맞추는 두 단계를 반환한다. 값은 폭(mm)과 힘(N)이다."""
    return [
        ("gripper", f"그리퍼 {config.OPEN_WIDTH_MM:g} mm 열기", config.OPEN_WIDTH_MM, None, None),
        ("force", f"그리퍼 힘 {config.GRIP_FORCE_N:g} N으로 맞추기", config.GRIP_FORCE_N, None, None),
    ]


def enter_steps():
    """접근점에서 파지점까지 직선으로 들어가는 단계를 반환한다."""
    if 0 < config.NEAR_MM < config.APPROACH_MM:  # 빠르게 가다가 마지막 NEAR_MM 은 천천히
        return [("move", f"붓으로 {config.APPROACH_MM - config.NEAR_MM:g} mm 빠르게 진입",
                 moved(config.BRUSH_GRIP, 0.0, -config.NEAR_MM, 0.0), config.ENTRY_FAST_V, config.LINE_A),
                ("move", f"마지막 {config.NEAR_MM:g} mm 천천히 진입", grip_pose(), config.LINE_V, config.LINE_A)]
    return [("move", f"붓으로 {config.APPROACH_MM:g} mm 진입", grip_pose(), config.LINE_V, config.LINE_A)]


def grip_steps():
    """붓 손잡이를 잡는 그리퍼 단계를 반환한다. 값은 목표 폭(mm)이다."""
    return [("gripper", f"붓 잡기 ({config.GRIP_WIDTH_MM:g} mm)", config.GRIP_WIDTH_MM, None, None)]


def pull_out_steps():
    """붓을 잡은 채 Z+10 → X+20 → Z-5 → -Y100으로 빼낸 뒤 TCP와 툴 무게를 붓으로 바꾸는 단계를 반환한다."""
    v = config.LINE_V
    a = config.LINE_A
    return [
        ("move", f"붓을 잡고 Z +{config.LIFT_MM:g} mm 올리기", lifted_pose(), v, a),
        ("move", f"X +{config.SHIFT_MM:g} mm 옮기기 (로봇에서 멀어지는 쪽)", shifted_pose(), v, a),
        ("move", f"Z -{config.LOWER_MM:g} mm 다시 내리기", lowered_pose(), v, a),
        ("move", f"-Y {config.PULL_OUT_MM:g} mm 빼내기 (로봇 쪽)", carry_pose(), v, a),
        ("tcp", f"TCP를 {config.BRUSH_TCP}로 변경", config.BRUSH_TCP, None, None),
        ("tool", f"툴 무게를 {config.BRUSH_TOOL_WEIGHT}로 변경", config.BRUSH_TOOL_WEIGHT, None, None),
    ]
