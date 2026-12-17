"""2판 붓칠 경로(Brush TCP 기준). 구멍 가운데에서 더 내려가 J6만 좌우로 돌린 뒤 올린다. 로봇과 통신하지 않는다.

좌표는 Base 기준 붓 끝 TCP(Brush)의 [X, Y, Z(mm), A, B, C(도)]다.
단계 한 줄은 (종류, 설명, 목표 자세, 속도, 가속도)이고 종류는 "move"(직선) 또는 "j6"(J6만 회전)다.
"j6" 단계의 목표 자세는 J6를 돌린 뒤의 붓 끝 자세(계산값)로, 가상 경로 검사와 도착 확인에 쓴다.

전체 순서:
  붓 집기 끝 → (낮으면 수직 상승) → ① 위로 이동하며 붓을 수직으로 세움 → (높으면 이동 높이로 하강)
  → 구멍마다 [가운데로 내리기 → 10 mm 더 내려가기 → J6 +각도 → -각도 → 0도 → 이동 높이로 올리기]
  → 다음 구멍 위로 수평 이동
"""
import math

import numpy as np  # 벡터 계산 라이브러리
from scipy.spatial.transform import Rotation  # 회전 계산 라이브러리

from . import config, frames, pick


def smallest_turn(start, goal):
    """방향 start를 방향 goal로 보내는 가장 작은 회전을 반환한다(두 방향 모두 길이 1, 정반대는 다루지 않음)."""
    axis = np.cross(start, goal)
    size = float(np.linalg.norm(axis))
    if size < 1e-12:
        return Rotation.identity()  # 이미 같은 방향
    angle = math.atan2(size, float(np.dot(start, goal)))
    return Rotation.from_rotvec(axis / size * angle)  # rotvec: 회전축 방향 × 회전각(라디안)


def vertical_angles():
    """붓을 수직으로 세운 붓 끝 자세 [A, B, C](도)를 반환한다.

    네 교시 자세의 평균 회전에서 붓 축(TCP Z축)만 Base 바로 아래(-Z)로 맞춘다. 붓이 바라보는 방향은 유지한다.
    """
    turns = []
    for _, pose in config.HOLES:
        turns.append(pose[3:])
    average = Rotation.from_euler("ZYZ", turns, degrees=True).mean()
    axis = average.apply([0.0, 0.0, 1.0])
    return frames.angles_of(smallest_turn(axis, [0.0, 0.0, -1.0]) * average)


def air_z():
    """구멍 사이를 옮겨 다닐 붓 끝 높이(mm)를 반환한다. 가장 높은 교시점 + AIR_GAP_MM."""
    highest = config.HOLES[0][1][2]
    for _, pose in config.HOLES:
        if pose[2] > highest:
            highest = pose[2]
    return round(highest + config.AIR_GAP_MM, 6)


def tip_pose(x, y, z, angles):
    """붓 끝 위치 X, Y, Z(mm)와 자세 [A, B, C](도)를 합쳐 목표 자세 리스트로 만든다."""
    return [x, y, z, angles[0], angles[1], angles[2]]


def painted_holes():
    """칠할 구멍 [(이름, 자세)]: CELL_ORDER(step2 놓는 순서) 앞에서 BALLS 개 (2026-12-17 HMI)."""
    if not 1 <= config.BALLS <= len(config.CELL_ORDER):
        raise ValueError(f"칠할 칸 수는 1~{len(config.CELL_ORDER)}: {config.BALLS}")
    holes = dict(config.HOLES)
    return [(name, holes[name]) for name in config.CELL_ORDER[:config.BALLS]]


def swing_degree(name):
    """구멍 name 의 J6 흔들기 각도(도). SLOW_SWING_HOLE(A 칸)만 LAST_HOLE_SWING_DEG를 쓴다."""
    if name == config.SLOW_SWING_HOLE:
        return config.LAST_HOLE_SWING_DEG
    return config.SWING_DEG


def swing_steps(label, pose, degree):
    """내려간 자세(pose)에서 J6만 +degree → -degree → 0도로 돌리는 단계 목록을 반환한다(각도 단위: 도)."""
    v = config.SWING_J6_V
    a = config.SWING_J6_A
    steps = []
    for _ in range(config.SWING_COUNT):
        steps.append(("j6", f"{label} · J6 {degree:+g}도", frames.j6_turned_brush(pose, degree), v, a))
        steps.append(("j6", f"{label} · J6 {-degree:+g}도", frames.j6_turned_brush(pose, -degree), v, a))
    steps.append(("j6", f"{label} · 흔들기 끝 (J6 0도, 수직)", list(pose), v, a))
    return steps


def hole_steps(name, hole, height, angles, degree):
    """이동 높이(height)의 구멍 위에서 내리기 → 더 내려가기 → J6 흔들기 → 다시 올리기 단계를 반환한다."""
    label = f"{config.PAN}판 {name}"
    x = hole[0]
    y = hole[1]
    z = hole[2]
    dipped = tip_pose(x, y, round(z - config.DIP_MM, 6), angles)
    steps = [
        ("move", f"{label} · 구멍 가운데로 내리기", tip_pose(x, y, z, angles), config.DRAW_V, config.LINE_A),
        ("move", f"{label} · {config.DIP_MM:g} mm 더 내려가기", dipped, config.LOWER_V, config.LINE_A),
    ]
    steps.extend(swing_steps(label, dipped, degree))
    steps.append(("move", f"{label} · 이동 높이로 올리기", tip_pose(x, y, height, angles), config.DRAW_V,
                  config.LINE_A))
    return steps


def start_pose():
    """붓칠 시작 자세: 붓 집기가 끝난 자리(carry_pose)를 붓 끝 TCP 좌표로 바꾼 값."""
    return frames.grip_to_brush(pick.carry_pose())


def paint_steps():
    """붓 집기 끝에서 2판 네 구멍을 칠하고 마지막 구멍 위 이동 높이에서 끝나는 단계 목록을 반환한다.

    시작이 이동 높이보다 낮으면 먼저 수직으로 올린다. 높으면 그 높이로 첫 구멍 위까지 간 뒤 내려간다.
    """
    start = start_pose()
    height = air_z()
    angles = vertical_angles()
    high_z = max(start[2], height)
    steps = []
    if start[2] < high_z:
        rise = list(start)
        rise[2] = high_z
        steps.append(("move", "붓 집기 끝에서 이동 높이로 수직 이동", rise, config.AIR_V, config.LINE_A))
    for index, (name, hole) in enumerate(painted_holes()):
        above = tip_pose(hole[0], hole[1], height, angles)
        if index == 0:
            high_above = tip_pose(hole[0], hole[1], high_z, angles)
            steps.append(("move", f"{config.PAN}판 {name} 위로 이동 (붓 수직 정렬)", high_above,
                          [config.TRAVEL_V, config.TRAVEL_ROT_V], [config.LINE_A, config.ROT_A]))
            if high_z > height:
                steps.append(("move", f"{config.PAN}판 {name} 위 이동 높이로 수직 하강", above, config.AIR_V,
                              config.LINE_A))
        else:
            steps.append(("move", f"{config.PAN}판 {name} 위로 수평 이동", above, config.AIR_V, config.LINE_A))
        steps.extend(hole_steps(name, hole, height, angles, swing_degree(name)))
    return steps


def end_pose():
    """붓칠이 끝나는 붓 끝 자세(마지막 단계의 목표)를 반환한다."""
    return paint_steps()[-1][2]
