"""Base 좌표 이동, 자세 회전 계산과 보간. 길이는 mm, 각도는 도 단위다. 로봇과 통신하지 않는다.

2026-12-16 step3 common/geometry.py에서 옮겼다. angle_between은 step1 robot_link.py에서 옮겼다.
"""
import math

from scipy.spatial.transform import Rotation, Slerp

from . import motion_settings as settings


def rotation(pose):
    """Base 기준 자세 [X, Y, Z, A, B, C]의 마지막 세 각도(도)를 두산 ZYZ 회전으로 바꾼다."""
    return Rotation.from_euler("ZYZ", pose[3:], degrees=True)


def angle_between(first, second):
    """두 자세 각도 [A, B, C](도)의 회전 차이(도)를 반환한다. ZYZ 표현이 달라도 같은 회전이면 0이다."""
    turn = Rotation.from_euler("ZYZ", first, degrees=True).inv() * Rotation.from_euler("ZYZ", second, degrees=True)
    return math.degrees(turn.magnitude())


def verify(actual, target):
    """위치 오차 1 mm 또는 회전 오차 1도를 넘으면 다음 동작을 막는다(SystemExit)."""
    if len(actual) != 6 or not all(map(math.isfinite, actual)):
        raise SystemExit("가상 위치 응답 오류")
    distance = math.dist(actual[:3], target[:3])
    angle = math.degrees((rotation(actual).inv() * rotation(target)).magnitude())
    if distance > 1 or angle > 1:
        raise SystemExit(f"목표 불일치 {distance:.2f} mm, {angle:.2f}도")


def tool_z_axis(pose):
    """ZYZ 자세에서 툴 +Z 방향을 Base 기준 단위벡터로 반환한다."""
    a = math.radians(pose[3])
    b = math.radians(pose[4])
    return (math.cos(a)*math.sin(b), math.sin(a)*math.sin(b), math.cos(b))


def offset_tool_z(pose, distance):
    """자세를 유지하며 툴 Z축으로 distance mm 이동한 좌표를 구한다."""
    direction = tool_z_axis(pose)
    result = list(pose)
    for axis in range(3):
        result[axis] += distance * direction[axis]
    return tuple(result)


def offset_base_z(pose, height):
    """Base Z 방향으로 height mm 이동한 좌표를 반환한다."""
    result = list(pose)
    result[2] += height
    return tuple(result)


def samples(before, goal):
    """직선 위치(mm)와 최단 회전(도)을 보간한 자세를 차례로 내준다. 제어기 내부 궤적과 차이가 날 수 있다."""
    first, last = rotation(before), rotation(goal)
    angle = math.degrees((first.inv() * last).magnitude())
    distance = math.dist(before[:3], goal[:3])
    # 이동과 회전 중 더 촘촘한 검사가 필요한 쪽에 맞춘다.
    move_count = math.ceil(distance / settings.STEP)
    turn_count = math.ceil(angle / settings.ANGLE_STEP)
    count = max(1, move_count, turn_count)
    turn = Slerp([0, 1], Rotation.concatenate([first, last]))
    for index in range(1, count + 1):
        ratio = index / count
        xyz = []
        for axis in range(3):
            xyz.append(before[axis] + (goal[axis] - before[axis]) * ratio)
        yield xyz + turn(ratio).as_euler("ZYZ", degrees=True).tolist()
