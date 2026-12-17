"""붓 끝(Brush TCP) 좌표와 그리퍼(GripperDA_v1 TCP) 좌표를 서로 바꾸는 계산. 로봇과 통신하지 않는다.

자세는 모두 Base 기준 [X, Y, Z(mm), A, B, C(도, 두산 ZYZ)] 리스트다.
쓰는 곳: 붓 집기 끝 → 붓칠 시작, 붓칠 끝 → 반납 시작, J6 흔들기 자세 계산, 도착 확인, 가상 재생.
"""
import math

import numpy as np  # 행렬 계산 라이브러리
from scipy.spatial.transform import Rotation  # 자세(A, B, C) 회전 계산 라이브러리

from . import config


def rotation(angles):
    """두산 ZYZ 각도 [A, B, C](도)를 회전 객체로 바꾼다. 대문자 "ZYZ"는 TCP 자신의 축 기준 회전이라는 뜻이다."""
    return Rotation.from_euler("ZYZ", list(angles), degrees=True)


def angles_of(turn):
    """회전 객체를 두산 ZYZ 각도 [A, B, C](도, 소수 6자리)로 바꾼다.

    B가 180도나 0도(붓이 정확히 수직)이면 A와 C를 나눌 수 없어서 C를 0으로 두고 A에 몰아준다.
    """
    m = turn.as_matrix()
    if m[2][2] < -0.9999999:  # B = 180도: X축이 (-cosA, -sinA, 0)이다
        a = math.degrees(math.atan2(-m[1][0], -m[0][0]))
        return [round(a, 6), 180.0, 0.0]
    if m[2][2] > 0.9999999:  # B = 0도: Z축 둘레 회전만 남는다
        a = math.degrees(math.atan2(m[1][0], m[0][0]))
        return [round(a, 6), 0.0, 0.0]
    values = turn.as_euler("ZYZ", degrees=True)
    return [round(float(values[0]), 6), round(float(values[1]), 6), round(float(values[2]), 6)]


def matrix(pose):
    """자세 [X, Y, Z, A, B, C]를 4×4 변환 행렬(위치 + 회전)로 바꾼다."""
    result = np.eye(4)
    result[:3, :3] = rotation(pose[3:]).as_matrix()
    result[:3, 3] = pose[:3]
    return result


def pose_of(transform):
    """4×4 변환 행렬을 자세 [X, Y, Z(mm, 소수 6자리), A, B, C(도)] 리스트로 바꾼다."""
    xyz = []
    for axis in range(3):
        xyz.append(round(float(transform[axis][3]), 6))
    turn = Rotation.from_matrix(transform[:3, :3])
    return xyz + angles_of(turn)


def brush_in_grip():
    """그리퍼 TCP 좌표계에서 본 붓 끝 TCP 변환 행렬을 반환한다. (플랜지→그리퍼)의 역행렬 × (플랜지→붓 끝)."""
    return np.linalg.inv(matrix(config.GRIP_TCP_OFFSET)) @ matrix(config.BRUSH_TCP_OFFSET)


def brush_to_grip(brush_pose):
    """붓 끝(Brush TCP) 자세를 같은 로봇 자세의 그리퍼(GripperDA_v1) 자세로 바꾼다."""
    return pose_of(matrix(brush_pose) @ np.linalg.inv(brush_in_grip()))


def grip_to_brush(grip_pose):
    """그리퍼(GripperDA_v1) 자세를 같은 로봇 자세의 붓 끝(Brush TCP) 자세로 바꾼다."""
    return pose_of(matrix(grip_pose) @ brush_in_grip())


def j6_turned_brush(brush_pose, degree):
    """붓 끝 자세에서 J6만 degree(도) 돌렸을 때의 붓 끝 자세를 반환한다.

    그리퍼 TCP는 J6 축 위에 있어서 J6 회전은 그리퍼 C 값만 바꾼다. 붓 끝은 J6 축 둘레로 움직인다.
    """
    grip = brush_to_grip(brush_pose)
    grip[5] = round(grip[5] + degree, 6)
    return grip_to_brush(grip)
