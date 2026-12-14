"""PICK 티칭 좌표와 속도를 모아 둔 설정 파일."""

# HOME은 관절 6개의 목표 각도(J1~J6, 도)다.
# P_HOME과 P_GRIP은 같은 TCP(그리퍼 기준점)로 측정한 Base 기준 좌표다.
# 앞의 세 값은 X, Y, Z 위치(mm), 뒤의 세 값은 A, B, C 방향(도)이다.
HOME = [0, 0, 90, 0, 90, 0]
P_HOME = [366.11, 5.08, 216.45, 89.96, -179.91, 90.04]
P_GRIP = [275.10, 219.50, 69.34, 41.32, -178.57, 41.61]

# 실기 비교 시험의 기본값. 첫 이탈 속도에는 배율을 곱하지 않는다.
DEFAULT_SCALE = 5
DEFAULT_CLEARANCE = 15
# 배율별 속도 순서: 홈(도/s), XY(mm/s), 자세 정렬, 집기 상하.
# 대괄호는 [직선 속도(mm/s), 회전 속도(도/s)]다.
SPEEDS = {
    1:   (5,   [30, 5],   [10, 3],   [10, 3]),
    1.5: (7.5, [45, 7.5], [15, 4.5], [15, 4.5]),
    3:   (15,  [90, 15],  [30, 9],   [30, 9]),
    4:   (15,  [90, 15],  [30, 9],   [40, 9]),
    5:   (15,  [150, 15], [30, 9],   [50, 9]),
}

TCP_NAME = "GripperDA_v1"
CLEARANCE_SPEEDS = (10, 15, 20)  # 거치대에서 처음 이탈할 때 허용하는 속도(mm/s)
MAX_LIFT_MM = round(P_HOME[2] - P_GRIP[2], 2)


def target_pose(lift_mm):
    """집은 뒤 목표 자세를 계산한다. 거리 생략 시 홈 높이, 0 mm이면 집은 위치다."""
    target = P_GRIP.copy()
    if lift_mm is None:
        target[2] = P_HOME[2]
    elif 0 <= lift_mm <= MAX_LIFT_MM:
        target[2] += lift_mm
    else:
        raise ValueError(f"상승 거리는 0~{MAX_LIFT_MM} mm 범위로 지정하세요.")
    return target
