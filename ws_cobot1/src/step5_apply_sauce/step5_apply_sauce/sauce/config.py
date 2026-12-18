"""1번 소스통의 실측 TCP 파지점, 박스 위치와 도포 구간 계산 설정."""
from math import cos, isfinite, radians, sin

# 사용자가 교시한 소스통 파지점. Base 기준 GripperDA_v1의 X,Y,Z(mm), A,B,C(도).
# 통 바닥이나 플랜지 좌표가 아니므로 통 높이 보정을 적용하지 않는다.
GRIP_TCP = "GripperDA_v1"
TAUGHT_GRIP = (635.43, 233.57, 95.68, 83.72, 96.65, 88.78)
TAUGHT_BOX = (763.22, 110.31, 241.70, 81.58, 93.17, 82.23)  # 회전 전 박스 위치
# 수평 보정 가정. 파지 시 A를 유지하고 B,C를 90도로 맞춘다. 장착 방향은 실물 미검증.
LEVEL_ANGLES = (TAUGHT_GRIP[3], 90.0, 90.0)


def taught_transfer():
    """GripperDA_v1으로 통을 옆에서 잡고 박스 높이까지 올린 뒤 수평 이송할 자세를 반환한다."""
    if not all(map(isfinite, TAUGHT_GRIP + TAUGHT_BOX)) or TAUGHT_BOX[2] <= TAUGHT_GRIP[2]:
        raise ValueError("교시 좌표와 박스 이송 높이를 확인하세요.")
    grip = [*TAUGHT_GRIP[:3], *LEVEL_ANGLES]
    lifted = grip.copy()
    lifted[2] = TAUGHT_BOX[2]
    box = [*TAUGHT_BOX[:3], *LEVEL_ANGLES]
    return grip, lifted, box


# 아래 값은 dispense_segment 의 입력 검사와 기본 도포 구간 계산에 쓴다.
# 실물 도포 길이·속도는 box_140_short.py, RG2 폭은 real_config.py 에서 정한다.
SPEED_SCALE = 4.0  # 기본 도포 속도 배율
BACK_MM = 150.0  # 도포 중 손끝 전방 반대 방향 이동량(mm)
DISPENSE_SPEED = 10.0 * SPEED_SCALE  # 기본 도포 직선 속도(mm/s)
# RG2 손가락 관절각(rad) 검사값. 파지력이나 실측 폭이 아니다.
HOLD_RAD = 0.10  # 모형을 잡는 자세
SQUEEZE_RAD = 0.25  # 도포 중 추가로 조이는 자세
TURN_DEG = 180.0  # 도포점에서 J6 상대 회전량(도)


def dispense_segment(right):
    """J6 회전 후 손끝 반대 방향으로 후진할 Base 플랜지 시작점과 끝점(mm, 도)을 반환한다."""
    if not -0.558505 < HOLD_RAD < SQUEEZE_RAD < 0.785398:
        raise ValueError("파지와 조임 각도를 확인하세요.")
    for value in (BACK_MM, DISPENSE_SPEED):
        if not isfinite(value) or value <= 0:
            raise ValueError("도포 거리와 속도는 양수여야 합니다.")
    start = right.copy()
    start[5] += TURN_DEG
    # 플랜지 Z축이 손끝 방향이다. 수평 자세에서만 높이를 유지하며 후진한다.
    a, b = radians(start[3]), radians(start[4])
    if abs(cos(b)) > 1e-6:
        raise ValueError("수평 도포 자세가 필요합니다.")
    end = start.copy()
    end[0] -= round(BACK_MM * cos(a) * sin(b), 9)
    end[1] -= round(BACK_MM * sin(a) * sin(b), 9)
    return start, end
