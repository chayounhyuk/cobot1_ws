"""PICK 티칭 좌표와 속도를 모아 둔 설정 파일."""

from ..common.settings import TCP as FINISH_TCP

# HOME은 관절 6개의 목표 각도(J1~J6, 도)다.
# P_HOME과 P_GRIP은 같은 TCP(그리퍼 기준점)로 측정한 Base 기준 좌표다.
# 앞의 세 값은 X, Y, Z 위치(mm), 뒤의 세 값은 A, B, C 방향(도)이다.
HOME = [0, 0, 90, 0, 90, 0]
P_HOME = [366.11, 5.08, 216.45, 89.96, -179.91, 90.04]
# 송곳 거치대의 파지 자세. 위치는 교시값에서 Y 를 3 mm 줄여 손가락 가운데로 잡히게 했다.
# 방향(A, B, C)은 home 에서 J6 가 180도 돌지 않는 쪽(수직축 기준 반대 방향 해)을 쓴다.
P_GRIP = [272.47, 223.52, 62.02, 41.32, -178.57, 41.61]

# 기본 속도 배율(SPEEDS 의 키)과 거치대 첫 이탈 속도(mm/s). 첫 이탈 속도에는 배율을 곱하지 않는다.
DEFAULT_SCALE = 5
DEFAULT_CLEARANCE = 15
EXTRA_ABOVE_HOME_MM = 150.0  # 실물 시험에서 확인한 GripperDA_v1 기준 홈 위 높이(mm)
DEFAULT_LIFT_MM = round(P_HOME[2] + EXTRA_ABOVE_HOME_MM - P_GRIP[2], 2)
# 배율별 속도 순서: 홈(도/s), XY(mm/s), 자세 정렬, 집기 상하.
# 대괄호는 [직선 속도(mm/s), 회전 속도(도/s)]다.
SPEEDS = {
    1:   (5,   [30, 5],   [10, 3],   [10, 3]),
    1.5: (7.5, [45, 7.5], [15, 4.5], [15, 4.5]),
    3:   (15,  [90, 15],  [30, 9],   [30, 9]),
    4:   (15,  [90, 15],  [30, 9],   [40, 9]),
    5:   (22.5, [150, 15], [30, 9],  [50, 9]),  # 실제 사용 (빈 그리퍼라 홈 관절 이동만 빠르게)
}

TCP_NAME = "GripperDA_v1"
TOOL_NAME = "Tool Weight"  # 펜던트 Tool(무게): 빈 그리퍼
FINISH_TOOL = "Skewer_Weight"  # 펜던트 Tool(무게): 송곳을 쥔 그리퍼
# 그리퍼 (Modbus): /onrobot/sendCommand 서비스 → bringup 의 OnRobotRGControllerServer → Compute Box.
# 폭은 0.1 mm 단위 숫자 문자열. 힘은 명령에 못 넣고 'd' -2.5 N / 'i' +2.5 N 으로만 바꾼다 (드라이버가 값을 기억).
GRIPPER_SERVICE = "/onrobot/sendCommand"
OPEN_CMD = "450"  # 45 mm 열기
GRIP_CMD = "240"  # 24 mm 목표 (송곳 쥐기, 힘 한계에서 멈춤)
FORCE_DOWN_STEPS = 16  # 'd' 16번 → 0 N (다른 단계가 바꾼 힘을 지운다)
FORCE_UP_STEPS = 16  # 'i' 16번 → 40 N (송곳 쥐기 힘)
GRIP_WAIT = 1.0  # 열기/닫기 명령 뒤 대기(초)
CLEARANCE_SPEEDS = (10, 15, 20)  # 거치대에서 처음 이탈할 때 허용하는 속도(mm/s)
MAX_LIFT_MM = round(P_HOME[2] - P_GRIP[2], 2)


def target_pose(lift_mm=DEFAULT_LIFT_MM):
    """집은 뒤 목표 자세를 계산한다. 기본은 홈 위 150 mm, 명시적 None은 홈 높이, 0은 파지점이다."""
    target = P_GRIP.copy()
    if lift_mm is None:
        target[2] = P_HOME[2]
    elif lift_mm == DEFAULT_LIFT_MM:
        target[2] = round(P_HOME[2] + EXTRA_ABOVE_HOME_MM, 2)
    elif 0 <= lift_mm <= MAX_LIFT_MM:
        target[2] += lift_mm
    else:
        raise ValueError(f"상승 거리는 0~{MAX_LIFT_MM} mm 또는 기본값 {DEFAULT_LIFT_MM} mm로 지정하세요.")
    return target
