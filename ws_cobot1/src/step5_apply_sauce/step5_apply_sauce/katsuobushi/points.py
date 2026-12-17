"""가쓰오부시 통 접근점, 통 회전 순서, 흔들기 표본을 계산하는 경로 부품.

실물(no_grip_trial)과 가상(virtual_trial) 실행이 함께 불러 쓴다. 로봇 연결, 팔 이동, 그리퍼 전송은 없다.
소스 반납 후 후퇴한 목표점에서 시작한다. 직접 실행하는 명령은 없다(오프라인 미리보기 main은 정리하며 삭제).
"""
import math

from ..sauce import new_box_preview

# Base 기준 GripperDA_v1 실측 TCP. XYZ(mm), ABC(도) 원본을 유지한다.
AFTER_TILT_TCP = (685.13, 141.64, 122.64, 77.87, 92.33, 92.62)
GRIP_TCP = (709.09, 238.35, 123.02, 77.80, 93.55, 91.17)
# 가쓰오부시 끝점 = 소스 끝점에서 +Y로 이 거리(mm)만큼 앞. 처음 4 mm에 50 mm 추가해 54 mm였고, 2026-12-16 소스 진행
# 거리를 끝쪽에서 40 mm 줄이면서(box_140_short.SHORTEN_MM) 같은 만큼 줄여 14 mm로 했다. 가쓰오부시 범위 56 mm(Y -0.35 → -56.35) 유지.
END_MARGIN_MM = 14.0
DROP_MM = 10.0  # 회전 후 흔들기 중심까지 Base -Z 하강량(mm)
BOX_OFFSET_X_MM = -50.0  # 박스 왼쪽 변 중앙에서 회전 시작점까지 Base X 보정(mm)
J6_TURN_DEG = 140.0  # 박스 회전 직전 J6 기준 도포 시작 상대각(도)
J6_END_DEG = 150.0  # 같은 기준의 도포 종료 상대각(도)
SHAKE_SPEED = 60  # 도포 왕복 구간의 관절 속도 상한 시험값(도/s)
SHAKE_ACCEL = 30  # 같은 구간의 관절 가속도 상한 시험값(도/s²)
SAMPLES_PER_CYCLE = 8  # 사인파 한 주기의 경유점 수
J6_DIRECTION = 1  # 가쓰오부시 J6 상대 회전 +140도 → +150도, 도포 후 파지 자세 복원
AMPLITUDE_MM = 10.0  # 중심에서 한쪽 끝까지 거리(mm)
PREVIEW_CYCLES = 5  # 오프라인 비교용 예시 횟수


def shake_limits(fast=False):
    """Z 왕복과 J6 회전이 결합된 도포 스플라인에만 시험 속도와 가속도를 적용한다."""
    if fast:
        return 65, 35  # 관절 속도(도/s), 가속도(도/s²)
    return SHAKE_SPEED, SHAKE_ACCEL


def approach_points(angles=None):
    """첫 실측점의 XY에 파지점의 Z와 ABC를 적용해 수평 대각선 출발점을 만든다."""
    _, phases = new_box_preview.active_plan()
    start = phases[-1][2][-1].copy()
    grip = list(GRIP_TCP)
    if angles is not None:
        if len(angles) != 3 or not all(math.isfinite(a) for a in angles):
            raise ValueError("파지 각도 A, B, C 세 값을 확인하세요.")
        grip[3:] = angles
    aligned = list(AFTER_TILT_TCP[:2]) + grip[2:]
    if aligned[0] == grip[0] or aligned[1] == grip[1]:
        raise ValueError("레고 회피용 대각선 진입 좌표를 확인하세요.")
    return start, aligned, grip


def box_sequence(direction):
    """박스 왼쪽 변 중앙에서 Base -X로 보정한 회전 시작점과 J6 상대각을 계산한다."""
    x = new_box_preview.EDGE[0] + new_box_preview.BOX_DX_MM + BOX_OFFSET_X_MM
    y = new_box_preview.EDGE[1]
    if direction not in (None, -1, 1):
        raise ValueError("J6 방향은 +1 또는 -1로 지정하세요.")
    turn = None if direction is None else direction * J6_TURN_DEG
    return (x, y), turn


def spread_samples(cycles, progressive=True):
    """소스 시작점과 가쓰오부시 끝 여백으로 (진행률, Y mm, 상대 Z mm, 누적 J6 도)를 만든다."""
    if type(cycles) is not int or cycles < 1:
        raise ValueError("왕복 횟수는 양의 정수여야 합니다.")
    _, phases = new_box_preview.active_plan()
    first_y = phases[3][2][-1][1]
    last_y = phases[4][2][-1][1] + END_MARGIN_MM
    _, initial = box_sequence(J6_DIRECTION)
    if initial is None or last_y >= first_y:
        raise ValueError("회전 방향과 소스 도포 방향을 확인하세요.")
    count = cycles * SAMPLES_PER_CYCLE
    samples = []
    for i in range(count + 1):
        ratio = i / count
        y = first_y + (last_y - first_y) * ratio
        wave = math.sin(math.tau * (i % SAMPLES_PER_CYCLE) / SAMPLES_PER_CYCLE)
        if abs(wave) < 1e-9:
            wave = 0.0
        dz = AMPLITUDE_MM * wave
        # Z 왕복과 독립적으로 Y 진행률에 따라 마지막 10도를 균등 배분한다.
        turn = initial
        if progressive:
            turn += J6_DIRECTION * (J6_END_DEG - J6_TURN_DEG) * ratio
        samples.append((ratio, y, dz, turn))
    return samples
