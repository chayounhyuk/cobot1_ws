"""140×70 mm 상자 안쪽을 직선으로 연결하는 도포 경로. 기준은 Base와 GripperDA_v1이다."""
from robot_common.poses import P_HOME
from . import box_140_config as base

DISPENSE_TURN_DEG = -180.0  # J6 상대 회전(도). 반납 전에는 반대 부호로 복원한다.
PICK_GAP_Y_MM = 100.0  # 파지점에서 Base -Y로 물러난 하강 위치(mm)
MARGIN = 15.0  # 박스 네 변에서 안쪽으로 확보하는 목표 거리(mm)
CYCLES = 3  # X 방향 왕복 횟수
# 진행 방향(Base -Y) 끝쪽에서 줄이는 거리(mm). 2026-12-16 사용자 요청: 박스 길이만큼 다 뿌리면 문제가 있어 40 mm 줄인다.
# 시작점(박스 왼쪽 변 중앙에서 MARGIN 안쪽)은 그대로이고 끝점만 당겨진다. 진행 거리 110 → 70 mm, 좌우 폭과 왕복 횟수는 그대로.
SHORTEN_MM = 40.0


def stroke(edge):
    """왼쪽 변 중앙에서 -Y로 진행하고 ±X 끝점을 번갈아 연결한 뒤 중앙에서 끝낸다.

    진행 거리(mm) = 박스 길이 - 양쪽 여유(MARGIN × 2) - 끝쪽 단축(SHORTEN_MM). 지금 140 - 30 - 40 = 70 mm.
    """
    length = base.LENGTH - 2 * MARGIN - SHORTEN_MM
    half = base.WIDTH / 2 - MARGIN
    if min(length, half, MARGIN) <= 0 or type(CYCLES) is not int or CYCLES < 1:
        raise ValueError("박스 크기와 여유, 반복 횟수를 확인하세요.")
    first = edge.copy()
    first[1] -= MARGIN
    points = [first]
    # 반 주기마다 방향을 바꾼다. 첫 점과 마지막 점은 중심선이므로 간격도 절반이다.
    pitch = length / (2 * CYCLES)
    for index in range(2 * CYCLES):
        point = first.copy()
        point[0] += half if index % 2 == 0 else -half
        point[1] -= (index + 0.5) * pitch
        points.append(point)
    last = first.copy()
    last[1] -= length
    points.append(last)
    return points


def plan(home_z=P_HOME[2]):
    """파지와 반납은 보존하고 이송·회전·하강·상승 위치를 새 도포 경로와 맞춘다."""
    start, phases = base.plan(home_z)
    # 상공과 하강점만 -Y로 옮긴다. 파지 및 반납 좌표는 유지한다.
    grip = phases[0][2][-1]
    side = grip.copy()
    side[1] -= PICK_GAP_Y_MM
    start[1] = side[1]
    phases[0] = ("open", 0, [side, grip])
    edge = phases[3][2][0].copy()
    edge[1] += base.MARGIN
    points = stroke(edge)
    phases[1][2][-1][:2] = points[0][:2]
    phases[2][2][0][:2] = points[0][:2]
    phases[3][2][0] = points[0]
    phases[4][2][:] = points[1:]
    phases[5][2][0][:2] = points[-1][:2]
    phases[6][2][0][:2] = points[-1][:2]

    # 실제 J6 회전 방향과 도포 중 TCP의 C각을 같은 기준으로 맞춘다.
    turned_c = phases[1][2][-1][5] + DISPENSE_TURN_DEG
    for _, _, goals in phases[2:6]:
        for pose in goals:
            pose[5] = turned_c
    phases[2] = (None, DISPENSE_TURN_DEG, phases[2][2])
    phases[6] = (None, -DISPENSE_TURN_DEG, phases[6][2])
    # 반납하고 통이 분리된 뒤 진입 직전 위치로 수평 후퇴한다.
    phases.append(("release", 0, [side.copy()]))
    return start, phases
