"""새 박스 도포 경로(Base 기준 GripperDA_v1 왼쪽 변 중앙 TCP, 회전 후 자세 가정)를 계산한다.

active_plan()을 실물 경로 계획(planning.py)과 가상 경로(virtual/step5_plan.py)가 함께 쓴다.
로봇 연결 및 실행 기능은 없다. 교시값 비교 출력(compare)은 정리하며 삭제했다.
"""
from robot_common.poses import P_HOME

from . import box_140_short as box

BOX_DX_MM = -60.0  # 실물 박스도 원래 교시점에서 Base -X로 60 mm 평행 이동해야 한다.
DROP_MM = 30.0  # 새 기준점에서 도포할 때만 Base Z를 더 내리는 거리(mm)
EDGE = (814.81, 14.65, 215.64, 69.31, 91.50, -95.98)


def points(direction, drop=DROP_MM, dx=BOX_DX_MM):
    """교시 자세를 유지하고 ±Y 방향의 사방 15 mm 여유 경로를 비교한다."""
    if direction not in (-1, 1):
        raise ValueError("진행 방향은 -1 또는 1이어야 합니다.")
    edge = list(EDGE)
    edge[0] += dx
    edge[2] -= drop
    result = box.stroke(edge)
    if direction == 1:
        for point in result:
            point[1] = 2 * edge[1] - point[1]
    return result


def plan(direction, home_z=P_HOME[2], dx=BOX_DX_MM):
    """교시 C가 뒤집은 후라는 가정으로 도포 전후 경로를 계산한다. 기존 박스 보정은 제외한다."""
    start, phases = box.plan(home_z)
    path = points(direction, dx=dx)
    before = path[0].copy()
    before[2] = EDGE[2]
    before[5] -= box.DISPENSE_TURN_DEG
    turned = before.copy()
    turned[5] = EDGE[5]
    raised = path[-1].copy()
    raised[2] = EDGE[2]
    upright = raised.copy()
    upright[5] = before[5]
    # 소스통을 들어 올린 위치에서 자세를 맞추고 새 박스 상공으로 이송한다.
    lifted = phases[1][2][0]
    aligned = lifted[:3] + before[3:]
    phases[1][2][1:] = [aligned, before]
    phases[2][2][0] = turned
    phases[3][2][0] = path[0]
    phases[4][2][:] = path[1:]
    phases[5][2][0] = raised
    phases[6][2][0] = upright
    phases[7][2][0] = aligned.copy()
    return start, phases


def active_plan(home_z=P_HOME[2]):
    """검사와 실행 모두 옮긴 박스 왼쪽에서 Base -Y로 도포한다."""
    return plan(-1, home_z)

