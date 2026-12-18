"""140×70 mm 박스용 별도 경로. Base 좌표, GripperDA_v1 TCP, 길이 mm, 각도 도."""
import math
from robot_common.poses import P_HOME
from . import home_box_config, zigzag_config

# 사용자 교시 파지점. 반납할 때에도 같은 GripperDA_v1 자세를 사용한다.
TAUGHT_GRIP = (595.70, 242.01, 129.25, 92.09, 93.71, 95.15)
# 교시 XYZ는 유지하고 B를 90도로 맞춰 TCP +Z축을 수평으로 둔다.
GRIP_ANGLES = (TAUGHT_GRIP[3], 90.0, TAUGHT_GRIP[5])
GRIP = TAUGHT_GRIP[:3] + GRIP_ANGLES

LENGTH = 140.0  # 왼쪽에서 오른쪽으로 Base -Y 방향이라고 가정
WIDTH = 70.0  # Base X 방향
MARGIN = 10.0  # 중심 경로와 각 변 사이의 목표 여유
CYCLES = 5
LINE_V = 50  # 140×70 시험의 모든 직선 목표 속도(mm/s). 회전 속도와 가속도는 유지


def stroke(edge):
    """이전 도포 시작점이 왼쪽 변 중앙일 때 양 끝을 안으로 들여 5회 왕복한다."""
    length = LENGTH - 2 * MARGIN
    amplitude = WIDTH / 2 - MARGIN
    steps = zigzag_config.POINTS_PER_CYCLE
    count = CYCLES * steps
    if min(length, amplitude, MARGIN) <= 0 or not 0 < count <= zigzag_config.MAX_POINTS:
        raise ValueError("박스 크기와 여유, 왕복 횟수를 확인하세요.")
    points = []
    for i in range(count + 1):
        point = edge.copy()
        point[0] += round(amplitude * math.sin(math.tau * i / steps), 9)
        point[1] -= MARGIN + length * i / count
        points.append(point)
    return points


def plan(home_z=P_HOME[2]):
    """홈 높이에서 바로 수직 접근한다. 통을 들어 올린 뒤에만 박스 자세로 맞춘다."""
    _, old = home_box_config.plan()
    box = old[1][2][-1].copy()
    points = stroke(old[3][2][0])
    box[:2] = points[0][:2]
    grip = list(GRIP)
    if not grip[2] < home_z <= box[2]:
        raise ValueError("홈 높이와 파지 높이를 확인하세요.")
    overhead = grip.copy()
    overhead[2] = home_z
    lifted = grip.copy()
    lifted[2] = box[2]
    aligned = lifted[:3] + box[3:]
    turned = box[:3] + points[0][3:]
    raised = points[-1].copy()
    raised[2] = box[2]
    upright = raised[:3] + box[3:]
    return overhead, [
        ("open", 0, [grip]),
        ("hold", 0, [lifted, aligned, box]),
        (None, old[2][1], [turned]),
        (None, 0, [points[0]]),
        ("squeeze", 0, points[1:]),
        ("hold", 0, [raised]),
        (None, old[6][1], [upright]),
        (None, 0, [aligned.copy(), lifted.copy(), grip.copy()]),
    ]
