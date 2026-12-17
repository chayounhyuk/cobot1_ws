"""지그재그 도포 구간의 점과 조임 각도 표본을 계산하는 경로 부품.

box_140_path.py, real_path.py, cycle_motion.py가 불러 쓴다. 로봇 연결과 실행 기능은 없다.
옛 teamsodvir 단독 시험(cycle, main 등)은 정리하며 삭제했다.
"""
import math

from . import config
from . import zigzag_config as settings


def zigzag_points(start):
    """하강점에서 손끝 반대로 진행하고 좌우로 왕복하는 Base 좌표(mm, 도)를 만든다."""
    length = settings.ZIGZAG_LENGTH_MM
    amplitude = settings.ZIGZAG_AMPLITUDE_MM
    cycles = settings.ZIGZAG_COUNT
    steps = settings.POINTS_PER_CYCLE
    for value in (length, amplitude):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("진행 거리와 진폭은 양수여야 합니다.")
    if type(cycles) is not int or cycles < 1 or type(steps) is not int or steps < 4 or steps % 4:
        raise ValueError("반복 수는 양의 정수, 주기당 경유점 수는 양의 4의 배수여야 합니다.")
    count = cycles * steps
    if count > settings.MAX_POINTS:
        raise ValueError("가상 제어기의 경유점 수를 초과했습니다.")
    a, b = math.radians(start[3]), math.radians(start[4])
    if abs(math.cos(b)) > 1e-6:
        raise ValueError("수평 손끝 자세가 필요합니다.")
    fx = math.cos(a) * math.sin(b)
    fy = math.sin(a) * math.sin(b)
    points = []
    for i in range(count + 1):
        # 손끝 반대 방향으로 진행하며 수직인 방향으로 왕복한다.
        offset = amplitude * math.sin(math.tau * i / steps)
        progress = length * i / count
        pose = start.copy()
        pose[0] += round(-progress * fx + offset * fy, 9)
        pose[1] += round(-progress * fy - offset * fx, 9)
        points.append(pose)
    return points


def zigzag_stroke(box):
    """박스 위에서 J6를 회전한 후 Base Z로 하강하고 지그재그 끝에서 원래 높이로 상승한다."""
    distance = settings.ZIGZAG_DOWN_MM
    if not math.isfinite(distance) or distance <= 0:
        raise ValueError("지그재그 도포 하강 거리는 양수여야 합니다.")
    turned, _ = config.dispense_segment(box)
    low = turned.copy()
    low[2] -= distance
    points = zigzag_points(low)
    raised = points[-1].copy()
    raised[2] = turned[2]
    return turned, points, raised
