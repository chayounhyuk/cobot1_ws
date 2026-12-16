"""칸 하나의 직선 구간과 검사할 중간 좌표를 계산한다. 로봇에 연결하지 않는다."""
import math

from ..common.geometry import samples
from ..common.settings import STEP
from . import config as c


def approach_stages(p):
    """접근 자세에서 J6 회전 직전까지의 직선 구간 (단계명, 시작, 도착)."""
    return [
        ("하강", p.above, p.target),
        ("삽입", p.target, p.insert),
        ("삽입 후 후퇴", p.insert, p.hold),
        ("상승", p.hold, p.lift),
    ]


def stop_heights(p):
    """보호 하강이 멈출 수 있는 높이 중 검사할 대표값: 시작하자마자 정지(안전 힘), 찌른 높이, 최대 하강."""
    return [p.start[2], p.hold[2], p.bottom[2]]


def exit_stages(p, stop_z):
    """회전 후 stop_z 에서 멈췄다고 보고 후퇴·상승까지의 직선 구간을 만든다."""
    stop = (*p.turn[:2], stop_z, *p.turn[3:])
    back = c.retract_from(stop)
    stages = [("회전 후 하강", p.turn, p.start)]
    if stop_z < p.start[2]:
        stages.append(("보호 하강", p.start, stop))
    stages.append(("후퇴", stop, back))
    stages.append(("안전 높이", back, c.raise_from(back)))
    return stages


def line_samples(before, goal):
    """직선 구간을 STEP(mm) 이하 간격으로 나눈다. 자세가 다르면 회전도 함께 보간한다."""
    if list(before[3:]) != list(goal[3:]):
        yield from samples(list(before), list(goal))
        return
    count = max(1, math.ceil(math.dist(before[:3], goal[:3]) / STEP))
    for step in range(1, count + 1):
        pose = list(goal)
        for axis in range(3):
            pose[axis] = before[axis] + (goal[axis] - before[axis]) * step / count
        yield pose
