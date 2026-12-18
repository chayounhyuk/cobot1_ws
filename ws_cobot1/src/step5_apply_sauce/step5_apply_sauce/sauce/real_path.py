"""실측 소스통 경로를 RG2 조작 사이의 DRL 구간으로 나누고 이동 전 전 구간을 검사한다."""
import math
from robot_common import checks, motion_settings as settings
from robot_common.geometry import offset_tool_z, verify
from . import config, real_config as c
from .zigzag import zigzag_stroke


def plan():
    """출발 자세와 (그리퍼 상태, J6 상대각 또는 0, 도착점 목록) 순서를 계산한다."""
    grip, above, box = config.taught_transfer()
    turned, stroke, raised = zigzag_stroke(box)
    upright = raised.copy()
    upright[5] -= config.TURN_DEG
    side = list(offset_tool_z(grip, -c.SIDE_MM))
    start = side.copy()
    start[2] = above[2]
    return start, [
        ("open", 0, [side, grip]),
        ("hold", 0, [above, box]),
        (None, config.TURN_DEG, [turned]),
        (None, 0, [stroke[0]]),
        ("squeeze", 0, stroke[1:]),
        ("hold", 0, [raised]),
        (None, -config.TURN_DEG, [upright]),
        (None, 0, [above, grip]),
    ]


def normalized(pose):
    """같은 ZYZ 자세의 마지막 각도(도)를 제어기 입력 범위로 맞춘다."""
    result = list(pose)
    result[5] = (result[5] + 180) % 360 - 180
    return result


def drl(turn, goals):
    """J6 상대 회전 또는 Base 기준 직선 이동을 생성한다. 그리퍼 제어는 포함하지 않는다."""
    if turn:
        return f"movej(posj(0,0,0,0,0,{turn}), v={c.SAUCE_FLIP_V}, a={c.SAUCE_FLIP_A}, mod=DR_MV_MOD_REL)"
    lines = []
    for goal in goals:
        values = ", ".join(f"{value:.6f}" for value in normalized(goal))
        lines.append(f"movel(posx({values}), v={c.LINE_V}, a={c.LINE_A}, ref=DR_BASE)")
    return "\n".join(lines)


def predict(start, phases, joints, inverse, forward):
    """현재 팔 배치에서 이동 표본과 J6 회전을 검사하고 각 구간의 예상 관절각을 반환한다."""
    checks.limits(joints)
    verify(forward(joints), start)
    current = list(joints)
    before = start
    ends = []
    for number, (_, turn, goals) in enumerate(phases, 1):
        for goal in goals:
            distance = math.dist(before[:3], goal[:3])
            count = 12 if turn else max(1, math.ceil(distance / settings.STEP))
            initial = current.copy()
            for step in range(1, count + 1):
                pose = before.copy()
                if turn:
                    delta = turn * step / count
                    current[5] = initial[5] + delta
                    pose[5] += delta
                else:
                    for axis in range(3):
                        pose[axis] += (goal[axis] - before[axis]) * step / count
                    angles = inverse(normalized(pose))
                    checks.check_values(angles)
                    for i in range(6):
                        delta = math.remainder(angles[i] - current[i], 360)
                        if abs(delta) > settings.MAX_CHANGE:
                            raise SystemExit(f"{number}구간 J{i+1} 급변")
                        current[i] += delta
                checks.limits(current)
                verify(forward(current), pose)
            verify(pose, goal)
            before = goal
        ends.append(current.copy())
    return ends
