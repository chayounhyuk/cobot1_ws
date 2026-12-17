"""GripperDA_v1의 현재 Base 자세에서 소스통 교시 출발점까지 접근 경로를 계산한다."""
import math

from robot_common import checks, motion_settings as settings
from robot_common.geometry import rotation, samples, verify
from . import real_path


def route(actual, start):
    """출발점 허용 오차 안이면 생략하고, 두 지점 중 높은 쪽에서 수평 이동과 회전을 한다."""
    checks.check_values(actual)
    checks.check_values(start)
    distance = math.dist(actual[:3], start[:3])
    angle = math.degrees((rotation(actual).inv() * rotation(start)).magnitude())
    if distance <= 1 and angle <= 1:
        return []
    goals = []
    # 이 높이는 장애물 통과 높이가 아니다. 실제 작업 공간은 현장에서 확인한다.
    height = max(actual[2], start[2])
    if actual[2] < height:
        up = list(actual)
        up[2] = height
        goals.append(up)
    if math.dist(actual[:2], start[:2]) > 0.000001 or angle > 0.000001:
        above = list(start)
        above[2] = height
        goals.append(above)
    if start[2] < height:
        goals.append(list(start))
    return goals


def predict(actual, joints, goals, inverse, forward, *, first_segment=1):
    """위치와 자세를 함께 보간하고 관절 한계, 급변, 복원 오차를 검사한다."""
    checks.limits(joints)
    verify(forward(joints), actual)
    before = actual
    current = list(joints)
    for number, goal in enumerate(goals, first_segment):
        print(f"접근 {number}구간 검사 중", goal, flush=True)
        for step, pose in enumerate(samples(before, goal), 1):
            try:
                angles = inverse(real_path.normalized(pose))
                checks.check_values(angles)
                for axis in range(6):
                    delta = math.remainder(angles[axis] - current[axis], 360)
                    if abs(delta) > settings.MAX_CHANGE:
                        raise SystemExit(f"J{axis + 1} 급변")
                    current[axis] += delta
                checks.limits(current)
                verify(forward(current), pose)
            except SystemExit as error:
                raise SystemExit(f"접근 {number}구간 표본 {step} 중단 · {error}") from error
        verify(forward(current), goal)
        before = goal
    return current
