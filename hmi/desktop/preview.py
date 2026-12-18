"""Offline motion preview for the REAL equipment panel. Nothing here sends a robot command.

The model uses the URDF chain in robot_view and the bridge's HOME and joint limits. The controller
plans the real path, so a preview is a reference for the operator, not a reachability guarantee.
"""
from math import radians

import numpy as np
# Doosan m0609.white.urdf (also used by robot_view and src/domain/m0609.ts). No Qt here: the ROS bridge imports this.
ORIGINS = (
    ((0, 0, .1345), (0, 0, 0)),
    ((0, .0062, 0), (0, -1.571, -1.571)),
    ((.411, 0, 0), (0, 0, 1.571)),
    ((0, -.368, 0), (1.571, 0, 0)),
    ((0, 0, 0), (-1.571, 0, 0)),
    ((0, -.121, 0), (1.571, 0, 0)),
)

# Same values as scripts/equipment.py, which cannot be imported without ROS.
HOME = (0., 0., 90., 0., 90., 0.)
LIMITS = (360, 360, 150, 360, 360, 360)
LIFT_MM = 100.
JOINT_RATE = 5.  # deg/s, the bridge's MoveJoint velocity
LIFT_RATE = 20.  # mm/s, the bridge's MoveLine velocity before the speed override


class Unreachable(ValueError):
    pass


def within_limits(joints):
    return all(abs(angle) <= limit for angle, limit in zip(joints, LIMITS))


def _rot(axis, angle):
    c, s = np.cos(angle), np.sin(angle)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def flange(joints):
    """Double precision copy of robot_view.arm_frames: Qt quaternions are single precision."""
    position, rotation = np.zeros(3), np.eye(3)
    for ((x, y, z), (rx, ry, rz)), angle in zip(ORIGINS, joints):
        position = position + rotation @ np.array([x, y, z])
        rotation = rotation @ _rot(2, rz) @ _rot(1, ry) @ _rot(0, rx) @ _rot(2, radians(angle))
    return position, rotation


def _error(joints, goal, goal_rotation):
    position, rotation = flange(joints)
    delta = goal_rotation @ rotation.T
    angle = np.arccos(np.clip((np.trace(delta) - 1) / 2, -1, 1))
    turn = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])
    turn = turn * (angle / (2 * np.sin(angle)) if angle > 1e-9 else .5)
    return np.concatenate([goal - position, turn])


def _solve(joints, goal, goal_rotation, tolerance=2e-4):
    """Damped least squares on position and orientation; joints in degrees."""
    q = np.array(joints, float)
    for _ in range(30):
        error = _error(q, goal, goal_rotation)
        if np.linalg.norm(error[:3]) < tolerance and np.linalg.norm(error[3:]) < 10 * tolerance:
            return q
        jacobian = np.empty((6, 6))
        for i in range(6):
            step = q.copy()
            step[i] += .01
            jacobian[:, i] = (error - _error(step, goal, goal_rotation)) / radians(.01)
        damping = .02 ** 2 * np.eye(6)
        change = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping, error)
        q += np.degrees(np.clip(change, -.05, .05))
    raise Unreachable('상승 경로 수렴 실패 · 도달 불가 또는 특이점 근처')


def lift_path(joints, millimetres=LIFT_MM, step_mm=2.):
    """Joint samples for a straight base +Z move of the flange with fixed orientation."""
    start, rotation = flange(joints)
    path = [np.array(joints, float)]
    count = max(1, int(round(millimetres / step_mm)))
    for index in range(1, count + 1):
        goal = start + np.array([0, 0, millimetres * index / count / 1000])
        reached = millimetres * (index - 1) / count
        try:
            q = _solve(path[-1], goal, rotation)
        except Unreachable:
            raise Unreachable(f'상승 {reached:.0f}mm 이후 도달 불가 · 팔 펴짐 또는 특이점 근처') from None
        if np.max(np.abs(q - path[-1])) > 15:
            raise Unreachable(f'상승 {millimetres * index / count:.0f}mm 부근 관절 급변 · 특이점 근처')
        if not within_limits(q):
            raise Unreachable(f'상승 {millimetres * index / count:.0f}mm 부근 관절 범위 초과')
        path.append(q)
    return [tuple(float(a) for a in q) for q in path]


def joint_path(start, goal, step_deg=1.):
    start, goal = np.array(start, float), np.array(goal, float)
    count = max(1, int(np.ceil(np.max(np.abs(goal - start)) / step_deg)))
    return [tuple(float(a) for a in start + (goal - start) * i / count) for i in range(count + 1)]


MIN_LIFT_MM = 5.  # same as the bridge: a smaller lift is skipped


def home_preview(joints):
    """Both HOME stages as the bridge runs them: lift only as far as reachable (at most 100 mm).

    Returns (samples, stage boundary index, estimated seconds at 100%, lift mm).
    """
    mm = reachable_lift(joints)
    lift = lift_path(joints, mm) if mm >= MIN_LIFT_MM else [tuple(float(a) for a in joints)]
    mm = mm if mm >= MIN_LIFT_MM else 0.
    back = joint_path(lift[-1], HOME)
    travel = float(np.max(np.abs(np.array(HOME) - np.array(lift[-1]))))
    return lift + back[1:], len(lift), mm / LIFT_RATE + travel / JOINT_RATE, mm


def lift_text(mm):
    if mm >= LIFT_MM:
        return '베이스 +Z 100mm 상승'
    return f'베이스 +Z {mm:.0f}mm 상승 (도달 한계)' if mm >= MIN_LIFT_MM else '상승 불가 · 바로 관절 복귀'


_planned = {}


def planned_lift(joints):
    """Cached reachable_lift for the panel, which refreshes every 0.3 s."""
    key = tuple(round(a, 1) for a in joints)
    if key not in _planned:
        _planned.clear()
        _planned[key] = reachable_lift(joints)
    return _planned[key]


def step(joints, index, sign):
    """Preview of one J±1° press, with the same limit check as the bridge."""
    goal = list(joints)
    goal[index] += sign
    if not within_limits(goal):
        raise Unreachable(f'J{index + 1} 관절 범위 초과')
    return tuple(goal)


def tcp_step(joints, axis, sign, amount=1., tool=(0., 0., 0.)):
    """Preview of one TCP jog step in the base frame: axis 0..2 moves X/Y/Z by amount mm with the
    orientation kept; axis 3..5 turns by amount deg about the base X/Y/Z axis through the TCP.

    tool is the TCP in the flange frame (m); a pure move does not need it.
    """
    start, rotation = flange(joints)
    name = ('X', 'Y', 'Z', 'RX', 'RY', 'RZ')[axis] + ('+' if sign > 0 else '−')
    if axis < 3:
        goal, goal_rotation = start + np.eye(3)[axis] * sign * amount / 1000, rotation
    else:
        goal_rotation = _rot(axis - 3, radians(sign * amount)) @ rotation
        tcp = start + rotation @ np.array(tool, float)
        goal = tcp - goal_rotation @ np.array(tool, float)
    try:
        q = _solve(joints, goal, goal_rotation, tolerance=1e-5)  # 0.01 mm: repeated steps must not drift
    except Unreachable:
        raise Unreachable(f'TCP {name} 도달 불가 · 팔 펴짐 또는 특이점 근처') from None
    if np.max(np.abs(q - np.array(joints, float))) > 15 or not clear_of_singularity(q):
        raise Unreachable(f'TCP {name} 특이점 근처 · 실기에서도 멈출 수 있음')
    if not within_limits(q):
        raise Unreachable(f'TCP {name} 관절 범위 초과')
    return tuple(float(a) for a in q)


def reachable_lift(joints, limit=LIFT_MM, step_mm=2., margin_mm=4.):
    """Largest straight base +Z lift (mm, at most limit) the model can follow, minus a margin.

    The controller rejects a MoveLine whose end pose is unreachable (error 1206), so HOME lifts only
    this far. The model matched received TCPs within 1 mm on 2026-12-15.
    """
    start, rotation = flange(joints)
    q, reached = np.array(joints, float), 0.
    count = int(limit / step_mm)
    for index in range(1, count + 1):
        try:
            nxt = _solve(q, start + np.array([0, 0, step_mm * index / 1000]), rotation)
        except Unreachable:
            break
        if np.max(np.abs(nxt - q)) > 15 or not within_limits(nxt) or not clear_of_singularity(nxt):
            break
        q, reached = nxt, step_mm * index
    return limit if reached >= limit else max(0., reached - margin_mm)


# The controller rejected end poses the model could still solve (error 1206, 2026-12-15 19:34:
# J3 27.8 -> 10.6 deg over a 24 mm lift). Stop the lift well before the stretched-elbow and
# wrist singularities. Thresholds are a conservative guess, not a controller value.
ELBOW_MARGIN = 18.  # |J3| in deg; 0 is the straight arm
WRIST_MARGIN = 10.  # |J5| in deg


def clear_of_singularity(joints):
    return abs(joints[2]) >= ELBOW_MARGIN and abs(joints[4]) >= WRIST_MARGIN
