"""140×70 mm 전용 검사. 상공 자세 변경은 짧은 회전으로 보간하고 J6 반회전은 직접 검사한다."""
from robot_common import motion_settings as settings
from . import real_path, stroke_check, approach, approach_config, real_config, box_140_config as box


def predict(start, phases, joints, inverse, forward):
    """상승 후 정렬과 반납 전 자세 복원도 포함해 각 구간의 끝 관절각을 반환한다."""
    before = start
    current = list(joints)
    ends = []
    for number, phase in enumerate(phases, 1):
        name, turn, goals = phase
        try:
            if name == "squeeze" and not turn:
                current = stroke_check.predict(before, phase, current, inverse, forward)
            elif not turn and any(goal[3:] != before[3:] for goal in goals):
                current = approach.predict(before, current, goals, inverse, forward)
            else:
                current = real_path.predict(before, [phase], current, inverse, forward)[0]
        except SystemExit as error:
            message = str(error).removeprefix("1구간 ")
            raise SystemExit(f"도포 {number}구간 · {message}") from error
        ends.append(current.copy())
        before = goals[-1]
    return ends


def preflight(robot, actual, joints, start, phases):
    """제어기에서 관절각과 TCP를 상호 검증한다. 이동 및 출력 요청은 하지 않는다."""
    srv = robot.srv
    space = robot.call(srv.GetCurrentSolutionSpace, "aux_control/get_current_solution_space").sol_space
    if not 0 <= space <= 7:
        raise SystemExit("팔 배치 조회 실패")

    def inverse(pose):
        """현재 팔 배치에서 Base 자세를 관절각으로 바꾼다."""
        result = robot.call(srv.Ikin, "motion/ikin", pos=pose, sol_space=space, ref=0)
        return list(result.conv_posj)

    def forward(angles):
        """관절각에 해당하는 Base TCP 자세를 읽는다."""
        result = robot.call(srv.Fkin, "motion/fkin", pos=angles, ref=0)
        return list(result.conv_posx)

    expected = list(joints)
    if actual != start:
        expected = approach.predict(actual, joints, [start], inverse, forward)
    ends = predict(start, phases, expected, inverse, forward)
    return expected, ends


def line(goal, rotation_speed=None, acceleration=real_config.LINE_A):
    """140×70 시험의 직선 목표 속도(mm/s)를 적용하고 회전 속도(도/s)는 구간별로 유지한다."""
    values = ", ".join(f"{value:.6f}" for value in goal)
    speed = box.LINE_V
    accel = acceleration
    if rotation_speed is not None:
        speed = [box.LINE_V, rotation_speed]
        accel = [acceleration, settings.ROT_A]
    return f"movel(posx({values}), v={speed}, a={accel}, ref=DR_BASE)"


def travel_drl(goals):
    """빈 그리퍼의 홈 복귀와 통 앞 접근에 기존 접근 회전 속도를 적용한다."""
    return "\n".join(line(goal, approach_config.ROT_V) for goal in goals)


def drl(before, turn, goals, *, zigzag=False, acceleration=real_config.LINE_A):
    """직선 속도는 통일하고 손목 반회전과 상공 자세 정렬 속도는 유지한다."""
    if turn:
        return real_path.drl(turn, goals)
    lines = []
    for goal in goals:
        if zigzag and goal[2:] != before[2:]:
            raise ValueError("도포 중 높이 또는 자세 변경")
        rotation_speed = None
        if goal[3:] != before[3:]:
            rotation_speed = settings.BASE_ROT_V
        lines.append(line(real_path.normalized(goal), rotation_speed, acceleration))
        before = goal
    return "\n".join(lines)


def spline_drl(before, goals):
    """도포 사인파 경유점을 movesx 한 줄로 이어 멈춤 없이 지나간다 (2026-12-18 cha). 높이·자세는 바꾸지 않는다.

    속도·가속도는 box_140_short.SINE_V / SINE_A (100 mm/s, 100 mm/s²). 실제 곡선은 제어기가 보간한다.
    """
    from .box_140_short import SINE_A, SINE_V
    if not goals or len(goals) > 100:
        raise ValueError("도포 경유점 수 오류 (1~100)")
    for goal in goals:
        if goal[2:] != before[2:]:
            raise ValueError("도포 중 높이 또는 자세 변경")
    rows = ["posx(" + ", ".join(f"{value:.6f}" for value in real_path.normalized(goal)) + ")" for goal in goals]
    return f"movesx([{', '.join(rows)}], vel={SINE_V}, acc={SINE_A}, ref=DR_BASE)"
