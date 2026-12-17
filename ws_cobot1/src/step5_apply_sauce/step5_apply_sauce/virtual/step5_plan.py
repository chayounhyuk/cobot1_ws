"""실물 소스 경로를 팀 가상 M0609의 기본 플랜지 좌표로 변환한다.

teamsod 환경의 manual_tests/virtual_trial.py에서 호출한다. Base 위치는 mm, ZYZ 및 J1~6은 도.
가상 홈 플랜지와 실측 GripperDA_v1 홈의 관계를 가정한다. 이동 명령은 보내지 않는다.
"""
import math
from copy import deepcopy
from time import perf_counter

from dsr_msgs2 import srv
from robot_common import checks, motion_settings as settings
from robot_common.geometry import rotation, samples, verify
from robot_common.poses import HOME, P_HOME
from robot_common.virtual import flange_target
from step5_apply_sauce.sauce import cycle_config, cycle_motion, new_box_preview, progressive_width, real_config


def source():
    """실물 planning.CyclePlan과 같은 경로(new_box_preview.active_plan)를 읽어 순서와 DRL 생성을 검사한다."""
    start, phases = new_box_preview.active_plan(P_HOME[2])
    cycle_motion.validate(start, phases, False)
    return start, phases


def targets(start, phases):
    """각 TCP 목표에 진입 전과 도착 후의 가상 그리퍼 폭(mm), J6 상대각을 붙인다."""
    opened = real_config.SERVICE_OPEN_MM
    result = [(0, opened, 0, start, None)]
    before = start
    for number, phase in enumerate(phases, 1):
        action, turn, goals = phase
        width = None
        stroke = None
        if action in ("open", "release"):
            width = opened
        elif action == "hold":
            width = real_config.profile("hold")
        elif action == "squeeze":
            stroke = progressive_width.Stroke(before, goals)
        for goal in goals:
            after = None
            if stroke:
                distance = stroke.distance(goal[:3])
                after = stroke.width(distance) / 10
            result.append((number, width, turn, goal, after))
            width = None
            before = goal
    return result


def solve(robot, space, flange, previous):
    """고정 팔 배치에서 가장 가까운 관절각을 선택하고 플랜지 복원 오차를 검사한다."""
    result = robot.call(srv.Ikin, "motion/ikin", pos=flange, sol_space=space, ref=0)
    checks.check_values(result.conv_posj)
    joints = []
    for index, angle in enumerate(result.conv_posj):
        delta = math.remainder(angle - previous[index], 360)
        if abs(delta) > settings.MAX_CHANGE:
            raise SystemExit(f"가상 J{index+1} 급변 {delta:.2f}도")
        joints.append(previous[index] + delta)
    checks.limits(joints)
    verify(robot.forward(joints), flange)
    return joints


class SauceMove:
    """소스 한 구간의 그리퍼 폭(mm), 가상 플랜지 목표와 관절 경유점(도)을 보관한다."""

    def __init__(self, target, flange, points):
        """이동 전후 폭이 None이면 해당 시점에는 그리퍼 명령을 보내지 않는다."""
        number, self.width_before, self.turn, goal, self.width_after = target
        self.label = "홈에서 접근"
        if number > 0:
            self.label = cycle_config.LABELS[number - 1]
        if self.turn:
            self.label += f" TCP 상대 회전 {self.turn:+g}도"
        self.flange = flange
        self.points = points
        self.joints = points[-1]


def tcp_samples(before, goal, turn):
    """직선 또는 회전 경유점을 만든다. 180도 회전은 실물 부호를 유지한다."""
    if not turn:
        return list(samples(before, goal))
    count = math.ceil(abs(turn) / settings.ANGLE_STEP)
    result = []
    for step in range(1, count + 1):
        point = before.copy()
        point[5] += turn * step / count
        result.append(point)
    return result


def build(robot, home, space, route):
    """실물 TCP 표본을 가상 플랜지로 변환하고 각 구간의 관절각을 검사한다."""
    before = P_HOME
    joints = list(HOME)
    moves = []
    for target in route:
        number, width, turn, goal, after = target
        points = []
        for point in tcp_samples(before, goal, turn):
            flange = flange_target(point, home)
            previous = joints
            joints = solve(robot, space, flange, previous)
            if turn and (joints[5] - previous[5]) * turn <= 0:
                raise SystemExit("가상 손목 회전 방향 반전")
            points.append(joints)
        verify(flange, flange_target(goal, home))
        if len(points) > 100:
            raise SystemExit("가상 관절 스플라인 경유점 100개 초과")
        moves.append(SauceMove(target, flange, points))
        before = goal
    return moves


def find_stroke(moves):
    """가쓰오부시 흔들기 구간을 찾아 다음 자세 복원 구간이 있는지 확인한다."""
    for index, move in enumerate(moves):
        if move[1] == "spline" and index + 1 < len(moves):
            return index
    raise SystemExit("가상 도포 또는 자세 복원 구간 누락")


def upright_path(robot, moves):
    """가상 통 세우기에서 TCP 위치를 유지하도록 회전 표본을 관절 경유점으로 바꾼다."""
    index = find_stroke(moves)
    _, _, start, joints, _ = moves[index]
    label, kind, end, expected, _ = moves[index + 1]
    if kind != "line":
        raise SystemExit("가상 도포 후 자세 복원 순서 변경")
    space = robot.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=joints).sol_space
    if not 0 <= space <= 7:
        raise SystemExit("가상 도포 끝 팔 배치 오류")
    home = robot.forward(HOME)
    difference = []
    for i in range(3):
        difference.append(P_HOME[i] - home[i])
    offset = rotation(home).inv().apply(difference)
    tcp = rotation(start).apply(offset) + start[:3]
    points = []
    for point in samples(start, end):
        point[:3] = (tcp - rotation(point).apply(offset)).tolist()
        previous = joints
        joints = solve(robot, space, point, previous)
        if previous[2] * joints[2] <= 0:
            raise SystemExit("가상 통 세우기 J3 0도 통과")
        points.append(joints)
    verify(point, end)
    if len(points) > 100 or math.dist(joints, expected) > 1:
        raise SystemExit("가상 통 세우기 경유점 또는 관절각 불일치")
    # 가상 finish의 entry는 관절 경유점을 기본 속도로 재생하고 도착을 확인한다.
    moves[index + 1] = (label, "entry", end, expected, points)


class Plan:
    """같은 가상 연결의 홈·팔 배치·전체 목표와 폭이 같을 때만 계산 결과를 재사용한다."""

    def __init__(self, robot):
        """가상 제어기 한 대에 한정해 최근 경로 하나만 메모리에 보관한다."""
        self.robot = robot
        self.key = None
        self.moves = None

    def prepare(self):
        """매번 가상 환경을 확인하고 경로 계산 또는 재사용 시간을 초 단위로 출력한다."""
        self.robot.ready()
        begin = perf_counter()
        home = self.robot.forward(HOME)
        space = self.robot.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=HOME).sol_space
        if not 0 <= space <= 7:
            raise SystemExit("가상 홈 팔 배치 오류")
        start, phases = source()
        route = targets(start, phases)
        key = (home, space, HOME, P_HOME, route, settings.ANGLE_STEP, settings.STEP,
               settings.MAX_CHANGE, settings.LIMITS, settings.MARGIN)
        label = "재사용"
        if key != self.key:
            self.moves = build(self.robot, home, space, route)
            # 원본 설정이 나중에 바뀌더라도 비교 기준은 유지한다.
            self.key = deepcopy(key)
            label = "최초 또는 변경 계산"
        print(f"가상 소스 경로 {label} · {perf_counter()-begin:.3f}초")
        return self.moves
