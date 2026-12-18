"""한 사이클의 경로 검사와 DRL 준비. 이동 및 그리퍼 쓰기 요청은 보내지 않는다."""
import math
from time import perf_counter

from robot_common import checks
from robot_common.poses import HOME, P_HOME
from step5_apply_sauce.katsuobushi import real as flakes
from step5_apply_sauce.sauce import box_140_path, cycle_motion, new_box_preview


class Calculations:
    """같은 공정의 동일한 역기구학 계산만 재사용하고 정기구학은 매번 대조한다."""

    def __init__(self, robot):
        """TCP 준비 후 한 사이클에만 쓸 저장소를 만든다."""
        self.robot = robot
        self.srv = robot.srv
        self.solutions = {}
        self.hits = 0
        self.requests = 0

    def call(self, service, path, **fields):
        """TCP 이름, 팔 배치, 기준 좌표계와 목표가 모두 같은 계산만 재사용한다."""
        if path != "motion/ikin":
            return self.robot.call(service, path, **fields)
        key = (self.robot.tcp, fields["sol_space"], fields["ref"], tuple(fields["pos"]))
        if key in self.solutions:
            self.hits += 1
            return self.solutions[key]
        result = self.robot.call(service, path, **fields)
        checks.check_values(result.conv_posj)
        self.requests += 1
        self.solutions[key] = result
        return result

    def forward(self, joints):
        """현재 활성 TCP로 관절각 J1~6(도)을 Base 자세로 복원한다."""
        return self.robot.forward(joints)


class PredictedRetreat:
    """이동 전 가쓰오부시 경로 검사에서 예상 후퇴점에 해당하는 팔 배치를 사용한다."""

    def __init__(self, calculations, joints):
        """후퇴점 관절각(도)으로 팔 배치를 구하고 현재 팔 배치와 구분한다."""
        self.calc = calculations
        self.srv = calculations.srv
        self.space = calculations.call(
            self.srv.GetSolutionSpace, "aux_control/get_solution_space", pos=list(joints))

    def call(self, service, path, **fields):
        """예상 시작점에서의 팔 배치 외에는 원래 계산 경로를 사용한다."""
        if path == "aux_control/get_current_solution_space":
            return self.space
        return self.calc.call(service, path, **fields)

    def forward(self, joints):
        """실물 TCP 기준 정기구학을 재검사한다."""
        return self.calc.forward(joints)


def verify_retreat(pose, joints):
    """소스 반납 후 TCP와 관절 자세가 가쓰오부시 시작 조건에 맞는지 검사한다."""
    checks.limits(joints)
    checks.verify(pose, flakes.k.approach_points()[0])
    if math.dist(joints, flakes.START_JOINTS) > 1:
        raise SystemExit("소스 후퇴점 관절각 불일치 · 가쓰오부시 진입 취소")


def topping_moves(calc, pose, joints):
    """가쓰오부시 단독 시험의 접근과 재개방을 제외하고 파지부터 홈까지 검사한다."""
    verify_retreat(pose, joints)
    moves = flakes.plan(calc, pose, joints)
    if not moves or moves[0][1] != "preopen":
        raise SystemExit("가쓰오부시 시작 순서 불일치")
    checks.verify(moves[0][2], pose)
    moves = moves[1:]
    if not moves or moves[-1][1] != "joint" or moves[-1][3] != HOME:
        raise SystemExit("홈 복귀 목표 누락")
    checks.verify(moves[-1][2], P_HOME)
    for label, kind, target, expected, points in moves:
        if kind in ("preopen", "approach", "approach_line", "travel"):
            raise SystemExit(f"통합 경로에서 허용하지 않은 재접근 · {label}")
    return moves


def programs(moves):
    """각 검사 지점 사이의 기존 DRL을 한 번 생성한다. 파지와 개방은 RG2가 담당한다."""
    codes = []
    for label, kind, target, joints, points in moves:
        code = flakes.drl(kind, target, joints, points)
        if kind not in ("hold", "open") and not code:
            raise SystemExit(f"DRL 누락 · {label}")
        codes.append(code)
    return codes


class CyclePlan:
    """소스 접근, 반납과 가쓰오부시 연결에 사용할 한 사이클의 계산 결과다."""

    def __init__(self, calc, pose, joints):
        """홈 또는 예상 홈에서 두 공정이 모두 가능한지 첫 이동 전에 검사한다."""
        begin = perf_counter()
        self.calc = calc
        self.start, self.phases = new_box_preview.active_plan(pose[2])
        cycle_motion.validate(self.start, self.phases, False)
        self.approach_code = box_140_path.travel_drl([self.start])
        self.above, ends = box_140_path.preflight(calc, pose, joints, self.start, self.phases)
        self.retreat = self.phases[-1][2][-1]
        if self.phases[-1][0] != "release":
            raise SystemExit("소스 반납 후 개방 단계 누락")
        predicted = PredictedRetreat(calc, ends[-1])
        self.moves = topping_moves(predicted, self.retreat, ends[-1])
        self.codes = programs(self.moves)
        print(f"전체 경로 준비 {perf_counter()-begin:.3f}초 · 역기구학 조회 {calc.requests}회"
              f" · 재사용 {calc.hits}회")

    def recheck_sauce(self, joints):
        """실측 접근 관절각으로 소스 경로를 다시 확인하고 구간별 목표를 반환한다."""
        _, ends = box_140_path.preflight(self.calc, self.start, joints, self.start, self.phases)
        verify_retreat(self.retreat, ends[-1])
        return ends

    def recheck_topping(self, pose, joints):
        """실측 후퇴점으로 재검사하고 바뀐 구간의 DRL만 다시 만든다."""
        actual = topping_moves(self.calc, pose, joints)
        if len(actual) != len(self.moves):
            raise SystemExit("가쓰오부시 구간 수 변경")
        codes = self.codes.copy()
        changed = 0
        for index, move in enumerate(actual):
            label, kind, target, expected, points = move
            if move[:2] != self.moves[index][:2]:
                raise SystemExit("가쓰오부시 구간 순서 변경")
            if move != self.moves[index]:
                codes[index] = flakes.drl(kind, target, expected, points)
                changed += 1
        print(f"가쓰오부시 변경 구간 {changed}개 · 누적 역기구학 재사용 {self.calc.hits}회")
        return actual, codes
