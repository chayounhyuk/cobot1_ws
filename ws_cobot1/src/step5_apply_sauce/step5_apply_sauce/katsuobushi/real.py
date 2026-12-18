"""(옛 이름 katsuobushi_real_trial) 실물 가쓰오부시 접근의 로봇 연결(Robot), 경로 계획(plan), DRL 생성(drl)과 그리퍼 대기 부품.

planning.py, execution.py, handoff.py, runner.py가 불러 쓴다.
GripperDA_v1과 빈 RG2에서 시작해 소스 후퇴점에서 65 mm로 열고 통에 접근하는 흐름을 담는다.
직접 실행하는 명령은 없다(단독 실행 main, run, cycle은 정리하며 삭제). 실물 실행은 no_grip_trial을 쓴다.
"""
import math
import os

from robot_common import checks, motion_settings as settings
from robot_common.connection import READ_TRIES, wait_reply
from robot_common.geometry import samples, verify
from ..kinematics_cache import PROBE
from . import points as k
from .motion import finish_plan
from ..sauce import approach as linear_path
from ..sauce import box_140_path
from ..sauce import automatic_hand, controller, progressive_width, real_config, real_path

# 최근 실측 TCP 높이(mm)를 수평 접근의 기준으로 쓴다. 장애물 통과 보장값은 아니다.
TRANSFER_Z = 313.10

# 가쓰오부시 J6 초기 회전과 홈 복귀에만 적용하는 요청 관절 속도(도/s).
CYCLE_JOINT_V = 50

# 기존 대기 자세에는 전용 관절 경로를 유지한다. Base mm 및 ZYZ 도.
READY_TCP = [399.84, -64.99, 446.71, 78.08, -179.90, 78.15]
READY_JOINTS = [-10.0, 20.0, 26.0, 0.0, 134.0, -10.0]

# 소스 공정 종료 로그의 J1~6(도). 같은 팔 배치인지 확인하며 이 각도로 이동하지 않는다.
START_JOINTS = [-17.65, 57.62, 70.44, 77.61, 105.52, -34.63]


# 강의실에서 경로 계산 응답이 5초 안에 오지 않은 경우를 위한 조회 전용 대기 한도(초).
KINEMATICS_TIMEOUT = 15.0


class Robot(controller.SauceRobot):
    """기존 실물 서비스의 단일 제공자 검사와 시간 제한을 사용한다."""

    kin_cache = None  # 2026-12-18 cha: 실물 실행에서 runner 가 KinematicsCache 를 넣는다 (테스트·가상은 None)

    def call(self, service, path, **fields):
        """기구학 계산은 저장된 답이 있으면 그것을 쓰고, 없으면 제어기에 묻는다 (2026-12-18 cha, kinematics_cache)."""
        cache = self.kin_cache
        if cache is None:
            return self.call_live(service, path, **fields)
        return cache.lookup(
            path, self.tcp, fields, lambda: self.call_live(service, path, **fields),
            lambda: list(self.call_live(self.srv.Fkin, "motion/fkin", pos=list(PROBE), ref=0).conv_posx))

    def call_live(self, service, path, **fields):
        """정·역기구학 조회만 한 요청의 응답을 더 기다린다. 다른 호출은 기존 설정을 쓴다."""
        if path not in ("motion/fkin", "motion/ikin"):
            return super().call(service, path, **fields)
        if path not in self.clients:
            self.clients[path] = self.node.create_client(service, path)
        client = self.clients[path]
        if not client.wait_for_service(timeout_sec=5) or self.node.count_services(client.srv_name) != 1:
            raise SystemExit(f"{path} 서비스 미발견 또는 중복")
        self.settle(path)  # 2026-12-18 cha: 처음 쓰는 서비스는 1초 쉬고 첫 요청 (Discovery Server 첫 응답 유실)
        # 2026-12-18 cha: 기구학 계산은 읽기 전용이라 응답이 사라지면 다시 묻는다 (robot_common READ_TRIES 번)
        future = wait_reply(self.node, client, service.Request(**fields), KINEMATICS_TIMEOUT, READ_TRIES)
        if future is None:
            raise SystemExit(f"{path} 응답 없음 · 조회 대기 한도 {KINEMATICS_TIMEOUT:g}초 × {READ_TRIES}번")
        reply = future.result()
        if not reply or not reply.success:
            raise SystemExit(f"{path} 요청 실패")
        return reply

    def forward(self, joints):
        """현재 등록된 실물 TCP의 Base 자세를 계산한다."""
        return list(self.call(self.srv.Fkin, "motion/fkin", pos=list(joints), ref=0).conv_posx)


def environment():
    """강의실 실물 도메인과 서버 설정을 모두 검사한다.

    2026-12-16 (cha): 도메인 31 만 허용하던 것을 강의실 Discovery Server 를 쓰는 도메인 30·31 허용으로 바꿈.
    로봇 랜선 PC 의 bringup 이 도메인 30 + 강의실 서버로 떠 있다. 서버 없는 도메인 30(teamsod 가상)은 계속 거부한다.
    """
    if os.getenv("ROS_DOMAIN_ID") not in ("30", "31") or not os.getenv("ROS_DISCOVERY_SERVER"):
        raise SystemExit("실물 전용 · 강의실 서버 설정(도메인 30 또는 31 + ROS_DISCOVERY_SERVER) 필요")
    checks.check_environment()


def linear_approach(robot, pose, joints, start):
    """현재 팔 배치로 상승, 수평 정렬, 수직 하강을 미리 계산한다."""
    if not linear_path.route(pose, start):
        raise SystemExit("소스 후퇴점 TCP와 관절 자세 불일치")
    verify(robot.forward(joints), pose)
    space = robot.call(robot.srv.GetCurrentSolutionSpace, "aux_control/get_current_solution_space").sol_space
    if not 0 <= space <= 7:
        raise SystemExit("현재 팔 배치 오류")

    def inverse(point):
        """현재 팔 배치를 유지하는 관절각을 요청한다."""
        return robot.call(robot.srv.Ikin, "motion/ikin", pos=point, sol_space=space, ref=0).conv_posj

    above = start.copy()
    # 측정 흔들림으로 1 mm 이하의 별도 상승 명령이 생기지 않도록 한다.
    above[2] = pose[2] if pose[2] >= TRANSFER_Z - 1 else TRANSFER_Z
    goals = linear_path.route(pose, above)
    goals.append(start)
    moves = []
    before = pose
    current = joints
    for index, goal in enumerate(goals, 1):
        label = f"소스 후퇴점 접근 {index}/{len(goals)}"
        print(label, "Base TCP", goal, flush=True)
        current = linear_path.predict(before, current, [goal], inverse, robot.forward, first_segment=index)
        kind = "approach_line" if index == len(goals) else "travel"
        moves.append((label, kind, goal, current, None))
        before = goal
    if math.dist(current, START_JOINTS) > 1:
        raise SystemExit("직선 접근 종료 관절 자세가 소스 후퇴점과 다릅니다.")
    return moves


def approach(robot, pose, joints, start):
    """후퇴점은 생략하고 기존 대기는 관절 이동, 다른 자세는 직선 접근을 검사한다."""
    checks.limits(joints)
    checks.check_values(pose)
    if math.dist(joints, START_JOINTS) <= 1:
        verify(pose, start)
        print("이미 소스 후퇴점 · 접근 생략")
        return []
    if math.dist(joints, READY_JOINTS) > 1:
        return linear_approach(robot, pose, joints, start)
    verify(pose, READY_TCP)
    verify(robot.forward(joints), pose)
    # 출발 당시 팔 배치 대신 후퇴점에서 기록한 팔 배치로 목표를 계산한다.
    space = robot.call(robot.srv.GetSolutionSpace, "aux_control/get_solution_space",
                       pos=START_JOINTS).sol_space
    if not 0 <= space <= 7:
        raise SystemExit("후퇴점 팔 배치 오류")
    reply = robot.call(robot.srv.Ikin, "motion/ikin", pos=start, sol_space=space, ref=0)
    target = list(reply.conv_posj)
    checks.limits(target)
    if math.dist(target, START_JOINTS) > 1:
        raise SystemExit("후퇴점 계산 관절각과 실측값 불일치")
    # 관절 보간 표본에서 TCP가 양 끝점 범위를 벗어나거나 낮게 우회하는지 확인한다.
    count = math.ceil(max(abs(a-b) for a, b in zip(joints, target)) / settings.ANGLE_STEP)
    for i in range(1, count + 1):
        sample = [a + (b-a)*i/count for a, b in zip(joints, target)]
        checks.limits(sample)
        tcp = robot.forward(sample)
        checks.check_values(tcp)
        for axis in range(3):
            low, high = sorted([pose[axis], start[axis]])
            if not low - 1 <= tcp[axis] <= high + 1:
                raise SystemExit(f"자동 접근 표본 {i}/{count} · TCP {'XYZ'[axis]} 범위 이탈")
    verify(tcp, start)
    print(f"대기 자세 → 소스 후퇴점 · 관절 경로 {count}개 표본 확인 · 목표", target)
    return [("소스 후퇴점 자동 접근", "approach", start, target, None)]


def plan(robot, pose, joints):
    """자동 접근과 후퇴점 이후 모든 단계의 IK와 FK를 먼저 대조한다."""
    start, aligned, grip = k.approach_points()
    moves = approach(robot, pose, joints, start)
    if moves:
        pose = start
        joints = moves[-1][3]
        space = robot.call(robot.srv.GetSolutionSpace, "aux_control/get_solution_space", pos=joints).sol_space
    else:
        space = robot.call(robot.srv.GetCurrentSolutionSpace, "aux_control/get_current_solution_space").sol_space
    verify(robot.forward(joints), pose)
    if not 0 <= space <= 7:
        raise SystemExit("후퇴점 팔 배치 오류")
    moves.append((f"소스 후퇴점에서 빈 그리퍼 {real_config.SERVICE_OPEN_MM} mm 열기",
                  "preopen", start, joints.copy(), None))
    before = pose
    current = joints.copy()
    for label, target in [("자세 변경점", list(k.AFTER_TILT_TCP)), ("수평 정렬", aligned), ("대각선 진입", grip)]:
        for point in samples(before, target):
            reply = robot.call(robot.srv.Ikin, "motion/ikin", pos=point, sol_space=space, ref=0)
            checks.check_values(reply.conv_posj)
            for i, angle in enumerate(reply.conv_posj):
                delta = math.remainder(angle-current[i], 360)
                if abs(delta) > settings.MAX_CHANGE:
                    raise SystemExit(f"{label} J{i+1} 급변")
                current[i] += delta
            checks.limits(current)
            verify(robot.forward(current), point)
        moves.append((label, "line", target, current.copy(), None))
        before = target
    moves.append(("통 파지", "hold", grip, current.copy(), None))
    moves.extend(finish_plan(robot, grip, current, aligned, k.PREVIEW_CYCLES))
    return moves


def drl(kind, target, joints, points, fast=False):
    """가상 속도를 가져오지 않고 실물 시험 설정으로 DRL 한 구간을 만든다."""
    # 소스통의 직선 목표 속도와 가속도를 공유한다. 빈 그리퍼 접근에만 접근 회전 속도를 쓴다.
    if kind in ("travel", "approach_line"):
        return box_140_path.travel_drl([real_path.normalized(target)])
    if kind == "line" and points == "flip":
        # 2026-12-18 cha: 통 세우기(되돌리기). TCP 위치는 유지하고 자세만 돌리는 movel 의 회전 속도·가속도를
        # 뒤집기(FLIP_V / FLIP_A)와 같게. 직선 속도·가속도는 다른 직선과 같다.
        values = ", ".join(f"{value:.6f}" for value in real_path.normalized(target))
        return (f"movel(posx({values}), v=[{box_140_path.box.LINE_V}, {real_config.FLIP_V}], "
                f"a=[{real_config.LINE_A}, {real_config.FLIP_A}], ref=DR_BASE)")
    if kind == "line":
        return box_140_path.line(real_path.normalized(target), settings.BASE_ROT_V)
    if kind in ("preopen", "hold", "open"):
        return None
    if kind in ("joint", "approach"):
        command = "movej(posj(" + ", ".join(f"{q:.6f}" for q in joints) + ")"
    elif kind in ("entry", "spline"):
        rows = []
        for angles in points:
            rows.append("posj(" + ", ".join(f"{q:.6f}" for q in angles) + ")")
        command = "movesj([" + ", ".join(rows) + "]"
    else:
        raise ValueError("실물 동작 종류 오류")
    speed = CYCLE_JOINT_V if kind == "joint" else real_config.TURN_V
    accel = real_config.TURN_A
    if kind == "joint" and points == "flip":  # 통 뒤집기·되돌리기 J6 회전 (2026-12-17 HMI)
        speed, accel = real_config.FLIP_V, real_config.FLIP_A
    if kind == "spline":
        speed, accel = k.shake_limits(fast)
    return f"{command}, vel={speed}, acc={accel}, mod=DR_MV_MOD_ABS)"


class ApproachHand(automatic_hand.AutomaticHand):
    """후퇴점에 도착하기 전에는 빈 그리퍼의 초기 폭을 그대로 유지한다."""

    def matches(self, status):
        """첫 개방 전에는 정지·비파지와 초기 폭을 확인하고 이후에는 기존 검사를 쓴다."""
        if self.target is not None:
            return super().matches(status)
        busy, grip, width = status
        if busy or grip or width > real_config.SERVICE_OPEN_MM + real_config.WIDTH_TOL:
            return False
        if not hasattr(self, "initial_width"):
            self.initial_width = width
        return abs(width - self.initial_width) <= real_config.WIDTH_TOL


class ManualHand:
    """상태 서비스가 없는 장비에서 폭 명령과 작업자 확인을 분리한다."""

    def __init__(self, robot):
        """명령 서비스 연결만 검사한다. 시작 시 실제 파지 여부는 알 수 없다."""
        self.robot = robot
        self.holding = False
        self.target = None
        progressive_width.check_service(robot)

    def check(self):
        """다음 단계마다 명령 서비스 제공자가 하나인지 검사한다."""
        if self.robot.node.count_services(progressive_width.SERVICE) != 1:
            raise SystemExit("RG2 제어 서비스 미발견 또는 중복")

    def wait(self, opening=False):
        """그리퍼가 정지한 뒤 현장 확인을 받은 경우에만 다음 동작을 허용한다."""
        if self.target is None:
            message = "빈 그리퍼, 단독 제어, 힘 설정, 접근 경로와 65 mm 개방 공간을 확인한 경우"
            word = "EMPTY"
        elif opening:
            message = "65 mm 개방 완료와 가쓰오부시 통 진입 공간을 확인한 경우"
            word = "OPEN"
        elif self.holding:
            message = "통을 안정적으로 잡았고 상승·회전·도포가 가능한 경우"
            word = "HOLD"
        else:
            message = "통이 받침에 서 있고 그리퍼가 완전히 열려 분리된 경우"
            word = "FREE"
        try:
            answer = input(f"그리퍼 정지 후 {message}만 {word} 입력 > ")
        except EOFError:
            raise SystemExit("현장 확인 입력 종료 · 후속 명령 취소") from None
        if answer.strip() != word:
            raise SystemExit("현장 확인 취소 · 현재 그리퍼 명령 유지, 후속 명령 없음")


def change_grip(hand, holding, expected):
    """파지점에서만 폭을 한 번 요청하고 선택한 방식으로 확인을 기다린다."""
    if holding == hand.holding:
        raise SystemExit("파지와 반납 순서 불일치")
    controller.unchanged(hand.robot, list(k.GRIP_TCP), expected)
    hand.check()
    target = real_config.profile("hold") if holding else real_config.SERVICE_OPEN_MM
    progressive_width.send(hand.robot, round(target * 10))
    hand.holding = holding
    hand.target = target
    hand.wait()
