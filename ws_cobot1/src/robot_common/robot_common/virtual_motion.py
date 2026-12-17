"""가상 M0609(teamsodvir)에서 GripperDA_v1 목표를 재생하는 공통 부품. step1·step2·step7 가상 시험이 함께 쓴다.

2026-12-16 step1 virtual_motion.py에서 옮겼다. 가상 부품은 virtual.py(원래 step3·step5 가상 코드)를 쓴다.

동작 목록(moves)의 한 줄은 (종류, 설명, 값, 속도) 네 칸이다.
  - ("move", 설명, 목표 자세 [X, Y, Z mm, A, B, C 도], 직선 속도 mm/s)
  - ("gripper", 설명, RG2 목표 폭 mm, None)
  - ("tcp" 또는 "tool", 설명, 펜던트 등록 이름, None): 가상에서는 건너뛴다
가상 로봇에는 GripperDA_v1이 없어서, 실물 홈에서 잰 그리퍼-플랜지 관계로 좌표를 바꾼다(virtual.flange_target).
이 파일을 불러와도 로봇은 움직이지 않는다. 실물 로봇으로 보내는 기능은 없다.
"""
import time

from .checks import check_local_environment
from .geometry import samples
from .poses import HOME, P_HOME
from .virtual import VirtualPick, check_arrival, duration, finger_angle, flange_target, solve, spline, start_home


def line_speed(speed):
    """속도가 [직선 mm/s, 회전 도/s] 쌍이면 직선 속도만, 숫자면 그대로 반환한다(가상 재생 시간 계산용)."""
    if isinstance(speed, list):
        return speed[0]
    return speed


def build_plan(robot, moves):
    """홈(P_HOME)에서 출발해 각 이동을 5 mm·2도 간격으로 나누고 가상 관절각을 미리 구한다.

    반환값: (종류, 설명, 값, 속도, 플랜지 목표, 관절 경유점 목록) 목록. 그리퍼 단계는 뒤의 두 값이 None이다.
    로봇을 움직이지 않는다. 관절 급변(10도 초과), 관절 한계, 손목 특이점이 있으면 어느 구간인지 알리고 중단한다.
    """
    from dsr_msgs2 import srv

    robot.ready()
    home_flange = robot.forward(HOME)
    space = robot.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=HOME).sol_space
    before = list(P_HOME)
    joints = list(HOME)
    plan = []
    for kind, label, value, speed in moves:
        if kind != "move":  # 그리퍼, TCP, 툴 무게 단계는 관절 경로가 없다
            plan.append((kind, label, value, speed, None, None))
            continue
        points = []
        number = 0
        for pose in samples(before, value):
            number += 1
            flange = flange_target(pose, home_flange)
            try:
                joints = solve(robot, space, flange, joints)
            except SystemExit as error:
                raise SystemExit(f"{label} · 표본 {number} · {error}") from error
            points.append(joints)
        target = flange_target(value, home_flange)
        plan.append((kind, label, value, speed, target, points))
        rounded = [round(q, 2) for q in joints]
        print(f"검사 통과 · {label} · 표본 {len(points)}개 · 도착 J1~J6 {rounded}")
        before = list(value)
    return plan


MAX_SPLINE_POINTS = 100  # 가상 스플라인 한 번에 보낼 수 있는 관절 경유점 최대 개수(virtual.spline 제한)
STILL_CHECK_SEC = 0.5  # 멈춤 확인에서 관절각을 다시 읽는 간격(초)
STILL_TOLERANCE_DEG = 0.01  # 두 번 읽은 관절각이 이 값(도) 이내로 같으면 멈춘 것으로 본다
STILL_TIMEOUT_SEC = 120.0  # 이 시간(초) 안에 멈추지 않으면 중단한다. 재전송하지 않는다


def joints_close(first, second, tolerance):
    """두 관절각 목록(J1~J6, 도)이 모든 축에서 tolerance(도) 이내로 같으면 True를 반환한다."""
    for index in range(6):
        if abs(first[index] - second[index]) > tolerance:
            return False
    return True


class SteadyVirtualPick(VirtualPick):
    """VirtualPick과 같고, arrived()에서 가상 로봇이 완전히 멈춘 것을 먼저 확인한다.

    VirtualPick은 동작 명령 뒤 0.5초만 기다리고 위치를 읽는다. 제어기가 스플라인 시간을 요청보다
    늘리면 아직 움직이는 중에 위치를 읽어 "목표 불일치"가 날 수 있어서(2026-12-16 확인) 보완한다.
    """

    def wait_still(self):
        """로봇 상태가 대기(1)이고 관절각이 STILL_CHECK_SEC 간격으로 두 번 같을 때까지 기다린다."""
        from dsr_msgs2 import srv

        begin = time.monotonic()
        previous = list(self.call(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
        while True:
            time.sleep(STILL_CHECK_SEC)
            current = list(self.call(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
            state = self.call(srv.GetRobotState, "system/get_robot_state").robot_state
            if state == 1 and joints_close(previous, current, STILL_TOLERANCE_DEG):
                return
            if time.monotonic() - begin > STILL_TIMEOUT_SEC:
                raise SystemExit("가상 로봇이 멈추지 않습니다. 재전송하지 않고 중단합니다.")
            previous = current

    def arrived(self, goal):
        """로봇이 멈춘 뒤 기존 방식대로 플랜지 위치(1 mm, 1도 이내)를 확인한다."""
        self.wait_still()
        super().arrived(goal)  # super()는 부모 클래스(VirtualPick)의 같은 이름 함수를 부른다


def split_points(points):
    """관절 경유점 목록을 MAX_SPLINE_POINTS개 이하 묶음으로 나눠 [[...], [...]] 형태로 반환한다."""
    chunks = []
    for begin in range(0, len(points), MAX_SPLINE_POINTS):
        chunks.append(points[begin:begin + MAX_SPLINE_POINTS])
    return chunks


def run_plan(robot, plan):
    """가상 홈으로 관절 이동한 뒤 계획을 순서대로 재생하고, 매 이동 후 도착 관절각(1도 이내)을 확인한다.

    경유점이 100개를 넘는 긴 이동은 묶음으로 나눠 재생한다. 각 묶음의 끝 플랜지 위치는 순기구학으로 구한다.
    """
    previous, before_flange = start_home(robot)
    for kind, label, value, speed, target, points in plan:
        print(label, flush=True)
        if kind == "gripper":
            robot.grip(finger_angle(value))
            continue
        if kind != "move":
            # 가상 로봇에는 Brush, Brush_Weight 같은 펜던트 등록 이름이 없다. 좌표는 계산으로 바꾸므로 건너뛴다.
            print(f"  (가상에서는 {kind} 변경을 건너뜀: {value})", flush=True)
            continue
        chunks = split_points(points)
        for chunk in chunks:
            chunk_target = target
            if chunk is not chunks[-1]:
                chunk_target = robot.forward(chunk[-1])
            seconds = duration(before_flange, chunk_target, previous, chunk, line_speed(speed))
            spline(robot, chunk, chunk_target, seconds)
            previous = check_arrival(robot, chunk[-1])
            before_flange = chunk_target


def run_trial(node_name, moves, execute):
    """팀 로컬 가상 환경을 확인하고 경로를 검사한다. execute가 True일 때만 가상 로봇에서 한 번 재생한다."""
    check_local_environment()
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node(node_name, namespace="/dsr01/dsr_controller2")
    try:
        robot = SteadyVirtualPick(node)
        plan = build_plan(robot, moves)
        if execute:
            run_plan(robot, plan)
        else:
            print("가상 경로 검사 완료 · 이동 없음")
    finally:
        # PC 쪽 통신 자원만 정리한다. 로봇 정지 명령이 아니다.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
