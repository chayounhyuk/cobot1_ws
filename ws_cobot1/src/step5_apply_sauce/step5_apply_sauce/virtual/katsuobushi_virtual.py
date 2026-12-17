"""가상 M0609(teamsodvir)에서 가쓰오부시 통 접근·흔들기·반납·홈 복귀를 재생하는 부품.

manual_tests/virtual_trial.py와 virtual/step5_virtual.py가 불러 쓴다. 실물 전송은 금지한다.
실행은 virtual_trial로 한다. 단독 실행 trial/main은 정리하며 삭제했다.
"""
import math

from robot_common import checks, motion_settings as settings
from robot_common.geometry import samples, verify
from robot_common.poses import HOME
from robot_common.virtual import flange_target
from step5_apply_sauce.katsuobushi import points as katsuobushi

# 소스 후퇴 시 실측 J1~J6(도). 같은 팔 배치 선택과 역기구학 결과 대조에만 쓴다.
RETREAT_JOINTS = [-17.65, 57.62, 70.44, 77.61, 105.52, -34.63]
RETURN_RISE_MM = 100.0  # 반납 후 수평 후퇴점에서 Base +Z로 상승할 거리(mm)
JOINT_SPEED = 25.0  # 가상 초기 이동 속도(도/s)
JOINT_ACCEL = 30.0  # 가상 초기 이동 가속도(도/s²)
SPEED = [25.0, 10.0]  # 가상 직선 및 회전 속도(mm/s, 도/s)
ACCEL = [30.0, 15.0]  # 가상 직선 및 회전 가속도(mm/s², 도/s²)


def finger_angle(mm):
    """가상 gripper_virtual_node의 입력은 rad이다. 팀 RG2 드라이버의 폭 변환식을 적용한다."""
    # RG2 링크 길이와 간격(m), 영점 각도(rad)
    cosine = (mm / 2000 + 0.0144 - 0.108505 * math.cos(1.41371)) / 0.055
    angle = math.acos(cosine) - 0.76794
    if not -0.558505 <= angle <= 0.785398:
        raise ValueError("가상 RG2 관절 범위 초과")
    return str(angle)


def plan(robot):
    """가상 홈의 플랜지 관계로 네 목표를 변환하고 시작 팔 배치와 각 직선의 표본을 검사한다."""
    from dsr_msgs2 import srv
    robot.ready()
    home = robot.forward(HOME)
    start, aligned, grip = katsuobushi.approach_points()
    poses = [start, list(katsuobushi.AFTER_TILT_TCP), aligned, grip]
    goals = [flange_target(pose, home) for pose in poses]
    space = robot.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=RETREAT_JOINTS).sol_space
    if not 0 <= space <= 7:
        raise SystemExit("가상 팔 배치 오류")
    previous = RETREAT_JOINTS.copy()
    ends = []
    for i, goal in enumerate(goals):
        points = [goal] if i == 0 else samples(goals[i-1], goal)
        for point in points:
            result = robot.call(srv.Ikin, "motion/ikin", pos=point, sol_space=space, ref=0)
            angles = list(result.conv_posj)
            checks.check_values(angles)
            for axis in range(6):
                delta = math.remainder(angles[axis] - previous[axis], 360)
                if abs(delta) > settings.MAX_CHANGE:
                    raise SystemExit(f"목표 {i+1} J{axis+1} 급변 · 가상 이동 취소")
                angles[axis] = previous[axis] + delta
            checks.limits(angles)
            verify(robot.forward(angles), point)
            previous = angles
        ends.append(previous)
        print(f"목표 {i+1} 가상 TCP", poses[i])
    return goals, ends


def check_arrival(robot, expected):
    """다음 단계 전에 가상 모델의 정지 상태와 도착 관절각을 확인한다."""
    from dsr_msgs2 import srv
    robot.ready()
    joints = list(robot.call(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
    checks.limits(joints)
    if math.dist(joints, expected) > 1:
        raise SystemExit("가상 도착 관절각 불일치")
    return joints


def finish_plan(robot, grip, joints, aligned, cycles):
    """파지 위치부터 반납·후퇴까지 전체 가상 경로를 전송 전에 계산한다."""
    from dsr_msgs2 import srv
    from robot_common.poses import P_HOME
    from robot_common.geometry import rotation
    from step5_apply_sauce.sauce.config import TAUGHT_BOX

    home = robot.forward(HOME)
    offset = rotation(home).inv().apply([P_HOME[i] - home[i] for i in range(3)])
    space = robot.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=joints).sol_space
    if not 0 <= space <= 7:
        raise SystemExit("가상 파지 팔 배치 오류")
    moves = []

    def solve(point, previous):
        """현재 가상 팔 배치에서 연속 관절각과 플랜지 복원 오차를 확인한다."""
        reply = robot.call(srv.Ikin, "motion/ikin", pos=point, sol_space=space, ref=0)
        checks.check_values(reply.conv_posj)
        result = []
        for i, angle in enumerate(reply.conv_posj):
            delta = math.remainder(angle - previous[i], 360)
            if abs(delta) > settings.MAX_CHANGE:
                raise SystemExit(f"가상 이송 J{i+1} 급변")
            result.append(previous[i] + delta)
        checks.limits(result)
        if previous[2] * result[2] <= 0:
            raise SystemExit(f"J3 0도 통과 · {previous[2]:.2f}° → {result[2]:.2f}°")
        verify(robot.forward(result), point)
        return result

    def line(label, target):
        """현재 플랜지부터 목표까지 직선 표본과 자세를 검사한다."""
        nonlocal current, pose
        for point in samples(pose, target):
            current = solve(point, current)
        pose = target
        moves.append((label, "line", pose, current, None))

    def turn(delta):
        """J6만 지정 각도만큼 회전하고 회전 후 실제 가상 플랜지 자세를 구한다."""
        nonlocal current, pose
        target = current.copy()
        target[5] += delta
        checks.limits(target)
        current = target
        pose = robot.forward(current)
        checks.check_values(pose)
        moves.append((f"J6 {delta:+g}도", "joint", pose, current, None))

    def target_xyz(x, y, z, flange):
        """플랜지 방향을 유지하면서 목표 TCP 위치에 필요한 플랜지 위치를 구한다."""
        shift = rotation(flange).apply(offset)
        return [x - shift[0], y - shift[1], z - shift[2], *flange[3:]]

    current, pose = list(joints), list(grip)
    height = TAUGHT_BOX[2]  # 소스통과 같은 Base 절대 높이(mm)
    lifted = grip.copy()
    lifted[2] += height - katsuobushi.GRIP_TCP[2]
    line(f"수직 상승 · TCP Z {height:.2f} mm", lifted)
    (x, y), angle = katsuobushi.box_sequence(katsuobushi.J6_DIRECTION)
    line("박스 왼쪽 회전점", target_xyz(x, y, height, lifted))
    reference_j6 = current[5]
    turn(angle)
    spread_z = height - katsuobushi.DROP_MM
    # 회전 직후의 XY와 방향을 유지하고 Base Z만 낮춘다.
    down = list(pose)
    down[2] -= katsuobushi.DROP_MM
    line(f"도포 전 수직 하강 {katsuobushi.DROP_MM:g} mm", down)
    stroke = katsuobushi.spread_samples(cycles)

    def wrist_path(points):
        """박스 회전 전 J6를 공통 기준으로 각 경유점의 상대 회전량을 맞춘다."""
        nonlocal pose, current
        targets = []
        for _, y, dz, relative in points:
            # J6 회전으로 TCP 오프셋이 달라지므로 제어기 방향으로 위치를 재검사한다.
            point = target_xyz(x, y, spread_z + dz, pose)
            try:
                result = solve(point, current)
            except SystemExit as error:
                raise SystemExit(f"도포 경유점 X {x:.2f}, Y {y:.2f}, Z {spread_z + dz:.2f} mm · {error}") from error
            result[5] = reference_j6 + relative
            checks.limits(result)
            if abs(result[5] - current[5]) > settings.MAX_CHANGE:
                raise SystemExit("가상 흔들기 J6 급변")
            actual = robot.forward(result)
            checks.check_values(actual)
            tcp = rotation(actual).apply(offset) + actual[:3]
            if math.dist(tcp, [x, y, spread_z + dz]) > 1:
                raise SystemExit("가상 흔들기 TCP 위치 오차 1 mm 초과")
            current = result
            targets.append(current)
            pose = actual
        return targets

    # 진입 중에는 J6 시작각을 유지하고 도포 중에만 진행률에 따라 회전한다.
    entry = []
    count = max(2, math.ceil(abs(stroke[0][1] - y) / settings.STEP))
    for i in range(1, count + 1):
        ratio = i / count
        entry.append((ratio, y + (stroke[0][1] - y) * ratio, 0.0, angle))
    approach = wrist_path(entry)
    moves.append(("도포 시작점 진입 · J6 유지", "entry", pose, current, approach))
    targets = wrist_path(stroke[1:])
    turns = [sample[3] for sample in stroke]
    print(f"도포 계획 · 회전 전 J6 {reference_j6:.2f}도 · 상대각 "
          f"{turns[0]:+g} → {turns[len(turns)//2]:+g} → {turns[-1]:+g}도 · Z {cycles}회 왕복")
    moves.append((f"가상 도포 · -Y {stroke[0][1]-stroke[-1][1]:g} mm · Z ±10 mm · {cycles}회", "spline", pose, current, targets))
    # 도포 끝의 TCP 위치를 유지하고 파지할 때의 방향으로 되돌린다.
    tcp = rotation(pose).apply(offset) + pose[:3]
    upright = target_xyz(*tcp, lifted)
    line("도포 끝점에서 바로 통 세우기 · 파지 자세 복원", upright)
    print(f"복귀 계획 · 도포 높이에서 통 세우기 · J3 {current[2]:.2f}도")
    line("반납점 상공", lifted)
    line("수직 하강 후 반납", grip)
    moves.append(("그리퍼 개방", "open", pose, current, None))
    line("수평 대각선 후퇴", aligned)
    raised = aligned.copy()
    raised[2] += RETURN_RISE_MM
    line(f"후퇴 후 Base Z {RETURN_RISE_MM:g} mm 상승", raised)
    # 관절 이동으로 복귀할 때 예상 관절 경로가 제한과 손목 특이점에 닿는지 검사한다.
    count = math.ceil(max(abs(a-b) for a, b in zip(current, HOME)) / settings.ANGLE_STEP)
    for i in range(1, count + 1):
        checks.limits([a + (b-a)*i/count for a, b in zip(current, HOME)])
    moves.append(("홈 관절 자세 복귀", "joint", home, list(HOME), None))
    return moves


def finish(robot, moves, opened, fast=False):
    """검사한 가상 경로만 실행하며 도착 오차 또는 서비스 실패 시 중단한다."""
    from dsr_msgs2 import srv
    from std_msgs.msg import Float64MultiArray
    # 첫 손목 회전 직전과 도포 직전·직후에 가상 제어기에서 읽은 관절각을 비교한다.
    previous = None
    reference_j6 = None
    for label, kind, target, joints, points in moves:
        robot.ready()
        print(label, flush=True)
        if kind == "open":
            robot.grip(opened)
        elif kind == "line":
            robot.line("가상 직선 이동", target, SPEED, ACCEL)
        elif kind == "joint":
            if reference_j6 is None:
                reference_j6 = previous[5]
            robot.call(srv.MoveJoint, "motion/move_joint", pos=joints, vel=JOINT_SPEED,
                       acc=JOINT_ACCEL, mode=0, sync_type=0)
            robot.arrived(target)
        elif kind in ("entry", "spline"):
            start = previous[5] - reference_j6
            if kind == "spline":
                print(f"가상 도포 시작 · J6 누적 {start:+.2f}도")
            if kind == "spline" and abs(start - katsuobushi.J6_DIRECTION * katsuobushi.J6_TURN_DEG) > 1:
                raise SystemExit("도포 시작 J6 상대각 불일치")
            speed, accel = JOINT_SPEED, JOINT_ACCEL
            if kind == "spline":
                speed, accel = katsuobushi.shake_limits(fast)
            robot.call(srv.MoveSplineJoint, "motion/move_spline_joint",
                       pos=[Float64MultiArray(data=q) for q in points], pos_cnt=len(points),
                       vel=[speed]*6, acc=[accel]*6, time=0.0, mode=0, sync_type=0)
            robot.arrived(target)
        else:
            raise ValueError("가상 이동 종류 오류")
        previous = check_arrival(robot, joints)
        if kind == "joint" and list(joints) != list(HOME):
            if abs(previous[5] - reference_j6 - katsuobushi.J6_DIRECTION * katsuobushi.J6_TURN_DEG) > 1:
                raise SystemExit("하강 전 J6 상대각 불일치")
        if kind == "spline":
            end = previous[5] - reference_j6
            print(f"가상 도포 종료 · J6 누적 {end:+.2f}도")
            if abs(end - katsuobushi.J6_DIRECTION * katsuobushi.J6_END_DEG) > 1:
                raise SystemExit("도포 종료 J6 상대각 불일치")
    print("가상 도포·반납·후퇴·상승 및 홈 복귀 완료", previous)
