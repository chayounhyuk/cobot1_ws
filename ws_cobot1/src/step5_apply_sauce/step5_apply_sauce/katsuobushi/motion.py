"""가쓰오부시 실물 TCP 경로의 기구학 계산. 명령을 전송하지 않는다."""
import math

from robot_common import checks, motion_settings as settings
from robot_common.geometry import samples, verify
from robot_common.poses import HOME
from . import points as katsuobushi

RETURN_RISE_MM = 100.0  # 반납 후 수평 후퇴점에서 Base +Z로 상승할 거리(mm)


def finish_plan(robot, grip, joints, aligned, cycles):
    """파지 위치부터 반납·후퇴까지 전체 경로를 전송 전에 계산한다."""
    from dsr_msgs2 import srv
    from robot_common.poses import P_HOME
    from ..sauce.config import TAUGHT_BOX

    home = robot.forward(HOME)
    verify(home, P_HOME)
    space = robot.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=joints).sol_space
    if not 0 <= space <= 7:
        raise SystemExit("파지 팔 배치 오류")
    moves = []

    def solve(point, previous):
        """현재 팔 배치에서 연속 관절각과 기준점 복원 오차를 확인한다."""
        reply = robot.call(srv.Ikin, "motion/ikin", pos=point, sol_space=space, ref=0)
        checks.check_values(reply.conv_posj)
        result = []
        for i, angle in enumerate(reply.conv_posj):
            delta = math.remainder(angle - previous[i], 360)
            if abs(delta) > settings.MAX_CHANGE:
                raise SystemExit(
                    f"이송 J{i+1} 급변 · {previous[i]:.2f}° → {previous[i]+delta:.2f}° "
                    f"(변화 {delta:+.2f}°, 허용 {settings.MAX_CHANGE:g}°)"
                )
            result.append(previous[i] + delta)
        checks.limits(result)
        if previous[2] * result[2] <= 0:
            raise SystemExit(f"J3 0도 통과 · {previous[2]:.2f}° → {result[2]:.2f}°")
        verify(robot.forward(result), point)
        return result

    def line(label, target):
        """현재 기준점부터 목표까지 직선 표본과 자세를 검사한다."""
        nonlocal current, pose
        for index, point in enumerate(samples(pose, target), 1):
            try:
                current = solve(point, current)
            except SystemExit as error:
                xyz = ", ".join(f"{v:.2f}" for v in point[:3])
                raise SystemExit(f"{label} · 표본 {index} · Base XYZ [{xyz}] mm · {error}") from error
        pose = target
        moves.append((label, "line", pose, current, None))

    def turn(delta):
        """J6만 지정 각도만큼 회전하고 회전 후 제어기 자세를 구한다."""
        nonlocal current, pose
        target = current.copy()
        target[5] += delta
        checks.limits(target)
        current = target
        pose = robot.forward(current)
        checks.check_values(pose)
        moves.append((f"J6 {delta:+g}도", "joint", pose, current, "flip"))  # flip: 뒤집기 속도 (real.drl)

    current, pose = list(joints), list(grip)
    height = TAUGHT_BOX[2]  # 소스통과 같은 Base 절대 높이(mm)
    lifted = grip.copy()
    lifted[2] += height - katsuobushi.GRIP_TCP[2]
    line(f"수직 상승 · TCP Z {height:.2f} mm", lifted)
    (x, y), angle = katsuobushi.box_sequence(katsuobushi.J6_DIRECTION)
    line("박스 왼쪽 회전점", [x, y, height, *lifted[3:]])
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
            point = [x, y, spread_z + dz, *pose[3:]]
            try:
                result = solve(point, current)
            except SystemExit as error:
                raise SystemExit(f"도포 경유점 X {x:.2f}, Y {y:.2f}, Z {spread_z + dz:.2f} mm · {error}") from error
            result[5] = reference_j6 + relative
            checks.limits(result)
            if abs(result[5] - current[5]) > settings.MAX_CHANGE:
                raise SystemExit("흔들기 J6 급변")
            actual = robot.forward(result)
            checks.check_values(actual)
            if math.dist(actual[:3], [x, y, spread_z + dz]) > 1:
                raise SystemExit("흔들기 TCP 위치 오차 1 mm 초과")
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
    moves.append((f"도포 · -Y {stroke[0][1]-stroke[-1][1]:g} mm · Z ±10 mm · {cycles}회", "spline", pose, current, targets))
    # 도포 끝의 TCP 위치를 유지하고 파지할 때의 방향으로 되돌린다.
    upright = [*pose[:3], *lifted[3:]]
    line("도포 끝점에서 바로 통 세우기 · 파지 자세 복원", upright)
    # 2026-12-18 cha: 통 세우기(되돌리기)는 TCP 위치를 유지하며 자세만 돌리는 직선 이동이라 회전 속도가 정렬용 3 도/s 였다.
    # 뒤집기와 같은 속도로 돌도록 "flip" 표시 (real.drl 이 FLIP_V / FLIP_A 회전 속도를 쓴다).
    moves[-1] = (*moves[-1][:4], "flip")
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
