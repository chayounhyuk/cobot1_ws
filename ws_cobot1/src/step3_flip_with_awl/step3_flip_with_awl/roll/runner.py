"""칸별 굴리기(뒤집기) 경로 검사와 미리보기. 이 모듈은 이동 명령을 전송하지 않는다.

칸 하나: 경유 자세 → 칸 위 접근(관절 이동) → 접촉점 하강 → 삽입 → 상승 → J6 회전
→ 찌른 높이까지 하강(힘이 안전값을 넘으면 정지) → 송곳 축 후퇴 → 상승 → 경유 자세.

python3 -m step3_flip_with_awl.roll                    오프라인 DRL 미리보기 (연결 없음)
python3 -m step3_flip_with_awl.roll --check [--cells …] 현재 TCP 와 경로를 조회만 한다.
"""
import argparse
import math
from collections import namedtuple

from ..common.checks import check_environment, check_values, limits, snapshot
from ..common.settings import MAX_CHANGE
from ..pick.runner import PickRobot
from ..common.geometry import verify
from . import config as c
from .drl import build
from .path import approach_stages, exit_stages, line_samples, stop_heights

Checked = namedtuple("Checked", "plan space approach_j mid_pose")


def check_turn(robot, lifted, lift_pose):
    """상승 직후 J1~J5를 고정하고 J6을 누적 회전해 한계와 송곳 끝 자세를 검증한다."""
    joints = list(lifted)
    for step in range(1, c.TURN_SAMPLES + 1):
        delta = c.TURN * step / c.TURN_SAMPLES
        joints[5] = lifted[5] + delta
        limits(joints)
        expected = list(lift_pose)
        expected[5] += delta
        result = robot.call(robot.srv.Fkin, "motion/fkin", pos=joints.copy(), ref=0)
        verify(list(result.conv_posx), expected)
    return joints


def tip_pose(robot, joints):
    """관절각의 송곳 끝 Base 좌표를 제어기 정기구학으로 구한다."""
    return list(robot.call(robot.srv.Fkin, "motion/fkin", pos=list(joints), ref=0).conv_posx)


def check_transit(robot, start, goal, stage):
    """관절 보간 이동 중 관절 한계와 송곳 끝 최저 높이를 표본으로 검사한다."""
    limits(goal)
    if max(abs(a - b) for a, b in zip(start, goal)) < 0.2:
        return
    lowest = math.inf
    for index in range(1, c.TRANSIT_SAMPLES + 1):
        ratio = index / c.TRANSIT_SAMPLES
        joints = [a + (b - a) * ratio for a, b in zip(start, goal)]
        limits(joints)
        lowest = min(lowest, tip_pose(robot, joints)[2])
    if lowest < c.TRANSIT_MIN_Z:
        raise SystemExit(f"{stage} 중 송곳 끝이 Z {lowest:.1f} mm 까지 내려갑니다 (하한 {c.TRANSIT_MIN_Z:g}).")


def ikin(robot, pose, space):
    """역기구학 해(도). 해가 없으면 SystemExit."""
    angles = list(robot.call(robot.srv.Ikin, "motion/ikin", pos=list(pose), sol_space=space, ref=0).conv_posj)
    check_values(angles)
    return angles


def choose_space(robot, p):
    """접촉점의 8가지 팔 자세 해 중 기록한 관절각(ref_j)과 가장 가까운 것을 고른다."""
    best = None
    for space in range(8):
        try:
            # ref_j 는 기록한 자세의 관절각이므로 기록 자세로 비교한다(찌르는 각도를 바꿔도 같은 팔 자세 해).
            angles = ikin(robot, p.recorded, space)
        except SystemExit:
            continue
        diff = max(abs(math.remainder(a - r, 360)) for a, r in zip(angles, p.ref_j))
        if best is None or diff < best[0]:
            best = (diff, space)
    if best is None or best[0] > c.REF_J_TOL:
        raise SystemExit(f"{p.name}: 기록한 관절각과 맞는 팔 자세 해가 없습니다. 좌표를 다시 확인하세요.")
    return best[1]


def choose_j6(approach_j6, ref_j6):
    """J6 은 송곳과 동축이라 360도 차이 나는 값은 같은 자세다. 칸 하나 동안 |J6| 최댓값이 가장 작은 표현을 고른다.

    접근 → 접촉점(≈ ref_j6) → J6 +TURN 회전 후까지를 본다. |J6| 이 작을수록 그리퍼 케이블이 덜 꼬이고
    경유 자세(J6 −10도)와의 회전량도 줄어든다.
    """
    base = math.remainder(approach_j6, 360)
    descent = math.remainder(ref_j6 - approach_j6, 360)  # 하강 중 J6 변화량
    best = None
    for shift in (-360, 0, 360):
        start = base + shift
        values = (start, start + descent, start + descent + c.TURN)
        worst = max(abs(v) for v in values)
        if best is None or worst < best[0]:
            best = (worst, start)
    return best[1]


def follow(robot, space, current, before, goal, stage):
    """직선 구간 표본마다 역기구학 해의 연속성(관절 급변)과 정기구학 복원 오차를 검사한다."""
    current = list(current)
    for pose in line_samples(before, goal):
        angles = ikin(robot, pose, space)
        for i in range(6):
            # 179도에서 -179도로 넘어가는 경우 실제 변화량은 2도다.
            delta = math.remainder(angles[i] - current[i], 360)
            if abs(delta) > MAX_CHANGE:
                raise SystemExit(f"{stage} 중 J{i+1} 급변")
            current[i] += delta
        limits(current)
        verify(tip_pose(robot, current), pose)
    return current


def preflight(robot, joints, name):
    """현재 관절각에서 칸 하나를 끝내고 경유 자세로 돌아올 때까지 검사한다. 충돌 검사는 제외한다."""
    p = c.plan(name)
    limits(joints)
    check_transit(robot, joints, c.MID_J, f"{name} 경유 자세 이동")
    space = choose_space(robot, p)
    approach = ikin(robot, p.above, space)
    approach[5] = choose_j6(approach[5], p.ref_j[5])
    check_transit(robot, c.MID_J, approach, f"{name} 접근 이동")
    verify(tip_pose(robot, approach), p.above)
    current = approach
    worst = None
    for stage, before, goal in approach_stages(p):
        current = follow(robot, space, current, before, goal, f"{name} {stage}")
        if worst is None:  # 접촉점 도착 관절각을 기록한 값과 비교한다 (각도를 바꾸면 차이가 커진다).
            worst = max(abs(math.remainder(a - r, 360)) for a, r in zip(current, p.ref_j))
    turned = check_turn(robot, current, p.lift)
    for stop_z in stop_heights(p):
        end = turned
        for stage, before, goal in exit_stages(p, stop_z):
            end = follow(robot, space, end, before, goal, f"{name} {stage}")
        check_transit(robot, end, c.MID_J, f"{name} 경유 자세 복귀")
    print(f"{name}: 팔 자세 해 {space}, 접근 관절각 {[round(a, 2) for a in approach]}, "
          f"접촉점에서 기록 관절각과 최대 차이 {worst:.1f}도")
    return Checked(p, space, approach, tip_pose(robot, c.MID_J))


def prepare_tcp(robot, auto_tcp):
    """Skewer이면 설정을 유지한다. 다른 TCP는 실행 시에만 수동에서 변경하고 확인 후 자동으로 전환한다."""
    active = robot.call(robot.srv.GetCurrentTcp, "tcp/get_current_tcp").info
    print(f"현재 TCP {active!r} · 필요한 TCP {c.TCP!r}")
    if active == c.TCP:
        return
    if not auto_tcp:
        raise SystemExit("--check는 TCP를 변경하지 않습니다. 현재 TCP로는 굴리기 경로를 검사할 수 없습니다.")
    system = robot.call(robot.srv.GetRobotSystem, "system/get_robot_system")
    if system.robot_system != 0:
        raise SystemExit("실물 제어기 미확인. TCP 전환을 취소합니다.")
    robot.check_idle()
    mode = robot.get_mode()
    if mode not in (0, 1):
        raise SystemExit(f"운전 모드 {mode}에서는 TCP 전환과 굴리기를 취소합니다.")
    try:
        if mode == 1:
            print("TCP 설정을 위해 수동 모드로 전환합니다.")
            robot.set_mode(0)
        robot.check_idle()
        if robot.get_mode() != 0:
            raise SystemExit("수동 모드 미확인")
        print(f"등록된 {c.TCP} TCP로 전환합니다.")
        robot.call(robot.srv.SetCurrentTcp, "tcp/set_current_tcp", name=c.TCP)
        if robot.call(robot.srv.GetCurrentTcp, "tcp/get_current_tcp").info != c.TCP:
            raise SystemExit("활성 TCP 불일치")
        robot.check_idle()
        if robot.get_mode() != 0:
            raise SystemExit("TCP 설정 중 운전 모드 변경")
        print(f"{c.TCP} 확인. 자동 모드로 전환합니다.")
        robot.set_mode(1)
    except SystemExit as error:
        raise SystemExit(
            f"{c.TCP} 전환 미확인. {error} 이동하지 않습니다. "
            "펜던트에서 활성 TCP와 운전 모드를 확인하세요."
        ) from error


def describe():
    """칸 하나의 동작을 사람이 읽을 수 있게 출력한다."""
    angle = "기록 자세"
    print(f"경유 관절각 {list(c.MID_J)} → 칸 위 Z {c.SAFE_Z:g} mm 접근(관절 이동) → 접촉점 하강 ({angle}) "
          f"→ 송곳 +Z {c.INSERT_MM:g} mm 삽입 → −Z {c.BACK_MM:g} mm → Z +{c.LIFT:g} mm → J6 {c.TURN:+g}도")
    print(f"→ 찌른 높이 +{c.FORCE_START_ABOVE:g} mm 까지 하강 → 찌른 높이{f' −{c.MAX_DROP:g} mm' if c.MAX_DROP else ''} 까지 "
          f"{c.CONTACT_V} mm/s 보호 하강 (|ΔFz| ≥ {c.CONTACT_FORCE:g} N 이면 안전 정지) → 송곳 −Z {c.RETRACT_MM:g} mm 후퇴 "
          f"→ Z {c.SAFE_Z:g} mm → 경유 관절각")


def check(robot, cells, *, auto_tcp=False):
    """TCP 를 준비하고 현재 자세부터 칸들을 차례로 검사한다. 칸마다 검사 결과를 반환한다."""
    prepare_tcp(robot, auto_tcp)
    joints, _ = snapshot(robot)
    describe()
    results = []
    for name in cells:
        checked = preflight(robot, joints, name)
        print(build(checked.plan, checked.approach_j))
        results.append(checked)
        joints = list(c.MID_J)  # 각 칸은 경유 자세에서 끝난다.
    print("굴리기 경로 표본 검사 통과. 장애물 간섭은 별도 확인이 필요합니다.")
    return results


def connect(action):
    """팀 환경에서 Skewer 검사용 연결을 만들고 요청한 절차가 끝나면 정리한다."""
    import rclpy
    check_environment()
    rclpy.init(args=[])
    node = rclpy.create_node("roll_horizontal", namespace="/dsr01/dsr_controller2")
    try:
        robot = PickRobot(node, c.TCP)
        robot.warm_up()
        robot.set_operation_speed()
        action(robot)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def add_cells_option(parser):
    parser.add_argument("--cells", nargs="+", choices=list(c.CELLS), default=list(c.ORDER),
                        metavar="CELL", help=f"실행할 칸과 순서 (기본 {' '.join(c.ORDER)})")


def main():
    """인자가 없으면 오프라인 출력, --check는 읽기 전용 검사만 수행한다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true")
    add_cells_option(parser)
    args = parser.parse_args()
    if args.check:
        connect(lambda robot: check(robot, args.cells))
    else:
        print("오프라인 예시 (로봇 연결 없음) · Base / Skewer")
        describe()
        for name in args.cells:
            print(f"\n# --- {name} ---")
            print(build(c.plan(name)))


if __name__ == "__main__":
    main()
