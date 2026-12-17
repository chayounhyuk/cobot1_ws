"""Step 5 통합 가상 시험. 실물용 소스 경로를 가상 M0609에서 재생하고 가쓰오부시까지 연결한다.

목적: 실물 실행(no_grip_trial)과 같은 소스 경로(new_box_preview.active_plan)를 가상 로봇에서
      확인한다. 옛 step5_apply_sauce의 step5_cycle_trial을 복사했고 import 경로만 바꿨다.
실행 환경: 도메인 30. 빈 가상 장면에서 터미널 1은 teamsodvir, 터미널 2는 teamsod.
실행 방법 (터미널 2):
    cd ~/team_project/ws_cobot1
    python3 -m step5_apply_sauce.manual_tests.virtual_trial --full         # 경로 검사만, 이동 없음
    python3 -m step5_apply_sauce.manual_tests.virtual_trial --full --run   # 가상 재생 1회
기대 결과: 가상 홈 정렬 → 소스 도포·반납·후퇴 → (--full) 가쓰오부시 도포·반납 → 홈.
주의: 실물 전송은 금지한다. 가상 그리퍼에는 상태 서비스가 없어 실물의 그리퍼 판정
      (NoGripHand)과 소스 반납 후 연결 판단(handoff)은 이 시험에서 확인하지 않는다.
"""
import argparse
import math

from robot_common import checks
from robot_common.geometry import verify
from step5_apply_sauce.virtual import katsuobushi_virtual as flakes
from step5_apply_sauce.sauce import box_140_config, real_config
from step5_apply_sauce.virtual.step5_plan import Plan, upright_path
from step5_apply_sauce.virtual import step5_virtual as virtual


def next_process(robot, last):
    """소스 후퇴점과 가쓰오부시 시작점의 플랜지 및 관절각을 대조한다."""
    if last.width_before != real_config.SERVICE_OPEN_MM:
        raise SystemExit("소스 반납 후 그리퍼 개방 계획 미확인")
    goals, ends = flakes.plan(robot)
    verify(last.flange, goals[0])
    if math.dist(last.joints, ends[0]) > 1:
        raise SystemExit("소스 후퇴점과 가쓰오부시 시작 관절각 불일치")
    moves = flakes.finish_plan(robot, goals[-1], ends[-1], goals[-2], flakes.katsuobushi.PREVIEW_CYCLES)
    upright_path(robot, moves)
    return goals, ends, moves


def continue_flakes(robot, plan):
    """후퇴점 정렬을 다시 실행하지 않고 가상 도착 확인 후 통에 접근한다."""
    goals, ends, moves = plan
    robot.arrived(goals[0])
    flakes.check_arrival(robot, ends[0])
    opened = flakes.finger_angle(real_config.SERVICE_OPEN_MM)
    # 소스 반납에서 이미 개방했다. 가상 명령 성공과 후퇴점 도착 후에만 이어간다.
    for target, expected in zip(goals[1:], ends[1:], strict=True):
        robot.line("가쓰오부시 접근", target, flakes.SPEED, flakes.ACCEL)
        flakes.check_arrival(robot, expected)
    robot.grip(flakes.finger_angle(real_config.profile("hold")))
    flakes.finish(robot, moves, opened)


def play(robot, moves):
    """가상 홈에서 시작해 실물용 TCP 목표를 순서대로 재생하고 각 도착을 확인한다."""
    previous, before = virtual.start_home(robot)
    for move in moves:
        if move.width_before is not None:
            robot.grip(flakes.finger_angle(move.width_before))
        flakes.check_arrival(robot, previous)
        print(move.label, flush=True)
        seconds = virtual.duration(before, move.flange, previous, move.points, box_140_config.LINE_V)
        virtual.spline(robot, move.points, move.flange, seconds)
        actual = flakes.check_arrival(robot, move.joints)
        if move.turn:
            print(f"가상 J6 변화 {actual[5]-previous[5]:+.2f}도")
        if move.width_after is not None:
            robot.grip(flakes.finger_angle(move.width_after))
        previous = actual
        before = move.flange
    print("가상 소스 반납·개방·후퇴 완료")


def trial(robot, execute, full):
    """가상 환경과 전체 경로를 먼저 확인하고 명시적 재생 요청만 처리한다."""
    checks.check_local_environment()
    planner = Plan(robot)
    moves = planner.prepare()
    if full:
        following = next_process(robot, moves[-1])
    if not execute:
        print("경로 검사 완료 · 이동 없음")
        return
    confirmed = planner.prepare()
    if confirmed is not moves:
        raise SystemExit("준비 이후 경로 변경 · 가상 실행 취소")
    play(robot, confirmed)
    if full:
        continue_flakes(robot, following)


def main():
    """팀 로컬 ROS 환경에서만 가상 경로를 검사하거나 재생한다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--run", action="store_true", help="가상 재생 1회")
    parser.add_argument("--full", action="store_true", help="가쓰오부시까지 자동 연결")
    args = parser.parse_args()
    checks.check_local_environment()
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node("step5_cycle_trial", namespace="/dsr01/dsr_controller2")
    try:
        trial(virtual.VirtualCycle(node), args.run, args.full)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
