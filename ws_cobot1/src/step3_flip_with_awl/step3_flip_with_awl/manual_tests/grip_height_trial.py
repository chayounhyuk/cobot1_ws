"""송곳 그립 높이 시험 (2026-12-16 송곳 교체 후 P_GRIP 확인용). TCP GripperDA_v1, 그리퍼 Modbus.

홈 → (PC) 45 mm 열기 + 힘 40 N → 송곳 위(홈 높이)로 이동 후 멈춤
→ [Enter] 수직 하강해 P_GRIP 에서 24 mm 로 닫기
→ [Enter] 잡은 채 홈 높이까지 수직 상승 / [q] 그 자리에서 끝 (잡은 채로)

    ros2 run step3_flip_with_awl grip_height_test            (가장 느린 속도 1배)
    ros2 run step3_flip_with_awl grip_height_test --speed 3
    python3 -m step3_flip_with_awl.manual_tests.grip_height_trial --preview   (연결 없이 DRL 출력)

Ctrl+C 는 로봇을 멈추지 않는다. 멈출 때는 펜던트 / 비상정지.
TCP·Tool 은 GripperDA_v1 / Tool Weight 로 맞추고 끝나도 바꾸지 않는다 (Skewer 전환 없음).
"""
import argparse

from ..pick import config as pick, drl
from ..pick.config import P_GRIP, P_HOME, SPEEDS, TCP_NAME, TOOL_NAME, target_pose

ABOVE = [P_GRIP[0], P_GRIP[1], P_HOME[2], *P_GRIP[3:]]   # 송곳 위 (홈 높이), approach 가 가는 곳


def programs(scale):
    """단계별 DRL: 홈, 송곳 위 접근, 수직 하강, 홈 높이까지 상승."""
    home, xy, align, vertical = SPEEDS[scale]
    return {
        "home": drl.go_home(home, pick.DEFAULT_CLEARANCE) + drl.home_check_log(),
        "approach": drl.read_pose() + drl.approach(xy, align),
        "descend": drl.descend(vertical),
        "lift": drl.lift_from_grip(vertical, None),
    }


def ask(prompt):
    """Enter 면 True, q 면 False. 다른 입력은 다시 묻는다."""
    while True:
        key = input(prompt).strip().lower()
        if key == "":
            return True
        if key == "q":
            return False


def run_drl(robot, code):
    """정지·자동 모드·TCP 를 확인하고 DRL 하나를 보내 끝날 때까지 기다린다. (관절각, 좌표) 반환."""
    robot.check_controller()
    robot.start(code)
    return robot.wait_stopped(None)


def trial(robot, scale):
    from ..pick.runner import at_pose, close_gripper, open_gripper, read_pose, same_joints
    from ..pick.config import HOME

    code = programs(scale)
    system = robot.call(robot.srv.GetRobotSystem, "system/get_robot_system")
    if system.robot_system != 0:
        raise SystemExit("실물 제어기 미확인. 취소합니다.")
    robot.check_idle()
    if robot.get_mode() != 1:
        raise SystemExit("자동 모드가 아니므로 취소합니다. 펜던트에서 자동 모드로 바꾸세요.")
    robot.prepare_tcp()                      # GripperDA_v1 + Tool Weight (다르면 수동 → 설정 → 자동)
    robot.confirm_execution(target_pose(0), require_go=False)   # 시작 자세 검사 (거치대 근처 잘못된 자세면 취소)

    joints, pose = read_pose(robot.call)
    if same_joints(joints, HOME) and at_pose(pose, P_HOME):
        print("이미 홈. 홈 복귀는 건너뜁니다.")
    else:
        print("홈으로 이동합니다.")
        joints, pose = run_drl(robot, code["home"])
        if not (same_joints(joints, HOME) and at_pose(pose, P_HOME)):
            raise SystemExit("홈 도착 미확인. 그리퍼를 열지 않고 중단합니다.")

    open_gripper(robot)                      # 45 mm + 힘 40 N
    print(f"송곳 위로 이동합니다 {[round(v, 2) for v in ABOVE]}")
    _, pose = run_drl(robot, code["approach"])
    if not at_pose(pose, ABOVE):
        raise SystemExit("송곳 위 도착 미확인. 중단합니다.")

    print(f"\n지금 송곳 위 {P_HOME[2]:g} mm 높이입니다. 손가락 두 개가 송곳 양옆에 오는지 보세요.")
    print(f"Enter 를 누르면 Z {P_GRIP[2]:g} 까지 수직으로 내려가 잡습니다.")
    if not ask("  Enter=내려가서 잡기 / q=취소 > "):
        print("취소. 로봇은 송곳 위에 그대로 있습니다.")
        return
    _, pose = run_drl(robot, code["descend"])
    if not at_pose(pose, P_GRIP):
        raise SystemExit("파지점 도착 미확인. 그리퍼를 닫지 않고 중단합니다.")
    close_gripper(robot)                     # 24 mm, 1초 대기

    print("\n잡았습니다. 송곳이 손가락 가운데에 잡혔는지 보세요.")
    if not ask(f"  Enter=잡은 채 Z {P_HOME[2]:g} 까지 수직 상승 / q=그 자리에서 끝 > "):
        print("종료. 송곳을 잡은 채 파지점에 있습니다.")
        return
    _, pose = run_drl(robot, code["lift"])
    if not at_pose(pose, target_pose(None)):
        raise SystemExit("상승 도착 미확인. 펜던트에서 위치를 확인하세요.")
    print("상승 완료. 송곳을 잡은 채 멈춥니다 (TCP 는 GripperDA_v1 그대로).")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--speed", type=float, choices=list(SPEEDS), default=1,
                        help="속도 배율 (기본 1 = 가장 느림)")
    parser.add_argument("--preview", action="store_true", help="로봇 연결 없이 DRL 만 출력")
    args = parser.parse_args()
    if args.preview:
        for name, code in programs(args.speed).items():
            print(f"# --- {name} ---\n{code}")
        return

    import rclpy
    from ..common.checks import check_environment
    from ..pick.runner import PickRobot
    check_environment()
    rclpy.init(args=[])
    node = rclpy.create_node("grip_height_trial", namespace="/dsr01/dsr_controller2")
    try:
        trial(PickRobot(node, TCP_NAME, TOOL_NAME), args.speed)
    except (KeyboardInterrupt, EOFError):
        print("\n입력 중단. 로봇은 마지막 명령 위치에 있습니다.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
