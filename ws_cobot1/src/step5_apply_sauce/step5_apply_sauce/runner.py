"""Step 5 실물 실행 파일(manual_tests/no_grip_trial.py)이 쓰는 명령행 처리와 ROS 노드 시작·종료.

옵션이 없으면 경로만 출력하고, --check는 상태와 경로 조회, --run은 실물 1회 실행이다.
실제 공정 순서는 execution.cycle()이 맡는다. 이 파일을 불러오는 것만으로 로봇은 움직이지 않는다.
"""
import argparse
import time

from .katsuobushi import real as flakes
from .sauce import config, cycle_motion, new_box_preview
from . import execution


def main(hand_class, description, replan_after_home):
    """명령행 옵션을 읽어 오프라인 출력, 조회(--check), 실물 실행(--run) 중 하나를 수행한다.

    hand_class: 그리퍼 판정 클래스(grip_hands 안의 클래스).
    description: --help에 보일 설명문. 보통 실행 파일의 __doc__을 넘긴다.
    replan_after_home: 홈 복귀 뒤 전체 경로를 다시 계산할지 여부. 의미는 execution.cycle()과 같다.
    옵션이 없으면 로봇에 연결하지 않고 경로 목표만 출력한다.
    """
    parser = argparse.ArgumentParser(description=description, allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="경로와 상태만 조회")
    mode.add_argument("--run", action="store_true", help="실물 연속 실행 1회")
    parser.add_argument("--change-tcp", action="store_true", help="실행 전 등록된 그리퍼 TCP 선택 허용")
    # 2026-12-16 (cha): 시나리오 연속 실행용. 앞 단계가 남긴 전체 속도·RG2 힘을 따라가지 않게 시작 전에 다시 정한다.
    parser.add_argument("--speed", type=int, metavar="%", help="--run 시작 전 로봇 전체 속도(1~100%%)를 정함")
    parser.add_argument("--force", type=float, metavar="N", help="--run 시작 전 RG2 힘을 정함 (2.5 N 단위, 열린 빈 그리퍼에서)")
    args = parser.parse_args()
    if args.change_tcp and not args.run:
        parser.error("--change-tcp는 --run에서만 사용합니다.")
    if (args.speed is not None or args.force is not None) and not args.run:
        parser.error("--speed, --force는 --run에서만 사용합니다.")
    if args.speed is not None and not 1 <= args.speed <= 100:
        parser.error("--speed는 1~100")
    if args.force is not None and (not 0 < args.force <= 40 or args.force / 2.5 != round(args.force / 2.5)):
        parser.error("--force는 2.5 N 단위 2.5~40")
    if not args.run and not args.check:
        start, phases = new_box_preview.active_plan()
        cycle_motion.validate(start, phases, False)
        print("첫 접근 목표", start)
        print("오프라인 · 소스 후퇴 목표", phases[-1][2][-1])
        print("가쓰오부시 시작 목표", flakes.k.approach_points()[0])
        return

    flakes.environment()
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node("step5_real_trial", namespace="/dsr01/dsr_controller2")
    try:
        robot = flakes.Robot(node, config.GRIP_TCP)
        # 2026-12-18 cha: 경로 검사의 기구학 답을 저장해 두고 다음 실행에서 다시 쓴다 (kinematics_cache.py)
        from .kinematics_cache import KinematicsCache
        robot.kin_cache = KinematicsCache()
        if args.run and (args.speed is not None or args.force is not None):
            prepare(robot, args.speed, args.force)
        execution.cycle(robot, args.run, args.change_tcp, hand_class, replan_after_home)
    except (SystemExit, Exception, KeyboardInterrupt):
        if args.run:
            print("중단 · 전송한 동작이 계속될 수 있습니다. 자동 재전송 및 홈 복귀 없음")
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def prepare(robot, speed, force):
    """연속 실행에서 로봇 전체 속도와 RG2 힘만 다시 정한다. 팔은 움직이지 않는다 (2026-12-16 cha).

    step5 는 전체 속도를 정하지 않고(앞 프로그램 값이 제어기에 남음) RG2 힘은 드라이버에 남은 40 N 을 전제로 한다.
    힘 명령('d'/'i')은 드라이버의 현재 목표 폭으로 다시 움직이므로 열린 빈 그리퍼에서만 쓴다.
    'd' 16번이면 0 N, 거기서 'i' 를 force/2.5 번 보내 맞춘다.
    """
    from onrobot_rg_msgs.srv import SetCommand
    from .sauce import progressive_width
    pairs = [(SetCommand, progressive_width.SERVICE)]
    if speed is not None:
        pairs.append((robot.srv.ChangeOperationSpeed, "motion/change_operation_speed"))
    for kind, path in pairs:
        if path not in robot.clients:
            robot.clients[path] = robot.node.create_client(kind, path)
        if not robot.clients[path].wait_for_service(timeout_sec=10.0):
            raise SystemExit(f"{path} 서비스 없음")
    time.sleep(1.0)  # Discovery Server: 서비스가 보인 직후 첫 응답이 사라질 수 있다
    if speed is not None:
        robot.call(robot.srv.ChangeOperationSpeed, "motion/change_operation_speed", speed=speed)
        print(f"로봇 전체 속도 {speed}%")
    if force is not None:
        for _ in range(16):
            robot.call(SetCommand, progressive_width.SERVICE, command="d")
        for _ in range(round(force / 2.5)):
            robot.call(SetCommand, progressive_width.SERVICE, command="i")
        time.sleep(1.0)  # 힘 명령이 현재 목표 폭으로 다시 움직이므로 멈출 때까지 잠깐 기다린다
        print(f"RG2 힘 {force:g} N")
