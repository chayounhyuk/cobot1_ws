"""로봇 드라이버가 다시 정상으로 응답할 때까지 기다린다. 로봇을 움직이지 않고 상태만 묻는다 (2026-12-18 cha).

    ros2 run takoyaki_scenario wait_driver [--timeout 180]

연속 실행(launch)에서 한 단계가 팔을 움직이기 전에 통신 문제로 실패(종료 코드 3)하면 이것을 실행하고,
정상이 되면 그 단계를 다시 실행한다. 정상 = 아래 세 가지가 연속 2번 확인됨:
  자동 모드 (get_robot_mode = 1), 대기 상태 (get_robot_state = 1), 실행 중인 DRL 없음 (get_drl_state = 정지·대기)
종료 코드 0 = 정상, 1 = 시간 안에 정상이 안 됨.
"""
import argparse
import sys
import time

NAMESPACE = "/dsr01/dsr_controller2"
CALL_TIMEOUT = 5.0
PERIOD = 2.0
NEEDED = 2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", type=float, default=180.0, help="최대 기다리는 시간(초, 기본 180)")
    args = parser.parse_args(argv)

    import rclpy
    from dsr_msgs2.srv import GetDrlState, GetRobotMode, GetRobotState
    rclpy.init(args=[])
    node = rclpy.create_node("wait_driver", namespace=NAMESPACE)
    clients = {
        "mode": (GetRobotMode, node.create_client(GetRobotMode, "system/get_robot_mode")),
        "state": (GetRobotState, node.create_client(GetRobotState, "system/get_robot_state")),
        "drl": (GetDrlState, node.create_client(GetDrlState, "drl/get_drl_state")),
    }
    settled = set()

    def ask(name):
        kind, client = clients[name]
        if not client.wait_for_service(timeout_sec=CALL_TIMEOUT):
            return None
        if name not in settled:   # Discovery Server: 서비스가 보인 직후 첫 응답이 사라질 수 있다
            time.sleep(1.0)
            settled.add(name)
        future = client.call_async(kind.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT)
        if not future.done() or future.result() is None:
            client.remove_pending_request(future)
            return None
        return future.result()

    deadline = time.monotonic() + args.timeout
    good = 0
    try:
        while time.monotonic() < deadline:
            mode, state, drl = ask("mode"), ask("state"), ask("drl")
            problems = []
            if mode is None or state is None or drl is None:
                problems.append("드라이버 응답 없음")
            else:
                if mode.robot_mode != 1:
                    problems.append(f"자동 모드 아님 ({mode.robot_mode}) - 펜던트를 자동 모드로")
                if state.robot_state != 1:
                    problems.append(f"대기 상태 아님 ({state.robot_state})")
                if drl.drl_state not in (1, 3):
                    problems.append(f"실행 중인 DRL 있음 ({drl.drl_state})")
            if problems:
                good = 0
                left = deadline - time.monotonic()
                print(f"드라이버 기다리는 중 · {' · '.join(problems)} · 남은 {max(0, left):.0f}초", flush=True)
            else:
                good += 1
                if good >= NEEDED:
                    print("드라이버 정상 (자동 모드·대기 상태) · 단계를 다시 실행합니다", flush=True)
                    return 0
            time.sleep(PERIOD)
        print(f"{args.timeout:g}초 안에 드라이버가 정상으로 돌아오지 않음 · 팀원 PC 드라이버(bringup) 확인", flush=True)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
