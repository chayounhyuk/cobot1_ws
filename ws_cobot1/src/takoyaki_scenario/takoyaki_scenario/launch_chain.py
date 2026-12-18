"""launch 파일들이 같이 쓰는 '앞 단계가 성공하면 다음 단계' 연결. 불러오기만으로는 아무것도 실행하지 않는다."""
from launch.actions import EmitEvent, ExecuteProcess, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

ENV = {"PYTHONUNBUFFERED": "1"}   # 터미널에 출력이 바로 보이게
CELLS = ("T1-0", "T1-1", "T1-2", "T1-3")   # step2 의 place 0~3 = 판 T1 의 T1-0~3


# 2026-12-18 cha: 단계가 팔을 움직이기 전에 통신 문제로 실패하면(종료 코드 3) 드라이버가 다시 정상으로 응답할 때까지
# 기다렸다가(wait_driver) 그 단계를 처음부터 다시 실행한다. 움직이는 도중 실패(그 밖의 코드)는 지금처럼 거기서 끝낸다.
SAFE_RETRY_EXIT = 3
MAX_RETRIES = 3        # 한 단계를 다시 실행하는 최대 횟수
WAIT_TIMEOUT = 180     # 드라이버가 돌아오기를 기다리는 최대 시간(초)


def chain(steps, env=None, retries=MAX_RETRIES, wait_timeout=WAIT_TIMEOUT):
    """[(이름, 명령)] 을 앞 단계가 종료 코드 0 으로 끝났을 때만 차례로 실행하는 launch 동작 목록.

    ros2 run 을 그대로 실행한다 (Node 동작은 --ros-args 를 붙여 각 단계의 argparse 가 거부한다).
    종료 코드 3 이면 wait_driver 로 드라이버 정상을 기다린 뒤 같은 단계를 다시 실행한다 (최대 retries 번).
    """
    full_env = {**ENV, **(env or {})}

    def stop(text, reason):
        return [LogInfo(msg=text), EmitEvent(event=Shutdown(reason=reason))]

    def run(index, attempt):
        name, cmd = steps[index]
        proc = ExecuteProcess(cmd=cmd, name=name, output="screen", emulate_tty=True, additional_env=full_env)

        def on_exit(event, _context):
            code = event.returncode
            if code == 0:
                if index + 1 == len(steps):
                    return stop(f"=== {name} 완료. 전체 끝 ===", "done")
                return [LogInfo(msg=f"=== {name} 완료 → 다음 단계 시작 ===")] + run(index + 1, 0)
            if code == SAFE_RETRY_EXIT and attempt < retries:
                return [LogInfo(msg=f"=== {name} 팔을 움직이기 전 통신 문제. 드라이버가 정상으로 돌아오면 {name} 을(를) "
                                    f"처음부터 다시 실행합니다 ({attempt + 1}/{retries}) ===")] + wait_then(index, attempt + 1)
            return stop(f"=== {name} 실패 (종료 코드 {code}). 다음 단계를 시작하지 않습니다. "
                        "로봇·그리퍼·공·송곳 상태를 확인하세요. ===", f"{name} failed")

        return [proc, RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=on_exit))]

    def wait_then(index, attempt):
        name = steps[index][0]
        waiter = ExecuteProcess(cmd=["ros2", "run", "takoyaki_scenario", "wait_driver", "--timeout", str(wait_timeout)],
                                name="wait_driver", output="screen", emulate_tty=True, additional_env=full_env)

        def on_exit(event, _context):
            if event.returncode == 0:
                return run(index, attempt)
            return stop(f"=== {name} 실패 (종료 코드 {SAFE_RETRY_EXIT}). 드라이버가 {wait_timeout}초 안에 돌아오지 않아 "
                        "다음 단계를 시작하지 않습니다. 팀원 PC 드라이버(bringup)를 확인하세요. ===", f"{name} failed")

        return [waiter, RegisterEventHandler(OnProcessExit(target_action=waiter, on_exit=on_exit))]

    return run(0, 0)


def place_flip_pack(count, step2_speed, cells):
    """step2 (공 count 개 놓기) → step3 (뒤집기) → step4 (포장·송곳 반납) 단계 목록."""
    if not 1 <= count <= len(CELLS):
        raise RuntimeError(f"count 는 1~{len(CELLS)}")
    cells = list(cells) or list(CELLS[:count])
    if any(c not in CELLS[:count] for c in cells):
        raise RuntimeError(f"cells {cells} 는 step2 가 놓는 칸 {list(CELLS[:count])} 안에서만 고를 수 있습니다.")
    return [
        ("step2", ["ros2", "run", "step2_place_on_griddle", "takoyaki_pick_and_place", str(step2_speed),
                   "--count", str(count)]),
        ("step3", ["ros2", "run", "step3_flip_with_awl", "step3_run", "--no-step", "--cells", *cells]),
        ("step4", ["ros2", "run", "step4_pack_to_box", "pack_to_box", "--no-step", "--cells", *cells]),
    ]
