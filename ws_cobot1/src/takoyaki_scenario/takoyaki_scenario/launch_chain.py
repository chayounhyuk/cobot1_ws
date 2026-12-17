"""launch 파일들이 같이 쓰는 '앞 단계가 성공하면 다음 단계' 연결. 불러오기만으로는 아무것도 실행하지 않는다."""
from launch.actions import EmitEvent, ExecuteProcess, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

ENV = {"PYTHONUNBUFFERED": "1"}   # 터미널에 출력이 바로 보이게
CELLS = ("T1-0", "T1-1", "T1-2", "T1-3")   # step2 의 place 0~3 = 판 T1 의 T1-0~3


def chain(steps, env=None):
    """[(이름, 명령)] 을 앞 단계가 종료 코드 0 으로 끝났을 때만 차례로 실행하는 launch 동작 목록.

    ros2 run 을 그대로 실행한다 (Node 동작은 --ros-args 를 붙여 각 단계의 argparse 가 거부한다).
    """
    procs = [ExecuteProcess(cmd=cmd, name=name, output="screen", emulate_tty=True, additional_env={**ENV, **(env or {})})
             for name, cmd in steps]
    actions = [procs[0]]
    for index, proc in enumerate(procs):
        name = steps[index][0]
        nxt = procs[index + 1] if index + 1 < len(procs) else None

        def on_exit(event, _context, name=name, nxt=nxt):
            if event.returncode != 0:
                return [LogInfo(msg=f"=== {name} 실패 (종료 코드 {event.returncode}). 다음 단계를 시작하지 않습니다. "
                                    "로봇·그리퍼·공·송곳 상태를 확인하세요. ==="),
                        EmitEvent(event=Shutdown(reason=f"{name} failed"))]
            if nxt is None:
                return [LogInfo(msg=f"=== {name} 완료. 전체 끝 ==="), EmitEvent(event=Shutdown(reason="done"))]
            return [LogInfo(msg=f"=== {name} 완료 → 다음 단계 시작 ==="), nxt]

        actions.append(RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=on_exit)))
    return actions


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
