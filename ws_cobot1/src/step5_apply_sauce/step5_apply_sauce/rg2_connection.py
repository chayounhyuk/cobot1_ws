"""실물 시작 조건에서 RG2 제어·상태 서비스가 각각 하나씩 준비됐는지 찾는 부품(옛 이름 katsuobushi_connection_trial).

execution.py가 discover()를 불러 쓴다. 서비스 목록만 확인하고 팔 이동, 그리퍼 제어, 상태 요청은 하지 않는다.
직접 실행하는 명령은 없다(단독 연결 시험 main과 check_connection은 정리하며 삭제).
"""
from time import monotonic, sleep

from onrobot_rg_msgs.srv import SetCommand
from std_srvs.srv import Trigger

from .sauce import progressive_width, real_config


DISCOVERY_SECONDS = 15  # 두 서비스가 함께 준비되기까지의 초기 탐색 한도(초)
POLL_SECONDS = 0.1  # 서비스 목록 확인 간격(초). 장치에 요청을 보내지 않는다.


def pending_services(robot):
    """제공자가 중복되면 중단하고 아직 연결되지 않은 서비스와 이유를 반환한다."""
    pending = []
    for path, client in robot.clients.items():
        count = robot.node.count_services(path)
        if count > 1:
            raise SystemExit(f"{path} 제공자 중복 · {count}개")
        if count == 0:
            pending.append(f"{path} 미발견 · 0개")
        elif not client.service_is_ready():
            pending.append(f"{path} 제공자 1개 · 연결 미준비(서비스 형식 확인)")
    return pending


def discover(robot):
    """제어와 상태 서비스를 동시에 탐색한다. 두 서비스 모두 준비되면 즉시 반환한다."""
    node = robot.node
    command = progressive_width.SERVICE
    status = real_config.STATUS_SERVICE
    robot.clients[command] = node.create_client(SetCommand, command)
    robot.clients[status] = node.create_client(Trigger, status)
    start = monotonic()
    next_report = 0
    while True:
        pending = pending_services(robot)
        elapsed = monotonic() - start
        if not pending:
            print(f"[확인] {command}, {status} 각각 1개 · 탐색 {elapsed:.2f}초")
            return
        reason = ", ".join(pending)
        if elapsed >= DISCOVERY_SECONDS:
            raise SystemExit(f"초기 탐색 {DISCOVERY_SECONDS}초 초과 · {reason}")
        if elapsed >= next_report:
            print(f"[대기 {int(elapsed)}/{DISCOVERY_SECONDS}초] {reason}", flush=True)
            next_report = int(elapsed) + 1
        sleep(min(POLL_SECONDS, DISCOVERY_SECONDS - elapsed))
