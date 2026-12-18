"""실물 로봇 통신: ROS 노드 연결, 서비스 호출, 상태 조회, DRL 전송과 종료 대기. 경로 계산은 하지 않는다.

2026-12-16 step3 pick/runner.py의 PickRobot에서 꼬치 집기 전용 부분(TCP 자동 변경, 집기 확인 입력)을 빼고 옮겼다.
connect·disconnect·current_pose·current_joints·wait_program은 step1 brush_oil/robot_link.py에서 옮겼다.
ROS 관련 import는 함수 안에서 한다. 그래서 이 파일을 불러오는 것만으로는 ROS에 연결하거나 로봇을 움직이지 않는다.
"""
import time

from . import config
from .checks import check_environment, check_values, read_pose
from .poses import HOME


def same_joints(first, second):
    """여섯 관절(도)이 각각 0.2도 이내인지 확인해 True/False를 반환한다."""
    for i in range(6):
        if abs(first[i] - second[i]) > 0.2:
            return False
    return True


def check_result(joints, pose, target):
    """정지 뒤 최종 XYZ(mm)가 목표와 축마다 1 mm 이내인지 검사한다. 홈 관절각에서 멈췄으면 중단한다."""
    check_values(joints)
    check_values(pose)
    if same_joints(joints, HOME):
        raise SystemExit("홈에서 정지했습니다. 홈 TCP 기준값 확인 필요")
    for i in range(3):
        if abs(pose[i] - target[i]) > 1:
            raise SystemExit("정지 위치가 최종 목표 XYZ와 다릅니다.")
    print("최종 목표 XYZ 도달. 실제 파지 여부는 직접 확인하세요.")


# 읽기 전용 조회 (몇 번을 다시 물어도 로봇이 움직이지 않는 요청). 응답이 사라지면 다시 보낸다 (2026-12-18 cha).
# 동작 시작(drl/drl_start), 모드·TCP·속도 설정, 그리퍼 명령, 이동 명령은 두 번 실행될 수 있어 다시 보내지 않는다.
READ_ONLY = frozenset({
    "system/get_robot_system", "system/get_robot_state", "system/get_robot_mode", "system/get_last_alarm",
    "drl/get_drl_state", "aux_control/get_current_posx", "aux_control/get_current_posj",
    "aux_control/get_current_solution_space", "aux_control/get_solution_space", "aux_control/get_tool_force",
    "tcp/get_current_tcp", "tool/get_current_tool", "motion/fkin", "motion/ikin",
})
READ_TRIES = 3  # 읽기 전용 조회는 5초씩 최대 3번
# 2026-12-18 cha: DRL 실행 중 조회 간격(초, 예전 0.1). 소스 조이기 추적도 이 간격으로 위치를 읽는다
# (70% 사인파에서 0.2초에 폭 변화 약 0.3 mm, 한 번에 1 mm 넘게 바뀌면 중단하는 기준보다 충분히 작음).
POLL_SEC = 0.2
DRL_END_SETTLE = 0.5  # DRL 이 끝난 것을 확인한 뒤 다음 조회 전에 쉬는 시간(초)


def wait_reply(node, client, request, timeout, tries):
    """요청을 보내고 응답을 기다린다. 응답이 없으면 tries 번까지 다시 보낸다. 끝내 없으면 None."""
    import rclpy
    for attempt in range(1, tries + 1):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if future.done():
            return future
        client.remove_pending_request(future)
        if attempt < tries:
            print(f"  {client.srv_name}: {timeout:g}초 안에 응답 없음, 다시 물어봄 ({attempt + 1}/{tries})", flush=True)
            time.sleep(1.0)  # 바로 다시 물으면 밀린 드라이버에 요청만 더 쌓인다
    return None


class RobotLink:
    """실물 로봇 하나와의 ROS 2 서비스 연결과 사용할 TCP 이름을 관리한다."""

    def __init__(self, node, tcp):
        """node: rclpy 노드, tcp: 공정에서 쓸 TCP 이름. 서비스 연결은 처음 필요할 때 만들고 재사용한다."""
        from dsr_msgs2 import srv
        self.srv = srv
        self.node = node
        self.tcp = tcp
        self.clients = {}
        self.settled = set()

    def settle(self, path):
        """처음 쓰는 서비스는 보일 때까지 기다린 뒤 1초 쉬고 첫 요청을 보낸다 (2026-12-18 cha).

        Discovery Server 환경에서는 서비스가 보인 직후 보낸 첫 요청의 응답이 사라질 수 있다
        (2026-12-18 실물: 붓 시작 get_robot_system 응답 없음 → 공정 중단). step2·3·4·6 과 같은 방법.
        클라이언트를 누가 만들었든(하위 클래스, rg2.py 등) 경로마다 한 번만 쉰다.
        """
        if path in self.settled:
            return
        client = self.clients[path]
        if not client.wait_for_service(timeout_sec=5.0):
            raise SystemExit(f"{client.srv_name} 서비스 연결 실패")
        time.sleep(1.0)
        self.settled.add(path)

    def call(self, service, path, **kwargs):
        """ROS 2 서비스에 요청 하나를 보내고 성공 응답을 돌려준다.

        service는 요청 종류, path는 서비스 경로다. **kwargs는 robot_system,
        code처럼 요청 종류마다 달라지는 값을 이름과 함께 전달한다.
        """
        clients = self.clients
        node = self.node
        if path not in clients:
            clients[path] = node.create_client(service, path)
        client = clients[path]
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=5.0):
            raise SystemExit(f"{client.srv_name} 서비스 연결 실패")
        self.settle(path)
        # future는 응답을 받을 자리다. 최대 5초 기다린다.
        # 읽기 전용 조회는 응답이 사라지면 다시 묻는다(READ_ONLY). 나머지 요청은 시간 초과가 이미 보낸 명령을
        # 취소하지 않으므로 자동 재전송하지 않는다.
        tries = READ_TRIES if path in READ_ONLY else 1
        future = wait_reply(node, client, service.Request(**kwargs), 5.0, tries)
        if future is None:
            raise SystemExit(f"{path} 응답 없음" + (f" ({tries}번)" if tries > 1 else "") + ". 재시도 전 로봇 실행 상태 확인 필요")
        result = future.result()
        if not result or not result.success:
            raise SystemExit(f"{path} 요청 실패")
        return result

    def check_idle(self):
        """다른 프로그램이 실행 중이거나 로봇이 대기 상태가 아니면 중단한다."""
        if self.call(self.srv.GetDrlState, "drl/get_drl_state").drl_state not in (1, 3):
            raise SystemExit("DRL 정지 상태가 아니므로 중단합니다.")
        if self.call(self.srv.GetRobotState, "system/get_robot_state").robot_state != 1:
            raise SystemExit("로봇이 Standby 상태가 아니므로 중단합니다.")

    def get_mode(self):
        """운전 모드를 읽는다. 0은 수동, 1은 자동이다."""
        return self.call(self.srv.GetRobotMode, "system/get_robot_mode").robot_mode

    def set_mode(self, mode):
        """운전 모드 전환을 요청하고 컨트롤러가 실제로 모드를 바꿨는지 확인한다. 요청을 반복하지 않는다."""
        self.call(self.srv.SetRobotMode, "system/set_robot_mode", robot_mode=mode)
        for _ in range(20):
            if self.get_mode() == mode:
                return
            time.sleep(0.25)  # 2026-12-18 cha: 0.1 → 0.25
        raise SystemExit(f"운전 모드 {mode} 전환 미확인. 이동 없이 종료합니다.")

    def check_controller(self):
        """전송 직전에 TCP, 정지 상태, 운전 모드(자동)를 재확인한다."""
        if self.call(self.srv.GetCurrentTcp, "tcp/get_current_tcp").info != self.tcp:
            raise SystemExit("TCP가 변경되어 전송을 취소합니다.")
        self.check_idle()
        if self.get_mode() != 1:
            raise SystemExit("자동 모드가 아니므로 DRL을 전송하지 않습니다.")

    def start(self, code):
        """실물 컨트롤러에 DRL 문자열 code를 한 번만 전송한다. 로봇이 움직인다."""
        global MOTION_SENT
        MOTION_SENT = True   # 2026-12-18 cha: 응답이 없어도 이미 움직였을 수 있으므로 보내기 전에 표시
        # robot_system=0은 실제 로봇을 뜻한다.
        self.call(self.srv.DrlStart, "drl/drl_start", robot_system=0, code=code)
        print("시작 요청 승인. 컨트롤러 독립 실행 중")

    def wait_for_finish(self, target, recorder, *, timeout_sec=600):  # HMI STOP 이 길어도 실패로 끝나지 않게 120 → 600 (2026-12-17 HMI)
        """실행과 정지 후 목표(check_result)를 확인한다. timeout_sec(초)가 None이면 전체 대기만 무제한이며 통신은 재시도하지 않는다.

        recorder: 기다리는 동안 collect(초)를 부를 객체(없으면 None). 정지 감지 시각을 recorder.end에 남긴다.
        """
        # 시작 직후에는 이전 STOP이 보일 수 있어 PLAY가 나타날 시간을 준다.
        begin = time.monotonic()
        playing = False
        previous = None
        while True:
            state = self.call(self.srv.GetDrlState, "drl/get_drl_state").drl_state
            if state != previous:
                print("DRL 상태", {0: "실행", 1: "정지", 2: "일시정지", 3: "LAST"}.get(state, state))
                previous = state
            if state == 0:
                playing = True
            elapsed = time.monotonic() - begin
            if state in (1, 3) and (playing or elapsed > 5):
                if recorder:
                    recorder.end = time.monotonic()
                print(f"시작 승인부터 정지 감지까지 약 {elapsed:.1f}초")
                time.sleep(DRL_END_SETTLE)  # 2026-12-18 cha: 프로그램이 끝나는 순간 드라이버가 바쁘다. 잠깐 쉬고 위치를 읽는다
                joints, pose = read_pose(self.call)
                if not playing:
                    raise SystemExit("실행 상태를 확인하지 못했습니다. DRL 시작 오류 가능")
                check_result(joints, pose, target)
                return
            if timeout_sec is not None and elapsed > timeout_sec:
                raise SystemExit("상태 조회 시간 초과. 로봇이 계속 동작할 수 있습니다.")
            if recorder:
                recorder.collect(POLL_SEC)


# ── 연결과 조회 (움직이지 않음) ─────────────────────────────────
def connect(node_name, tcp):
    """ROS 환경을 검사하고 노드를 만들어 (노드, RobotLink)를 반환한다. 로봇을 움직이지 않는다.

    tcp: 이 공정에서 쓸 TCP 이름. 끝나면 반드시 disconnect(노드)를 불러 PC 쪽 통신 자원을 정리한다.
    """
    import rclpy

    check_environment()
    rclpy.init(args=[])
    node = rclpy.create_node(node_name, namespace="/dsr01/dsr_controller2")
    robot = RobotLink(node, tcp)
    return node, robot


def disconnect(node):
    """노드를 닫고 ROS를 종료한다. PC 쪽 통신 정리일 뿐 로봇 정지 명령이 아니다."""
    import rclpy

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def current_pose(robot):
    """현재 TCP의 Base 기준 자세 [X, Y, Z(mm), A, B, C(도)]를 반환한다."""
    data = robot.call(robot.srv.GetCurrentPosx, "aux_control/get_current_posx", ref=0).task_pos_info
    return list(data[0].data[:6])


def current_joints(robot):
    """현재 관절각 J1~J6(도)을 리스트로 반환한다."""
    return list(robot.call(robot.srv.GetCurrentPosj, "aux_control/get_current_posj").pos)


def wait_program(robot):
    """DRL 프로그램이 실행됐다가 정지할 때까지 기다린다. 시간이 지나면 재전송하지 않고 중단한다.

    DRL 상태 값: 0 실행 중, 1 정지, 2 일시정지, 3 대기. 기준 시간은 config.START_CHECK_SEC, PROGRAM_TIMEOUT_SEC(초).
    """
    begin = time.monotonic()
    playing = False
    while True:
        state = robot.call(robot.srv.GetDrlState, "drl/get_drl_state").drl_state
        if state == 0:
            playing = True
        elapsed = time.monotonic() - begin
        if state in (1, 3) and (playing or elapsed > config.START_CHECK_SEC):
            if not playing:
                raise SystemExit("실행 상태를 확인하지 못했습니다. DRL 시작 오류일 수 있습니다.")
            print(f"  프로그램 종료 · 약 {elapsed:.1f}초")
            time.sleep(DRL_END_SETTLE)  # 2026-12-18 cha: 끝난 직후 바로 다음 조회를 몰아 보내지 않는다
            return
        if state == 2:
            print("  일시정지 상태입니다. 펜던트를 확인하세요.")
        if elapsed > config.PROGRAM_TIMEOUT_SEC:
            raise SystemExit("상태 조회 시간 초과. 로봇이 계속 움직일 수 있으니 펜던트를 확인하세요.")
        time.sleep(0.5)


# 2026-12-18 cha: 이 프로세스가 팔을 움직이는 DRL 을 한 번이라도 보냈는지. 안 보낸 채 실패했으면 종료 코드 3 으로
# 알려, 연속 실행(launch)이 드라이버 응답을 기다렸다가 그 단계를 처음부터 다시 실행하게 한다 (다시 해도 안전).
MOTION_SENT = False
SAFE_RETRY_EXIT = 3


def run_safely(action):
    """action() 을 실행한다. 팔 이동 명령을 보내기 전에 SystemExit(오류 메시지 또는 1) 로 끝나면 종료 코드 3."""
    import sys
    try:
        action()
    except SystemExit as error:
        if MOTION_SENT or not (isinstance(error.code, str) or error.code == 1):
            raise
        if isinstance(error.code, str):
            print(error.code, file=sys.stderr)
        print("팔 이동 명령을 보내기 전에 실패했습니다 (종료 코드 3: 연속 실행이면 드라이버 응답 후 이 단계를 다시 실행)",
              file=sys.stderr, flush=True)
        sys.exit(SAFE_RETRY_EXIT)
