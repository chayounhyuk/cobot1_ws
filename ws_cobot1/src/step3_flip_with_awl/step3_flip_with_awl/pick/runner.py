"""꼬치 집기용 ROS 2 통신. 실제 이동 순서는 skewer_pick.py에 있다."""
import math
import time

from ..common.checks import check_values, read_pose
from .drl import Step
from .config import (
    DEFAULT_LIFT_MM, FINISH_TCP, FINISH_TOOL, FORCE_DOWN_STEPS, FORCE_UP_STEPS, GRIP_CMD, GRIP_WAIT,
    GRIPPER_SERVICE, HOME, OPEN_CMD, P_GRIP, P_HOME, TCP_NAME, TOOL_NAME, target_pose,
)


def same_joints(first, second):
    """여섯 관절이 각각 0.2도 이내인지 확인한다."""
    for i in range(6):
        if abs(first[i] - second[i]) > 0.2:
            return False
    return True


def check_start(joints, pose):
    """시작 경로를 판별하고 거치대 근처에서 잘못된 자세로 출발하지 않게 한다."""
    check_values(joints)
    check_values(pose)
    if same_joints(joints, HOME):
        return "홈 도착 상태"
    distance = math.dist(pose[:2], P_GRIP[:2])
    if distance < 10 and pose[2] < P_HOME[2] - 1:
        if distance > 1 or pose[2] < P_GRIP[2] - 1 or math.dist(pose[3:], P_GRIP[3:]) > 1:
            raise SystemExit("거치대 근처에서 수직 이탈 자세 불일치. 전송 취소")
        return "거치대에서 수직 상승 → 홈 복귀"
    return "현재 위치에서 홈으로 관절 이동"


def check_result(joints, pose, target):
    """최종 XYZ를 축마다 1 mm 이내로 검사한다. 실제 파지 여부는 별도로 확인한다."""
    check_values(joints)
    check_values(pose)
    if same_joints(joints, HOME):
        raise SystemExit("홈에서 정지했습니다. 홈 TCP 기준값 확인 필요")
    for i in range(3):
        if abs(pose[i] - target[i]) > 1:
            raise SystemExit("정지 위치가 최종 목표 XYZ와 다릅니다.")
    print("최종 목표 XYZ 도달. 실제 파지 여부는 직접 확인하세요.")


class PickRobot:
    """한 번의 꼬치 집기에 쓰는 ROS 연결과 TCP 이름을 관리한다."""

    def __init__(self, node, tcp, tool=None):
        """서비스 연결은 처음 필요할 때 만들고 이후 재사용한다. tool 이 있으면 TCP 와 함께 Tool(무게)도 맞춘다."""
        from dsr_msgs2 import srv
        self.srv = srv
        self.node = node
        self.tcp = tcp
        self.tool = tool
        self.clients = {}

    # 이 단계들이 쓰는 제어기 서비스 (요청 종류 이름, 경로)
    COMMON = (
        ("GetRobotSystem", "system/get_robot_system"), ("GetDrlState", "drl/get_drl_state"),
        ("GetRobotState", "system/get_robot_state"), ("GetRobotMode", "system/get_robot_mode"),
        ("SetRobotMode", "system/set_robot_mode"), ("GetCurrentTcp", "tcp/get_current_tcp"),
        ("SetCurrentTcp", "tcp/set_current_tcp"), ("GetCurrentTool", "tool/get_current_tool"),
        ("SetCurrentTool", "tool/set_current_tool"), ("GetCurrentPosj", "aux_control/get_current_posj"),
        ("GetCurrentPosx", "aux_control/get_current_posx"), ("GetToolForce", "aux_control/get_tool_force"),
        ("DrlStart", "drl/drl_start"), ("Ikin", "motion/ikin"), ("Fkin", "motion/fkin"),
        ("GetLastAlarm", "system/get_last_alarm"), ("ChangeOperationSpeed", "motion/change_operation_speed"),
    )

    def set_operation_speed(self, speed=None):
        """로봇 전체 속도 비율(%)을 정한다. 제어기에 남아 있는 앞 프로그램의 값을 따라가지 않게 시작할 때 한 번 부른다."""
        from ..common.settings import OPERATION_SPEED
        speed = OPERATION_SPEED if speed is None else speed
        self.call(self.srv.ChangeOperationSpeed, "motion/change_operation_speed", speed=speed)
        print(f"로봇 전체 속도 {speed}%")

    def warm_up(self):
        """자주 쓰는 서비스 연결을 한꺼번에 만들고 한 번만 1초 기다린다.

        Discovery Server 에서는 서비스가 보인 직후 첫 응답이 사라질 수 있어 call() 은 새 연결마다 1초 기다린다.
        서비스가 십여 개라 단계마다 10초 넘게 멈춰 있던 것을 시작할 때 1초로 줄인다.
        """
        pairs = [(getattr(self.srv, name), path) for name, path in self.COMMON]
        try:
            from onrobot_rg_msgs.srv import SetCommand
            pairs.append((SetCommand, GRIPPER_SERVICE))
        except ImportError:
            pass
        for kind, path in pairs:
            if path not in self.clients:
                self.clients[path] = self.node.create_client(kind, path)
        for path, client in self.clients.items():
            if not client.wait_for_service(timeout_sec=10.0):
                print(f"(서비스 {path} 가 아직 안 보임, 필요할 때 다시 기다림)")
        time.sleep(1.0)

    def call(self, service, path, **kwargs):
        """ROS 2 서비스에 요청 하나를 보내고 성공 응답을 돌려준다.

        service는 요청 종류, path는 서비스 경로다. **kwargs는 robot_system,
        code처럼 요청 종류마다 달라지는 값을 이름과 함께 전달한다.
        """
        import rclpy
        clients = self.clients
        node = self.node
        new = path not in clients
        if new:
            clients[path] = node.create_client(service, path)
        client = clients[path]
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=10.0):
            raise SystemExit(f"{client.srv_name} 서비스 연결 실패")
        if new:
            # Discovery Server 환경에서는 서비스가 보인 직후 응답 경로가 아직 연결되지 않아
            # 첫 요청의 응답이 사라질 수 있다. 처음 한 번만 잠시 기다린다.
            time.sleep(1.0)
        # future는 응답을 받을 자리다. 최대 10초 기다린다.
        # 시간 초과는 이미 보낸 명령을 취소하지 않으므로 자동 재전송하지 않는다.
        future = client.call_async(service.Request(**kwargs))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done():
            raise SystemExit(f"{path} 응답 없음. 재시도 전 로봇 실행 상태 확인 필요")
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
        """전환 요청 후 컨트롤러가 실제로 모드를 바꿨는지 확인한다."""
        self.call(self.srv.SetRobotMode, "system/set_robot_mode", robot_mode=mode)
        for _ in range(20):
            if self.get_mode() == mode:
                return
            time.sleep(0.25)  # 2026-12-18 cha: 0.1 → 0.25
        raise SystemExit(f"운전 모드 {mode} 전환 미확인. 이동 없이 종료합니다.")

    def active_tool(self):
        """펜던트에서 활성인 Tool(무게) 이름을 읽는다."""
        return self.call(self.srv.GetCurrentTool, "tool/get_current_tool").info

    def change_tcp(self):
        """정지 상태에서만 TCP(와 Tool)를 선택한다. 원래 자동이었다면 다시 자동으로 복귀한다."""
        tcp = self.tcp
        self.check_idle()
        original = self.get_mode()
        if original not in (0, 1):
            raise SystemExit(f"현재 운전 모드 {original}에서는 TCP를 변경하지 않습니다.")
        if original == 1:
            print("TCP 설정을 위해 수동 모드로 전환합니다.")
            self.set_mode(0)
        try:
            self.check_idle()
            self.call(self.srv.SetCurrentTcp, "tcp/set_current_tcp", name=tcp)
            if self.call(self.srv.GetCurrentTcp, "tcp/get_current_tcp").info != tcp:
                raise SystemExit(f"TCP 변경 미확인. {tcp} 등록 상태를 확인하세요.")
            if self.tool:
                self.call(self.srv.SetCurrentTool, "tool/set_current_tool", name=self.tool)
                if self.active_tool() != self.tool:
                    raise SystemExit(f"Tool 변경 미확인. {self.tool} 등록 상태를 확인하세요.")
                print(f"활성 Tool {self.tool}")
        finally:
            # 정지 상태와 수동 모드가 유지될 때만 원래 자동 모드로 복귀한다.
            if original == 1:
                print("원래 자동 모드 복귀 확인 중")
                self.check_idle()
                if self.get_mode() == 0:
                    self.set_mode(1)
                if self.get_mode() != 1:
                    raise SystemExit("자동 모드 복귀 미확인. 로봇 상태를 확인하세요.")
                print("자동 모드 복귀 완료")

    def check_controller(self):
        """전송 직전과 센서 준비 직후에 TCP, 정지 상태, 운전 모드를 재확인한다."""
        if self.call(self.srv.GetCurrentTcp, "tcp/get_current_tcp").info != self.tcp:
            raise SystemExit("TCP가 변경되어 전송을 취소합니다.")
        self.check_idle()
        if self.get_mode() != 1:
            raise SystemExit("자동 모드가 아니므로 DRL을 전송하지 않습니다.")

    def prepare_tcp(self):
        """사용할 TCP를 확인하고 허용된 이름만 선택한다."""
        tcp = self.tcp
        # TCP를 바꾸면 같은 자세에서도 표시 좌표가 달라진다. 먼저 설정하고 다시 읽는다.
        active = self.call(self.srv.GetCurrentTcp, "tcp/get_current_tcp").info
        if active != tcp or (self.tool and self.active_tool() != self.tool):
            if tcp != TCP_NAME:
                raise SystemExit(f"자동 전환은 GripperDA_v1만 지원합니다. 현재 TCP {active!r}")
            print(f"TCP 변경 요청: {active} → {tcp}" + (f" · Tool {self.tool}" if self.tool else ""))
            self.change_tcp()
            active = self.call(self.srv.GetCurrentTcp, "tcp/get_current_tcp").info
            if active != tcp:
                raise SystemExit(f"TCP 변경 확인 실패 (현재 {active!r}). 이동하지 않습니다.")
        print("활성 TCP", active)

    def confirm_execution(self, target, *, require_go=True):
        """시작 자세를 두 번 읽고 상태를 확인한다. 별도 시험에서는 GO 입력도 받는다."""
        start, first_pose = read_pose(self.call)
        route = check_start(start, first_pose)
        print(route, "→ 집기 → 그리퍼 닫힘 유지")
        print("홈 목표", HOME, "→ 꼬치 목표", P_GRIP)
        print(f"종료 목표 Z {target[2]:g} mm · 실제 파지는 감지하지 않습니다.")
        print("Ctrl+C는 로봇을 멈추지 않습니다.")
        if require_go:
            if input("빈 그리퍼와 전체 경로 확인 후 GO 입력 > ").strip() != "GO":
                print("전송 취소")
                return None, None
        current, second_pose = read_pose(self.call)
        if check_start(current, second_pose) != route:
            raise SystemExit("홈 복귀 경로가 달라져 전송 취소")
        if not same_joints(start, current):
            raise SystemExit("시작 자세가 달라져 전송 취소")
        self.check_controller()
        return route, current

    def start(self, code):
        """실물 컨트롤러에 DRL을 한 번만 전송한다."""
        global MOTION_SENT
        MOTION_SENT = True   # 2026-12-18 cha: 응답이 없어도 이미 움직였을 수 있으므로 보내기 전에 표시
        # robot_system=0은 실제 로봇을 뜻한다.
        self.call(self.srv.DrlStart, "drl/drl_start", robot_system=0, code=code)
        print("시작 요청 승인. 컨트롤러 독립 실행 중")

    def gripper(self, command):
        """그리퍼 서비스(Modbus 드라이버)에 명령 하나를 보낸다. 폭은 0.1 mm 단위, 'd'/'i' 는 힘 ∓2.5 N."""
        from onrobot_rg_msgs.srv import SetCommand
        self.call(SetCommand, GRIPPER_SERVICE, command=command)

    def wait_for_finish(self, target, recorder, *, timeout_sec=600):  # HMI STOP 이 길어도 실패로 끝나지 않게 120 → 600 (2026-12-17 HMI)
        """실행과 정지 후 목표를 확인한다. timeout_sec(초)가 None이면 전체 대기만 무제한이며 통신은 재시도하지 않는다."""
        joints, pose = self.wait_stopped(recorder, timeout_sec=timeout_sec)
        check_result(joints, pose, target)

    def wait_stopped(self, recorder, *, timeout_sec=600):  # HMI STOP 이 길어도 실패로 끝나지 않게 120 → 600 (2026-12-17 HMI)
        """DRL 이 실행된 뒤 정지할 때까지 기다리고 관절각과 좌표를 돌려준다."""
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
                return joints, pose
            if timeout_sec is not None and elapsed > timeout_sec:
                raise SystemExit("상태 조회 시간 초과. 로봇이 계속 동작할 수 있습니다.")
            if recorder:
                recorder.collect(POLL_SEC)
            else:
                time.sleep(0.5)


POLL_SEC = 0.3        # 2026-12-18 cha: DRL 실행 중 조회 간격 (예전 0.1). 드라이버는 요청을 한 줄로 처리해서 몰리면 밀린다
DRL_END_SETTLE = 0.5  # 2026-12-18 cha: DRL 이 끝난 것을 확인한 뒤 다음 조회 전에 쉬는 시간(초)


def at_pose(pose, goal):
    """XYZ 가 축마다 1 mm 이내인지."""
    return all(abs(pose[i] - goal[i]) <= 1 for i in range(3))


def open_gripper(robot):
    """홈에서 45 mm 로 열고 쥐는 힘을 40 N 으로 맞춘다. 힘은 드라이버에 남아 있어(step2 는 2.5 N) 매번 0 부터 다시."""
    robot.check_controller()
    robot.gripper(OPEN_CMD)
    time.sleep(GRIP_WAIT)
    for _ in range(FORCE_DOWN_STEPS):
        robot.gripper("d")
    for _ in range(FORCE_UP_STEPS):
        robot.gripper("i")
    print(f"그리퍼 열기 {int(OPEN_CMD) / 10:g} mm · 힘 {FORCE_UP_STEPS * 2.5:g} N")


def close_gripper(robot):
    """파지점에서 24 mm 로 닫고 기다린다. 파지 성공 여부는 감지하지 않는다."""
    robot.check_controller()
    robot.gripper(GRIP_CMD)
    time.sleep(GRIP_WAIT)
    print(f"그리퍼 닫기 {int(GRIP_CMD) / 10:g} mm 명령 전송")


def run_steps(robot, steps, target, recorder):
    """DRL 과 그리퍼 명령을 차례로 실행한다. 각 DRL 이 끝나면 정지 위치를 확인하고 틀리면 다음 단계를 막는다.

    2026-12-17 HMI: 닫은 직후와 상승 뒤 RG2 잡음 신호를 본다. 못 잡았으면 열고 상승 거리의 절반만 수직으로 빠져
    HMI 팝업 답을 기다린 뒤, 홈에 가지 않고 그 자리에서 수직으로 다시 내려가 잡는다 (상승 뒤 떨어뜨렸으면 그 높이에서).
    [공정 중단] → GripAbort.
    """
    if not any(step.kind == "grip" and step.value == "close" for step in steps):
        return _run_steps_once(robot, steps, target, recorder, None)
    from robot_common import grip_guard
    guard = grip_guard.make("step3")
    try:
        _run_steps_once(robot, steps, target, recorder, guard)
    finally:
        guard.close()


def _drl_stop(robot, code, recorder):
    robot.check_controller()
    robot.start(code)
    return robot.wait_stopped(recorder)


def _regrip(robot, guard, recorder, rise_mm, text):
    """그리퍼를 열고 (rise_mm 만큼 수직 상승) 작업자 확인을 기다린 뒤 파지점으로 수직 하강해 다시 닫는다."""
    from . import drl
    from .config import DEFAULT_SCALE, SPEEDS
    vertical = SPEEDS[DEFAULT_SCALE][3]
    robot.check_controller()
    robot.gripper(OPEN_CMD)
    time.sleep(GRIP_WAIT)
    if rise_mm:
        x, y, z, a, b, c = P_GRIP
        _drl_stop(robot, f'tp_log("Open gripper: rise {rise_mm:g} mm")\n'
                         f"movel(posx({x}, {y}, {z + rise_mm}, {a}, {b}, {c}), v={vertical}, a=[20, 6], ref=DR_BASE)\n",
                  recorder)
    guard.wait_operator("송곳", text)
    _, pose = _drl_stop(robot, drl.descend(vertical), recorder)
    if not at_pose(pose, P_GRIP):
        raise SystemExit("다시 잡기: 파지점 도착 미확인. 그리퍼를 닫지 않고 중단합니다.")
    close_gripper(robot)


def _run_steps_once(robot, steps, target, recorder, guard):
    lift = steps[-1] if steps[-1].kind == "drl" and steps[-1].check is None else None
    rise = round((target[2] - P_GRIP[2]) / 2, 1) if lift is not None else 0   # 상승 거리의 절반
    for index, step in enumerate(steps):
        if step.kind == "grip":
            (open_gripper if step.value == "open" else close_gripper)(robot)
            if guard and step.value == "close":
                while guard.held() is False:
                    _regrip(robot, guard, recorder, rise,
                            "송곳을 잡지 못했어요. 송곳을 거치대에 바르게 놓고 확인을 누르세요.")
            continue
        if step.check == "home":
            joints, pose = read_pose(robot.call)
            if same_joints(joints, HOME) and at_pose(pose, P_HOME):
                print("이미 홈 도착 상태. 홈 복귀 프로그램은 건너뜁니다.")
                continue
        if index:  # 첫 전송은 confirm_execution 에서 이미 확인했다.
            robot.check_controller()
        robot.start(step.value)
        if step.check is None:
            robot.wait_for_finish(target, recorder)
            continue
        joints, pose = robot.wait_stopped(recorder)
        if step.check == "home" and not (same_joints(joints, HOME) and at_pose(pose, P_HOME)):
            raise SystemExit("홈 도착 미확인. 그리퍼를 열지 않고 중단합니다.")
        if step.check == "grip" and not at_pose(pose, P_GRIP):
            raise SystemExit("파지점 도착 미확인. 그리퍼를 닫지 않고 중단합니다.")
        if step.check == "grip" and index == len(steps) - 2 and steps[-1].kind == "grip":
            # 상승 0 mm: 닫기가 마지막이면 파지점이 최종 목표다.
            check_result(joints, pose, target)
    if guard and lift is not None:
        while guard.held() is False:     # 상승 높이에서 열고 기다린 뒤 수직으로 내려가 다시 잡고 다시 상승
            _regrip(robot, guard, recorder, 0, "송곳을 들어 올리다 떨어뜨렸어요. 송곳을 거치대에 다시 놓고 확인을 누르세요.")
            while guard.held() is False:
                _regrip(robot, guard, recorder, rise, "송곳을 잡지 못했어요. 송곳을 거치대에 바르게 놓고 확인을 누르세요.")
            robot.check_controller()
            robot.start(lift.value)
            robot.wait_for_finish(target, recorder)


def select_finish_tcp(robot):
    """상승 완료 후 기존 TCP와 정지를 확인하고 등록된 Skewer 선택을 한 번만 요청한다.
    Tool 을 관리하는 연결이면 Tool 도 Skewer_Weight 로 바꾼다."""
    robot.check_controller()
    print(f"상승 완료. 등록된 {FINISH_TCP} TCP" + (f"와 Tool {FINISH_TOOL}" if robot.tool else "") + " 선택을 요청합니다.")
    # 등록 목록 조회 서비스가 없으므로 생성 없이 이름으로 선택한 뒤 다시 읽는다.
    robot.tcp = FINISH_TCP
    if robot.tool:
        robot.tool = FINISH_TOOL
    try:
        robot.change_tcp()
        robot.check_controller()
    except SystemExit as error:
        raise SystemExit(
            f"{FINISH_TCP} 전환 절차 미확인. {error} "
            "PICK을 재실행하지 말고 펜던트에서 TCP 등록·활성 상태와 운전 모드를 확인하세요."
        ) from error
    print(f"활성 TCP {FINISH_TCP} 확인. 추가 이동은 없습니다. 실제 파지 여부는 직접 확인하세요.")


def submit(code, tcp, lift_mm=DEFAULT_LIFT_MM, tcp_only=False):
    """정식 PICK은 TCP 준비와 시작 상태 재검사 후 추가 입력 없이 한 번 실행한다."""
    import rclpy

    target = target_pose(lift_mm)
    rclpy.init(args=[])
    node = rclpy.create_node("skewer_pick", namespace="/dsr01/dsr_controller2")
    # 빈 그리퍼로 시작하므로 Tool 은 Tool Weight. 집기가 끝나면 Skewer / Skewer_Weight 로 바꾼다.
    robot = PickRobot(node, tcp, TOOL_NAME)
    robot.warm_up()
    robot.set_operation_speed()
    try:
        high_pick = not tcp_only and lift_mm == DEFAULT_LIFT_MM
        if high_pick:
            system = robot.call(robot.srv.GetRobotSystem, "system/get_robot_system")
            if system.robot_system != 0:
                raise SystemExit("실물 제어기 미확인. 전송을 취소합니다.")
            # 수동 운전 중에는 기본 PICK의 시작 TCP도 변경하지 않는다.
            robot.check_idle()
            if robot.get_mode() != 1:
                raise SystemExit("자동 모드가 아니므로 시작 TCP 설정과 이동을 취소합니다.")
            print(f"활성 TCP를 확인하고 필요하면 {tcp}로 전환합니다.")
        robot.prepare_tcp()
        if high_pick:
            robot.check_controller()
        if tcp_only:
            print("TCP 확인 완료. 이동 명령 없이 종료합니다.")
            return
        route, _ = robot.confirm_execution(target, require_go=False)
        if route is None:
            return
        # 문자열 하나면 예전처럼 DRL 한 번, 목록이면 Modbus 그리퍼 단계 실행.
        steps = [Step("drl", code, None)] if isinstance(code, str) else code
        run_steps(robot, steps, target, None)
        # 송곳을 쥐었으므로 TCP 를 송곳 끝(Skewer), Tool 을 Skewer_Weight 로 바꾼다 (수동 → 설정 → 자동).
        select_finish_tcp(robot)
    finally:
        # 성공과 실패 모두 PC의 통신 자원을 정리한다. 로봇 정지 명령은 아니다.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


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
