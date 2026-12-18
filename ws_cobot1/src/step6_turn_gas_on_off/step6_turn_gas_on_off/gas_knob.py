"""
step6 가스불 켜기 / 끄기 - 가스레인지 손잡이를 그리퍼로 쥐고 J6(툴 Z) 만 90도 돌린다.

실행:  ros2 run step6_turn_gas_on_off gas_knob on  [속도%]
       ros2 run step6_turn_gas_on_off gas_knob off [속도%]
       python3 -m step6_turn_gas_on_off.gas_knob --preview      (로봇 연결 없이 좌표만 출력)

켜기: home → 이동 높이로 수직 상승 → 손잡이 위로 수평 이동 → 45mm 로 벌린 채 수직 하강
      → 쥐기 → (순응제어 ON) 툴 Z +90도 → 놓기 → (순응제어 OFF) → 수직 상승 → 손목 -90도 되돌림 → home
끄기: 손잡이 위에서 손목을 켜진 방향(+90도)으로 돌린 뒤 내려가 쥐고 -90도 (손목이 홈에서 360도 감기지 않게)
끄기: 켜진 자세(+90도)로 내려가 쥐고 → 툴 Z -90도 → 놓기 → 올라옴

※ 좌표: Base 기준 mm / deg (ZYZ), TCP GripperDA_v1 (손가락 중간)
※ 그리퍼: /onrobot/sendCommand 서비스 (bringup 의 OnRobotRGControllerServer → Modbus)
※ 실물 전용 (가상 모드 없음)
"""
import sys
import time

import rclpy
import DR_init

from onrobot_rg_msgs.srv import SetCommand

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ---------------------------------------------------------------- Tool / TCP (펜던트에 등록된 이름)
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v1"

# ---------------------------------------------------------------- 손잡이 좌표 (2026-12-15 교시)
# 교시값 (기록 그대로, 참고용). 두 값 사이는 툴 Z +90.9도, 위치 1.8 mm 차이.
TAUGHT_OFF = [405.56, -240.02, 167.30, 98.25, -176.03, -171.17]   # 꺼진 손잡이를 쥔 자세
TAUGHT_ON = [404.06, -238.95, 167.26, 87.64, -176.03, -90.85]     # 돌린 후 (켜짐)
# 교시 자세는 수직에서 4도 기울어 있음 → 사용자 결정으로 수직 정렬 (B = 180).
# 손가락 방향(툴 X 의 수평 방향 89.4도)은 그대로 두고 기울기만 없앰. 위치는 교시값 그대로.
KNOB_OFF = [405.56, -240.02, 167.30, 98.25, 180.0, -171.15]
TURN_DEG = 90.0            # 켜기 = 툴 Z +90도, 끄기 = -90도 (J6 와 같은 축)

# ---------------------------------------------------------------- 높이
APPROACH_DZ = 80.0         # 손잡이 80 mm 위에서부터 수직으로 천천히 내려감
TRAVEL_DZ = 80.0           # 이동 높이 = 손잡이 z + 이 값 (home 에서 여기까지 수직 상승 후 수평 이동)

# ---------------------------------------------------------------- 그리퍼 (Modbus 서비스)
GRIPPER_SERVICE = "/onrobot/sendCommand"
OPEN_CMD = "450"           # 45 mm
GRIP_CMD = "100"           # 10 mm 목표 → 손잡이에 닿으면 힘 한계에서 멈춤  ※ 손잡이 두께 보고 조정
FORCE_STEPS = 8            # 쥐는 힘 = 2.5 N x 8 = 20 N  ※ 손잡이가 미끄러지면 늘림 (최대 16 = 40 N)
GRIP_WAIT = 1.0            # 쥐기/놓기 후 대기 (s)

# ---------------------------------------------------------------- 순응제어 (돌리는 동안)
# 손잡이 축과 TCP 가 약 1.3 mm 어긋나 있어 그대로 돌리면 옆으로 민다 → X, Y 를 부드럽게 해서 따라가게.
# [x, y, z (N/m), rx, ry, rz (Nm/rad)]. rz 는 실제로 돌려야 하므로 단단하게.
COMPLIANCE_STX = [300, 300, 3000, 200, 200, 400]

# ---------------------------------------------------------------- 속도  [직선 mm/s, 회전 deg/s]
# 2026-12-16 사용자 요청: 2배 빠르게 (위험한 부분 제외). 전체 속도 30 → 60% 로 올려 홈 이동·상승·수평 이동·복귀는 2배,
#   손잡이 80 mm 위에서 쥐는 자리까지 내려가기와 순응제어로 돌리기는 값을 절반으로 해서 실제 속도를 예전과 같게 둠.
VEL_MOVE, ACC_MOVE = [90, 45], [90, 45]    # 이동 높이에서 이동 (실제 = 값 × 전체 속도%). 예전 [60, 30]  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
VEL_SLOW, ACC_SLOW = [20, 10], [20, 10]    # 홈 위 상승·하강, 손잡이 위로 정렬, 놓은 뒤 올라오기
VEL_KNOB, ACC_KNOB = [10, 5], [10, 5]      # 손잡이로 마지막 80 mm 내려가기 (예전 [20, 10] @30% 와 실제 같은 속도)
VEL_TURN, ACC_TURN = [5, 30], [5, 30]      # 손잡이 돌리기, 순응제어 중. 2026-12-17 HMI 사용자 지정 회전 10 → 30 (실제 6 → 18 deg/s @60%)
VEL_WRIST, ACC_WRIST = [20, 50], [20, 50]  # 2026-12-17 HMI: 손잡이 위 공중에서 손목만 ±90도 (예전 VEL_SLOW 회전 10 → 50, 실제 6 → 30 deg/s)
VEL_J, ACC_J = 45, 45  # 예전 30  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
OP_SPEED = 60                               # 전체 속도 % (실행 인자로 덮어씀, 예전 30)

HOME_J = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


def turned(pose, deg):
    """B = 180 (수직) 자세에서 툴 Z 로 deg 돌린 자세. ZYZ 의 C 만 바뀐다."""
    x, y, z, a, b, c = pose
    c = (c + deg + 180.0) % 360.0 - 180.0
    return [x, y, z, a, b, c]


def plan(action):
    """동작(on/off)별 잡는 자세, 돌린 뒤 자세, 회전 각도."""
    if action == "on":
        start, deg = KNOB_OFF, TURN_DEG
    elif action == "off":
        start, deg = turned(KNOB_OFF, TURN_DEG), -TURN_DEG
    else:
        raise ValueError(f"on / off 중 하나: {action!r}")
    return start, turned(start, deg), deg


def route(action, home_x, travel_z):
    """홈 → 손잡이, 손잡이 → 홈 경유 자세 (이동 높이). 손목(J6)이 돌아온 만큼만 되돌아오게 한다.

    홈과 켜진 자세는 툴 Z 로 약 180도 차이라 바로 직선 이동하면 제어기가 짧은 쪽(= 더 도는 쪽)을 골라
    켜기 뒤 같은 방향으로 180도를 더 돌고, 홈 관절 이동에서 다시 360도 반대로 돌았다 (2026-12-16 실물).
    그래서 항상 꺼진 자세 방향(홈에서 약 90도)을 거쳐 간다:
      켜기: 홈 → 꺼진 방향 → (쥐고 +90) → 놓고 상승 → 꺼진 방향으로 -90 되돌림 → 홈
      끄기: 홈 → 꺼진 방향 → 켜진 방향으로 +90 → (쥐고 -90) → 놓고 상승 → 홈
    반환: (홈에서 손잡이 위까지 자세 목록, 손잡이 위에서 홈 위까지 자세 목록). 마지막 수직 하강·상승은 따로.
    """
    start, end, _ = plan(action)
    neutral = KNOB_OFF[3:]
    up = [*home_x[:2], travel_z, *home_x[3:]]
    go = [up, [*start[:2], travel_z, *neutral]]
    if list(start[3:]) != list(neutral):
        go.append([*start[:2], travel_z, *start[3:]])
    back = []
    if list(end[3:]) != list(neutral):
        back.append([*end[:2], travel_z, *neutral])
    back.append(up)
    return go, back


def preview():
    for action in ("on", "off"):
        start, end, deg = plan(action)
        print(f"[{action}] 잡기 {start}")
        print(f"      돌린 후 {end}  (툴 Z {deg:+g}도)")
        print(f"      손잡이 위 z {start[2] + APPROACH_DZ:g}, 이동 높이 z {start[2] + TRAVEL_DZ:g}")


def parse(argv):
    """['on'|'off', 속도%] 를 읽는다. 잘못되면 (None, None)."""
    if not argv or argv[0] not in ("on", "off"):
        return None, None
    speed = OP_SPEED
    if len(argv) > 1:
        if not argv[1].isdigit() or not 1 <= int(argv[1]) <= 100:
            return None, None
        speed = int(argv[1])
    return argv[0], speed


def main(args=None):
    from rclpy.utilities import remove_ros_args
    argv = remove_ros_args(sys.argv)[1:]
    if argv[:1] == ["--preview"]:
        preview()
        return
    action, op_speed = parse(argv)
    if action is None:
        print("사용법: ros2 run step6_turn_gas_on_off gas_knob on|off [속도 1~100]")
        sys.exit(2)

    rclpy.init(args=args)
    node = rclpy.create_node("gas_knob", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    try:
        from DSR_ROBOT2 import (
            movej, movel, get_current_posx, get_current_posj, check_motion, amovel, amovej,
            task_compliance_ctrl, release_compliance_ctrl,
        )
        from DR_common2 import posj, posx
        import DSR_ROBOT2
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        sys.exit(1)
    log = node.get_logger()

    # Discovery Server 에서는 서비스가 보인 직후 첫 요청의 응답이 사라질 수 있고, DSR_ROBOT2 는 응답을 시간 제한 없이
    # 기다려서 그대로 멈춘다 (2026-12-16 launch 에서 시작 직후 멈춤). 쓰는 서비스가 모두 보일 때까지 기다린 뒤 1초 쉬고 시작한다.
    for cli in (DSR_ROBOT2._ros2_set_robot_mode, DSR_ROBOT2._ros2_set_current_tool, DSR_ROBOT2._ros2_set_current_tcp,
                DSR_ROBOT2._ros2_get_current_tool, DSR_ROBOT2._ros2_get_current_tcp,
                DSR_ROBOT2._ros2_change_operation_speed, DSR_ROBOT2._ros2_movej, DSR_ROBOT2._ros2_movel,
                DSR_ROBOT2._ros2_get_current_posx, DSR_ROBOT2._ros2_task_compliance_ctrl,
                DSR_ROBOT2._ros2_release_compliance_ctrl, DSR_ROBOT2._ros2_get_robot_mode,
                DSR_ROBOT2._ros2_check_motion, DSR_ROBOT2._ros2_get_current_posj):  # 도착 확인용 (HMI STOP/START)
        while not cli.wait_for_service(timeout_sec=1.0):
            log.info(f"서비스 기다리는 중 {cli.srv_name} ...")
    time.sleep(1.0)

    # ---------------------------------------------------- 제어기 설정 요청 (시간 제한 + 재시도)
    # DSR_ROBOT2 의 set_robot_mode / set_tool / set_tcp / change_operation_speed 는 응답을 시간 제한 없이 기다린다.
    # Discovery Server 에서 응답이 사라지면 그대로 멈춘다 (2026-12-16 launch 에서 수동 모드로 바뀐 채 멈춤).
    # 이 요청들은 같은 값을 다시 보내도 결과가 같으므로 5초 안에 응답이 없으면 최대 3번까지 다시 보낸다.
    # (이동 명령 movel / movej 는 다시 보내면 안 되므로 그대로 DSR_ROBOT2 를 쓴다)
    from dsr_msgs2.srv import (ChangeOperationSpeed, GetCurrentTcp, GetCurrentTool, GetRobotMode,
                               SetCurrentTcp, SetCurrentTool, SetRobotMode)

    def ctrl_call(client, request, what):
        for attempt in range(3):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if future.done() and future.result() is not None:
                return future.result()
            client.remove_pending_request(future)
            log.warn(f"{what}: 5초 안에 응답 없음, 다시 보냄 ({attempt + 1}/3)")
            time.sleep(1.0)  # 2026-12-18 cha: 바로 다시 보내면 밀린 드라이버에 요청만 더 쌓인다
        raise RuntimeError(f"{what}: 응답 없음 (bringup PC / 네트워크 설정 확인) - 움직이기 전에 중단")

    def set_mode(mode):
        name = "수동" if mode == 0 else "자동"
        if not ctrl_call(DSR_ROBOT2._ros2_set_robot_mode, SetRobotMode.Request(robot_mode=mode), f"{name} 모드 전환").success:
            raise RuntimeError(f"{name} 모드 전환 실패")
        for _ in range(20):
            if ctrl_call(DSR_ROBOT2._ros2_get_robot_mode, GetRobotMode.Request(), "운전 모드 조회").robot_mode == mode:
                return
            time.sleep(0.25)
        raise RuntimeError(f"{name} 모드 전환 미확인")

    def setup_tool_tcp():
        set_mode(0)                                    # Tool/TCP 설정은 수동 모드에서만 받아줌
        if not ctrl_call(DSR_ROBOT2._ros2_set_current_tool, SetCurrentTool.Request(name=TOOL_NAME), "Tool 설정").success:
            raise RuntimeError(f"Tool '{TOOL_NAME}' 설정 실패")
        if not ctrl_call(DSR_ROBOT2._ros2_set_current_tcp, SetCurrentTcp.Request(name=TCP_NAME), "TCP 설정").success:
            raise RuntimeError(f"TCP '{TCP_NAME}' 설정 실패")
        set_mode(1)
        tool_now = ctrl_call(DSR_ROBOT2._ros2_get_current_tool, GetCurrentTool.Request(), "Tool 조회").info
        tcp_now = ctrl_call(DSR_ROBOT2._ros2_get_current_tcp, GetCurrentTcp.Request(), "TCP 조회").info
        log.info(f"tool = '{tool_now}', tcp = '{tcp_now}'")
        if tool_now != TOOL_NAME or tcp_now != TCP_NAME:
            raise RuntimeError(f"Tool/TCP 설정 실패 (tool='{tool_now}', tcp='{tcp_now}') - 움직이기 전에 중단")

    def set_speed(speed):
        if not ctrl_call(DSR_ROBOT2._ros2_change_operation_speed, ChangeOperationSpeed.Request(speed=speed),
                         "전체 속도 설정").success:
            raise RuntimeError(f"속도 {speed}% 설정 실패 - 움직이기 전에 중단")

    # 이동이 거부되면(도달 불가 등) 다음 명령으로 넘어가지 않고 그 자리에서 중단
    _movel_raw, _movej_raw = movel, movej

    # HMI STOP(일시정지)이 걸리면 movel/movej 가 목표 도착 전에 돌아와 다음 동작으로 넘어간다 (step2 2026-12-16 실기).
    # → 목표에 실제로 도착할 때까지 기다린다. START 로 다시 움직이면 이어서 진행, 오래 멈춰 있으면 중단.
    # 손목만 도는 이동(위치 같음)이 있어 자세 각도도 본다 (B = 180 에서는 A, C 값이 다르게 나와도 같은 자세라 회전 행렬로 비교).
    ARRIVE_MM, ARRIVE_DEG = 1.0, 0.5
    IDLE_GIVE_UP = 60.0     # 안 움직이는데 도착 못 한 채 이만큼 지나면 중단 (비상정지 등)

    def zyz(a, b, c):
        import math
        a, b, c = (math.radians(v) for v in (a, b, c))
        ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
        return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
                [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
                [-sb * cc, sb * sc, cb]]

    def angle_between(p, q):
        import math
        r, s = zyz(*p[3:6]), zyz(*q[3:6])
        trace = sum(r[i][k] * s[i][k] for i in range(3) for k in range(3))
        return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1) / 2))))

    def wait_arrival(target, joint):
        sent = time.time()
        moved = False
        idle_since = None
        warned = False
        while True:
            if joint:
                now = get_current_posj()
                gap = max(abs(a - b) for a, b in zip(now, target))
                arrived = gap <= ARRIVE_DEG
            else:
                now = get_current_posx()[0]
                gap = max(abs(a - b) for a, b in zip(now[:3], target[:3]))
                turn = angle_between(now, target)
                arrived = gap <= ARRIVE_MM and turn <= ARRIVE_DEG
                gap = max(gap, turn)
            if arrived:
                return
            moving = check_motion() != 0
            moved = moved or moving
            if not moving and not moved and time.time() - sent < 1.5:
                pass                         # 비동기 이동 명령 직후: 아직 출발 전
            elif not moving:                 # 멈춰 있는데 도착 못 함 = 일시정지 또는 정지됨
                idle_since = idle_since or time.time()
                if not warned:
                    log.warn(f"목표 도착 전 정지 (남은 {gap:.1f}) - START 하면 이어서 진행")
                    warned = True
                if time.time() - idle_since > IDLE_GIVE_UP:
                    raise RuntimeError(f"목표 미도달 · 정지됨 - 그 자리에서 중단: {[round(v, 1) for v in target]}")
            else:
                idle_since = None            # START 로 다시 움직이는 중
            time.sleep(0.25)  # 2026-12-18 cha: 0.1 → 0.25 (조회 2개씩, 드라이버에 몰리지 않게)

    # 2026-12-17 HMI: 도착을 기다리는 이동은 비동기(amovel/amovej)로 보낸다. 동기 이동은 끝날 때까지 드라이버를 붙잡아
    # 그동안 제어권·상태 신호와 HMI STOP(일시정지)까지 멈췄다 (가스 켜기 실기). 도착 확인은 wait_arrival 이 한다.
    # 도착을 기다리지 않는 순응제어 이동(arrive=False)만 예전처럼 동기로 보낸다.
    motion_sent = [False]   # 2026-12-18 cha: 팔 이동 명령을 하나라도 보냈는지 (안 보냈으면 실패 시 종료 코드 3)

    def movel(pos, arrive=True, **kw):
        motion_sent[0] = True
        if (amovel if arrive else _movel_raw)(pos, **kw) != 0:
            raise RuntimeError(f"직선 이동 실패 - 그 자리에서 중단: {[round(v, 1) for v in pos]}")
        if arrive:
            wait_arrival(list(pos), joint=False)

    def movej(pos, **kw):
        motion_sent[0] = True
        if amovej(pos, **kw) != 0:
            raise RuntimeError(f"관절 이동 실패 - 그 자리에서 중단: {[round(v, 1) for v in pos]}")
        wait_arrival(list(pos), joint=True)

    grip_node = rclpy.create_node("gas_knob_gripper")
    grip_cli = grip_node.create_client(SetCommand, GRIPPER_SERVICE)

    def gripper(cmd):
        if not grip_cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"{GRIPPER_SERVICE} 서비스가 없습니다 (bringup 의 OnRobotRGControllerServer 확인)")
        req = SetCommand.Request()
        req.command = cmd
        fut = grip_cli.call_async(req)
        rclpy.spin_until_future_complete(grip_node, fut, timeout_sec=10.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError(f"그리퍼 명령 실패: {cmd}")

    def open_gripper():
        gripper(OPEN_CMD)
        time.sleep(GRIP_WAIT)

    def prepare_gripper():
        """45 mm 로 열고 힘을 0 → 2.5 N x FORCE_STEPS 로 맞춤 (힘은 드라이버에 남아 있어 매번 다시)."""
        open_gripper()
        for _ in range(16):
            gripper("d")
        for _ in range(FORCE_STEPS):
            gripper("i")
        log.info(f"그리퍼 준비: 열기 45 mm, 힘 {FORCE_STEPS * 2.5:g} N")

    start, end, deg = plan(action)
    travel_z = start[2] + TRAVEL_DZ
    above = [*start[:2], start[2] + APPROACH_DZ, *start[3:]]
    home = posj(*HOME_J)
    complied = False
    try:
        setup_tool_tcp()
        prepare_gripper()                                # 서비스가 없으면 움직이기 전에 중단
        set_speed(op_speed)
        log.info(f"가스 {'켜기' if action == 'on' else '끄기'} · 전체 속도 {op_speed}%")

        movej(home, vel=VEL_J, acc=ACC_J)
        home_x = get_current_posx()[0]
        go, back = route(action, home_x, travel_z)
        log.info(f"home 에서 수직 상승 -> 이동 높이 z {travel_z:.1f}")
        movel(posx(*go[0]), vel=VEL_SLOW, acc=ACC_SLOW)
        log.info("손잡이 위로 수평 이동 (손목은 꺼진 손잡이 방향으로)")
        movel(posx(*go[1]), vel=VEL_MOVE, acc=ACC_MOVE)
        for pose in go[2:]:
            log.info("이동 높이에서 손목만 켜진 손잡이 방향으로 +90도")
            movel(posx(*pose), vel=VEL_WRIST, acc=ACC_WRIST)
        movel(posx(*above), vel=VEL_SLOW, acc=ACC_SLOW)
        log.info(f"손잡이로 수직 하강 {start}")
        movel(posx(*start), vel=VEL_KNOB, acc=ACC_KNOB)

        gripper(GRIP_CMD)
        time.sleep(GRIP_WAIT)
        log.info("쥐기 완료 -> 순응제어 ON")
        task_compliance_ctrl(COMPLIANCE_STX)
        complied = True
        time.sleep(0.3)
        log.info(f"툴 Z {deg:+g}도 회전")
        movel(posx(*end), arrive=False, vel=VEL_TURN, acc=ACC_TURN)  # 순응제어 중엔 손잡이에 막혀 정확히 도착 안 할 수 있음
        open_gripper()
        release_compliance_ctrl()
        complied = False
        time.sleep(0.3)

        cur = get_current_posx()[0]                     # 순응제어로 살짝 밀렸을 수 있어 현재 위치에서 수직 상승
        movel(posx(cur[0], cur[1], travel_z, *end[3:]), vel=VEL_SLOW, acc=ACC_SLOW)
        for pose in back[:-1]:
            log.info("이동 높이에서 손목을 돌린 만큼 되돌림 (-90도, 꺼진 손잡이 방향)")
            movel(posx(*pose), vel=VEL_WRIST, acc=ACC_WRIST)
        log.info("이동 높이로 home 위까지 간 뒤 수직으로 내려가 home 복귀")
        movel(posx(*back[-1]), vel=VEL_MOVE, acc=ACC_MOVE)
        movel(posx(*home_x), vel=VEL_SLOW, acc=ACC_SLOW)
        movej(home, vel=VEL_J, acc=ACC_J)
        log.info("완료")
    except KeyboardInterrupt:
        log.info("중단됨")
        failed = True
        motion_sent[0] = True   # 사람이 멈춘 것은 자동으로 다시 하지 않는다
    except RuntimeError as e:
        log.error(str(e))
        failed = True
    else:
        failed = False
    finally:
        if complied:
            release_compliance_ctrl()
        grip_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        # 종료 코드 1: 연속 실행(launch)이 실패를 알고 다음 단계를 시작하지 않게 한다.
        # 종료 코드 3 (2026-12-18 cha): 팔을 움직이는 명령을 아직 하나도 보내지 않은 채 실패 (대개 드라이버 통신).
        #   launch 가 드라이버 응답을 기다렸다가 이 단계를 처음부터 다시 실행한다 (다시 해도 안전).
        sys.exit(1 if motion_sent[0] else 3)


if __name__ == "__main__":
    main()
