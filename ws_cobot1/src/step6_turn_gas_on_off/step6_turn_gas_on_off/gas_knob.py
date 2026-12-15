"""
step6 가스불 켜기 / 끄기 - 가스레인지 손잡이를 그리퍼로 쥐고 J6(툴 Z) 만 90도 돌린다.

실행:  ros2 run step6_turn_gas_on_off gas_knob on  [속도%]
       ros2 run step6_turn_gas_on_off gas_knob off [속도%]
       python3 -m step6_turn_gas_on_off.gas_knob --preview      (로봇 연결 없이 좌표만 출력)

켜기: home → 이동 높이로 수직 상승 → 손잡이 위로 수평 이동 → 45mm 로 벌린 채 수직 하강
      → 쥐기 → (순응제어 ON) 툴 Z +90도 → 놓기 → (순응제어 OFF) → 수직 상승 → home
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
VEL_MOVE, ACC_MOVE = [60, 30], [60, 30]    # 이동 높이에서 이동
VEL_SLOW, ACC_SLOW = [20, 10], [20, 10]    # 손잡이로 내려가기 / 올라오기
VEL_TURN, ACC_TURN = [10, 20], [10, 20]    # 손잡이 돌리기 (회전 20 deg/s)
VEL_J, ACC_J = 30, 30
OP_SPEED = 30                               # 전체 속도 % (실행 인자로 덮어씀)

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
        return

    rclpy.init(args=args)
    node = rclpy.create_node("gas_knob", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            movej, movel, get_current_posx, set_tcp, get_tcp, set_tool, get_tool,
            set_robot_mode, ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            task_compliance_ctrl, release_compliance_ctrl, change_operation_speed,
        )
        from DR_common2 import posj, posx
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        return
    log = node.get_logger()

    # 이동이 거부되면(도달 불가 등) 다음 명령으로 넘어가지 않고 그 자리에서 중단
    _movel_raw, _movej_raw = movel, movej

    def movel(pos, **kw):
        if _movel_raw(pos, **kw) != 0:
            raise RuntimeError(f"직선 이동 실패 - 그 자리에서 중단: {[round(v, 1) for v in pos]}")

    def movej(pos, **kw):
        if _movej_raw(pos, **kw) != 0:
            raise RuntimeError(f"관절 이동 실패 - 그 자리에서 중단: {[round(v, 1) for v in pos]}")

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

    def setup_tool_tcp():
        set_robot_mode(ROBOT_MODE_MANUAL)               # Tool/TCP 설정은 수동 모드에서만
        set_tool(TOOL_NAME)
        set_tcp(TCP_NAME)
        set_robot_mode(ROBOT_MODE_AUTONOMOUS)
        tool_now, tcp_now = get_tool(), get_tcp()
        log.info(f"tool = '{tool_now}', tcp = '{tcp_now}'")
        if tool_now != TOOL_NAME or tcp_now != TCP_NAME:
            raise RuntimeError(f"Tool/TCP 설정 실패 (tool='{tool_now}', tcp='{tcp_now}') - 움직이기 전에 중단")

    start, end, deg = plan(action)
    travel_z = start[2] + TRAVEL_DZ
    above = [*start[:2], start[2] + APPROACH_DZ, *start[3:]]
    home = posj(*HOME_J)
    complied = False
    try:
        setup_tool_tcp()
        prepare_gripper()                                # 서비스가 없으면 움직이기 전에 중단
        if change_operation_speed(op_speed) != 0:
            raise RuntimeError(f"속도 {op_speed}% 설정 실패 - 움직이기 전에 중단")
        log.info(f"가스 {'켜기' if action == 'on' else '끄기'} · 전체 속도 {op_speed}%")

        movej(home, vel=VEL_J, acc=ACC_J)
        home_x = get_current_posx()[0]
        log.info(f"home 에서 수직 상승 -> 이동 높이 z {travel_z:.1f}")
        movel(posx(home_x[0], home_x[1], travel_z, *home_x[3:]), vel=VEL_SLOW, acc=ACC_SLOW)
        log.info("손잡이 위로 수평 이동 (수직 자세로 맞춤)")
        movel(posx(start[0], start[1], travel_z, *start[3:]), vel=VEL_MOVE, acc=ACC_MOVE)
        movel(posx(*above), vel=VEL_SLOW, acc=ACC_SLOW)
        log.info(f"손잡이로 수직 하강 {start}")
        movel(posx(*start), vel=VEL_SLOW, acc=ACC_SLOW)

        gripper(GRIP_CMD)
        time.sleep(GRIP_WAIT)
        log.info("쥐기 완료 -> 순응제어 ON")
        task_compliance_ctrl(COMPLIANCE_STX)
        complied = True
        time.sleep(0.3)
        log.info(f"툴 Z {deg:+g}도 회전")
        movel(posx(*end), vel=VEL_TURN, acc=ACC_TURN)
        open_gripper()
        release_compliance_ctrl()
        complied = False
        time.sleep(0.3)

        cur = get_current_posx()[0]                     # 순응제어로 살짝 밀렸을 수 있어 현재 위치에서 수직 상승
        movel(posx(cur[0], cur[1], travel_z, *end[3:]), vel=VEL_SLOW, acc=ACC_SLOW)
        log.info("이동 높이로 home 위까지 간 뒤 수직으로 내려가 home 복귀")
        movel(posx(home_x[0], home_x[1], travel_z, *home_x[3:]), vel=VEL_MOVE, acc=ACC_MOVE)
        movel(posx(*home_x), vel=VEL_SLOW, acc=ACC_SLOW)
        movej(home, vel=VEL_J, acc=ACC_J)
        log.info("완료")
    except KeyboardInterrupt:
        log.info("중단됨")
    except RuntimeError as e:
        log.error(str(e))
    finally:
        if complied:
            release_compliance_ctrl()
        grip_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
