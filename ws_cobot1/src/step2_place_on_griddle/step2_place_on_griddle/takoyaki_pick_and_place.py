"""
타꼬야끼(아이클레이 모형) pick & place  -  그리퍼로 직접 잡는 방식 (직접교시 좌표 사용)

- 바닥에 놓인 타꼬야끼 8개 중 사용자가 입력한 N개를, 도착 칸 8개에 차례대로 옮긴다.
  pick i  ->  place i   (i = 0 ~ N-1)
- 좌표는 직접교시로 저장해 둔 config/takoyaki_taught_poses.json 을 그대로 사용
    pick  i : 손가락을 벌린 채 "닫으면 잡히는" 자세
    place i : 공을 쥔 채 "열면 칸에 들어가는" 자세
- Pick : 이동 높이 → pick 자세 위 → 그리퍼 열기 → 천천히 내려가기 → 쥐기 → 위로
- Place: 이동 높이 → place 자세 위 → (순응제어 ON) 천천히 내려가기 → 놓기 → (순응제어 OFF) → 위로

※ 좌표 단위: mm / deg,  기준: 로봇 base,  TCP: GripperDA_v1
※ 그리퍼: /onrobot/sendCommand 서비스 → bringup 의 OnRobotRGControllerServer 가
  Modbus TCP 로 Compute Box(192.168.1.1)에 전달 (폭 28mm / 45mm, 힘 2.5N)
※ 실물 전용 (Tool/TCP 는 펜던트에 등록된 이름 사용)
※ 실행: ros2 run step2_place_on_griddle takoyaki_pick_and_place [속도%] [--count N]
   --count 를 주면 개수를 묻지 않음 (step2→3→4 연속 실행 launch 용). 실패하면 종료 코드 1
"""
import json
import os
import time

import rclpy
import DR_init

from onrobot_rg_msgs.srv import SetCommand

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# 직접교시 좌표 파일 (pick 8개 4x2 + place 8개)
#   기본: 패키지에 들어 있는 config/takoyaki_taught_poses.json (ws_cobot1/src/step2_place_on_griddle/config/)
#   다른 파일을 쓰려면 환경변수로 지정: export TAKOYAKI_POSES=/경로/takoyaki_taught_poses.json
def _default_poses_file():
    env = os.environ.get("TAKOYAKI_POSES")
    if env:
        return os.path.expanduser(env)
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("step2_place_on_griddle"), "config", "takoyaki_taught_poses.json")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "takoyaki_taught_poses.json")


POSES_FILE = _default_poses_file()

# ---------------------------------------------------------------- Tool / TCP
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v1"

# ---------------------------------------------------------------- 그리퍼
GRIP_WAIT = 1.0                            # 쥐기/놓기 후 대기 (s)
# /onrobot/sendCommand 에 폭을 0.1mm 단위 숫자 문자열로 보냄 (드라이버가 Modbus 로 전달)
#   힘은 명령에 못 넣음. 드라이버가 기억하는 값(시작 40N)을 'd' -2.5N / 'i' +2.5N 으로만 바꿀 수 있음
#   → 시작할 때 'd' 를 16번 보내 0N 으로 내리고 'i' 를 1번 보내 2.5N 으로 맞춤 (3N 은 불가)
FORCE_DOWN_STEPS = 16                      # 40N 에서 2.5N 씩 16번 → 0N
FORCE_UP_STEPS = 1                         # 0N 에서 2.5N 씩 1번 → 2.5N
GRIP_CMD = "280"                           # 쥐기 28mm (2026-12-14 실물에서 결정)
OPEN_CMD = "450"                           # 열기 45mm (공 30mm 양옆 7.5mm 여유, 다른 줄 공에 안 닿음)

# ---------------------------------------------------------------- 속도  [직선 mm/s, 회전 deg/s]
# 2026-12-16 사용자 요청: step3·4 와 비슷한 속도로 (위험한 부분 제외). 전체 속도 30 → 50% (step3·4 와 같은 비율) 로 올리고,
#   이동 높이 이동·홈 관절 이동은 그만큼 빨라지게 두고 (실제 18 → 30 mm/s, step4 이동과 같음),
#   공에 다가가 잡기·들어 올리기와 순응제어 내려놓기는 실제 속도가 예전(30%)과 같도록 값을 0.6 배로 낮춤.
VEL_MOVE, ACC_MOVE = [90, 45], [90, 45]    # 이동 높이에서 이동 (실제 = 값 × 전체 속도%). 예전 [60, 30]  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
VEL_SLOW, ACC_SLOW = [12, 6], [12, 6]      # 잡으러 내려가기 / 들어 올리기 (예전 [20, 10] @30% 와 실제 같은 속도)
VEL_PLACE, ACC_PLACE = [6, 6], [6, 6]      # 판에 내려놓기, 순응제어 중 (예전 [10, 10] @30% 와 실제 같은 속도)
VEL_J, ACC_J = 60, 60                      # 홈 관절 이동 (예전 40)  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
# 전체 속도 비율 (%) = 펜던트 속도 슬라이더와 같은 기능. 모든 동작에 곱해짐
# 실행할 때 숫자를 붙이면 그 값으로: ros2 run step2_place_on_griddle takoyaki_pick_and_place 50
OP_SPEED = 50

# ---------------------------------------------------------------- 높이
PICK_APPROACH_DZ = 80.0   # pick: 교시 자세 80mm 위에서부터 수직으로 천천히 내려감 (다른 공에 안 닿게)
PLACE_APPROACH_DZ = 40.0  # place: 교시 자세 40mm 위에서부터 순응제어로 천천히 내려감
TRAVEL_DZ = 60.0          # 이동 높이 = 교시 좌표 중 가장 높은 z + 이 값

# ---------------------------------------------------------------- 순응제어 (place 할 때)
USE_COMPLIANCE = True
COMPLIANCE_STX = [3000, 3000, 500, 200, 200, 200]   # z 를 낮게 → 닿아도 세게 누르지 않음

def load_poses(log):
    if not os.path.exists(POSES_FILE):
        raise RuntimeError(f"교시 파일이 없습니다: {POSES_FILE}")
    with open(POSES_FILE) as f:
        d = json.load(f)
    missing = [f"{k} {i}" for k in ("pick", "place")
               for i, v in enumerate(d.get(k, [])) if v is None]
    if len(d.get("pick", [])) != 8 or len(d.get("place", [])) != 8 or missing:
        raise RuntimeError(f"교시 파일에 빠진 좌표가 있습니다: {missing} - 좌표 파일을 확인하세요")
    if d.get("tcp") and d["tcp"] != TCP_NAME:
        raise RuntimeError(f"교시할 때 TCP 가 '{d['tcp']}' 였습니다 ('{TCP_NAME}' 이어야 함)")
    log.info(f"교시 좌표 사용: {POSES_FILE} (저장 {d.get('saved_at', '?')})")
    return d


def ask_count(node, max_n):
    while True:
        try:
            raw = input(f"\n옮길 타꼬야끼 개수를 입력하세요 (1~{max_n}, q=종료): ").strip()
        except EOFError:
            return None
        if raw.lower() == "q":
            return None
        if raw.isdigit() and 1 <= int(raw) <= max_n:
            return int(raw)
        node.get_logger().warn(f"'{raw}' 는 잘못된 입력입니다. 1~{max_n} 사이 숫자를 입력하세요.")


def main(args=None):
    import sys
    from rclpy.utilities import remove_ros_args
    argv = remove_ros_args(sys.argv)[1:]
    # 개수를 인자로 주면 묻지 않는다 (launch 처럼 키보드 입력이 없는 연속 실행용): ... --count 4
    count = None
    if "--count" in argv:
        at = argv.index("--count")
        value = argv[at + 1] if at + 1 < len(argv) else ""
        if not value.isdigit():
            print(f"--count 뒤에 개수(숫자)가 필요합니다: {value!r}")
            sys.exit(2)
        count = int(value)
        del argv[at:at + 2]
    op_speed = OP_SPEED
    if argv and argv[0].isdigit():
        op_speed = int(argv[0])
    if not 1 <= op_speed <= 100:
        print(f"속도는 1~100 (%) 이어야 합니다: {op_speed}")
        sys.exit(2)
    rclpy.init(args=args)
    node = rclpy.create_node("takoyaki_pick_and_place", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            movej, movel, get_current_posx, get_current_posj, check_motion, amovel, amovej,
            task_compliance_ctrl, release_compliance_ctrl,
        )
        from DR_common2 import posj, posx
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        return

    log = node.get_logger()

    # ---------------------------------------------------- 이동 명령 확인 (안전장치)
    # 컨트롤러가 이동을 거부하면(예: 팔이 닿지 않는 위치 NOT REACHABLE) 그 자리에 멈춰 있는데,
    # 확인 없이 다음 명령으로 넘어가면 예상 못 한 대각선 경로로 움직임 -> 거부되면 즉시 중단
    _movel_raw, _movej_raw = movel, movej

    # HMI STOP(일시정지)·정지가 걸리면 movel/movej 가 목표 도착 전에 돌아와 다음 단계로 넘어감 (2026-12-16 실기).
    # → 목표에 실제로 도착할 때까지 기다린다. START 로 다시 움직이면 이어서 진행, 오래 멈춰 있으면 중단.
    ARRIVE_MM, ARRIVE_DEG = 1.0, 0.5
    IDLE_GIVE_UP = 60.0     # 안 움직이는데 도착 못 한 채 이만큼 지나면 중단 (비상정지 등)

    def wait_arrival(target, joint):
        sent = time.time()
        moved = False
        idle_since = None
        warned = False
        while True:
            if joint:
                now = get_current_posj()
                gap = max(abs(a - b) for a, b in zip(now, target))
                if gap <= ARRIVE_DEG:
                    return
            else:
                now = get_current_posx()[0]
                gap = max(abs(a - b) for a, b in zip(now[:3], target[:3]))
                if gap <= ARRIVE_MM:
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
            raise RuntimeError(f"직선 이동 실패(도달 불가 등) - 그 자리에서 중단: {[round(v, 1) for v in pos]}")
        if arrive:
            wait_arrival(list(pos), joint=False)

    def movej(pos, **kw):
        motion_sent[0] = True
        if amovej(pos, **kw) != 0:
            raise RuntimeError(f"관절 이동 실패 - 그 자리에서 중단: {[round(v, 1) for v in pos]}")
        wait_arrival(list(pos), joint=True)

    try:
        poses = load_poses(log)
    except (RuntimeError, OSError, ValueError) as e:
        log.error(str(e))
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
    PICK, PLACE = poses["pick"], poses["place"]
    if count is not None and not 1 <= count <= len(PICK):
        log.error(f"--count 는 1~{len(PICK)}: {count}")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)
    travel_z = max(p[2] for p in PICK + PLACE) + TRAVEL_DZ

    grip_node = rclpy.create_node("takoyaki_gripper")
    grip_cli = grip_node.create_client(SetCommand, "/onrobot/sendCommand")

    # Discovery Server 에서는 서비스가 보인 직후 첫 응답이 사라질 수 있고 DSR_ROBOT2 는 시간 제한 없이 기다린다.
    # 쓰는 서비스가 모두 보일 때까지 기다린 뒤 1초 쉬고 시작한다 (예전 0.5초).
    for cli in (DSR_ROBOT2._ros2_movej, DSR_ROBOT2._ros2_movel,
                DSR_ROBOT2._ros2_set_current_tcp, DSR_ROBOT2._ros2_set_current_tool,
                DSR_ROBOT2._ros2_get_current_tcp, DSR_ROBOT2._ros2_get_current_tool,
                DSR_ROBOT2._ros2_set_robot_mode, DSR_ROBOT2._ros2_get_current_posx,
                DSR_ROBOT2._ros2_task_compliance_ctrl, DSR_ROBOT2._ros2_release_compliance_ctrl,
                DSR_ROBOT2._ros2_change_operation_speed, DSR_ROBOT2._ros2_get_robot_mode,
                DSR_ROBOT2._ros2_check_motion, DSR_ROBOT2._ros2_get_current_posj):  # 도착 확인용 (HMI STOP/START)
        while not cli.wait_for_service(timeout_sec=1.0):
            log.info(f"waiting for service {cli.srv_name} ...")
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

    # ---------------------------------------------------- 그리퍼
    def gripper_service(cmd):
        if not grip_cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("/onrobot/sendCommand 서비스가 없습니다 (bringup 의 OnRobotRGControllerServer 와 pymodbus 확인)")
        req = SetCommand.Request()
        req.command = cmd
        fut = grip_cli.call_async(req)
        rclpy.spin_until_future_complete(grip_node, fut, timeout_sec=10.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError(f"그리퍼 명령 실패: {cmd}")

    def prepare_gripper():
        """45mm 로 연 뒤 쥐는 힘을 2.5N 으로 맞춤 (힘은 드라이버에 남아 있어 매번 0 부터 다시)"""
        gripper_service(OPEN_CMD)
        time.sleep(GRIP_WAIT)
        for _ in range(FORCE_DOWN_STEPS):
            gripper_service("d")
        for _ in range(FORCE_UP_STEPS):
            gripper_service("i")
        time.sleep(GRIP_WAIT)
        log.info(f"그리퍼 준비: 열기 {int(OPEN_CMD) / 10:g}mm, 힘 {FORCE_UP_STEPS * 2.5:g}N")

    def grip():
        gripper_service(GRIP_CMD)
        time.sleep(GRIP_WAIT)

    def release():
        gripper_service(OPEN_CMD)
        time.sleep(GRIP_WAIT)

    # ---------------------------------------------------- 이동 도우미
    def go(p, z=None, vel=VEL_MOVE, acc=ACC_MOVE, arrive=True):
        """교시 자세 p 의 x, y, 자세를 그대로 쓰고 높이만 z 로"""
        x, y, pz, a, b, c = p
        movel(posx(x, y, pz if z is None else z, a, b, c), arrive=arrive, vel=vel, acc=acc)

    # 2026-12-17 HMI: 잡기 확인. 못 잡거나 옮기다 떨어뜨리면 그리퍼를 열고 이동 높이에서 기다린 뒤
    # HMI 팝업에서 [다시 잡기] 를 누르면 그 공을 처음부터 다시 집는다. [공정 중단] 이면 GripAbort(RuntimeError) 로 종료.
    def lost(i, text):
        release()
        cur = get_current_posx()[0]
        if cur[2] < travel_z - 1.0:                        # 지금 자리에서 이동 높이까지의 절반만 수직 상승 (동선 줄이기)
            movel(posx(cur[0], cur[1], (cur[2] + travel_z) / 2, *cur[3:]), vel=VEL_SLOW, acc=ACC_SLOW)
        guard.wait_operator(f"타코야키 {i + 1}", text)

    def pick(i):
        p = PICK[i]
        again = False                                      # 잡기 실패 뒤: 공 바로 위에 있으므로 이동 높이로 안 올라감
        while True:
            log.info(f"  Pick  {i}  {[round(v, 1) for v in p]}" + (" (다시 잡기)" if again else ""))
            if not again:
                release()                                  # 45mm 로 벌린 채로 이동
                go(p, travel_z)
            again = True
            go(p, p[2] + PICK_APPROACH_DZ)                 # 공 80mm 위 (수직으로 내려옴)
            go(p, vel=VEL_SLOW, acc=ACC_SLOW)              # 80mm 를 수직으로 천천히 → 교시한 잡는 자세
            grip()                                         # 28mm / 2.5N
            if guard.held() is False:
                lost(i, f"타코야키 {i + 1}번째를 잡지 못했어요. 공을 제자리에 다시 놓고 확인을 누르세요.")
                continue
            go(p, p[2] + PICK_APPROACH_DZ, vel=VEL_SLOW, acc=ACC_SLOW)   # 수직으로 천천히 빠져나옴
            if guard.held() is False:
                lost(i, f"타코야키 {i + 1}번째를 들어 올리다 떨어뜨렸어요. 공을 제자리에 다시 놓고 확인을 누르세요.")
                continue
            go(p, travel_z)
            return

    def carry(i):
        """집은 공을 놓을 칸 위(이동 높이)까지. 가는 동안 떨어뜨렸으면 False."""
        go(PLACE[i], travel_z)
        if guard.held() is False:
            lost(i, f"타코야키 {i + 1}번째를 옮기다 떨어뜨렸어요. 공을 원래 자리에 다시 놓고 확인을 누르세요.")
            return False
        return True

    def place(i):
        p = PLACE[i]
        log.info(f"  Place {i}  {[round(v, 1) for v in p]}")
        go(p, travel_z)
        go(p, p[2] + PLACE_APPROACH_DZ, vel=VEL_SLOW, acc=ACC_SLOW)
        if USE_COMPLIANCE:
            task_compliance_ctrl(COMPLIANCE_STX)
            time.sleep(0.3)
        try:
            go(p, vel=VEL_PLACE, acc=ACC_PLACE, arrive=not USE_COMPLIANCE)  # 교시한 놓는 자세 (순응제어 중엔 밀려서 정확히 도착 안 할 수 있음)
            release()
        finally:
            if USE_COMPLIANCE:
                release_compliance_ctrl()
                time.sleep(0.3)
        cur = get_current_posx()[0]                        # 순응제어로 살짝 밀렸을 수 있어 현재 위치에서 수직 상승
        movel(posx(cur[0], cur[1], travel_z, p[3], p[4], p[5]), vel=VEL_SLOW, acc=ACC_SLOW)

    # ---------------------------------------------------- 실행
    home = posj(0.0, 0.0, 90.0, 0.0, 90.0, 0.0)
    from robot_common.grip_guard import GripGuard
    guard = GripGuard("step2", node)
    try:
        setup_tool_tcp()
        prepare_gripper()                              # 서비스가 없으면 움직이기 전에 중단
        set_speed(op_speed)
        log.info(f"전체 속도 {op_speed}%")
        movej(home, vel=VEL_J, acc=ACC_J)
        home_x = get_current_posx()[0]                 # home 자세의 TCP 위치/자세
        log.info(f"이동 높이 z = {travel_z:.1f}")

        n = count if count is not None else ask_count(node, len(PICK))
        if n is None:
            log.info("종료")
            return

        # home 은 두 판 사이 낮은 곳이라, 먼저 그 자리에서 수직으로 이동 높이까지 올라감
        # (이후 pick/place 사이 이동은 모두 이동 높이에서 수평으로만)
        log.info(f"home 에서 수직 상승 -> 이동 높이 z {travel_z:.1f}")
        movel(posx(home_x[0], home_x[1], travel_z, *home_x[3:]), vel=VEL_SLOW, acc=ACC_SLOW)

        log.info(f"{n}개 옮기기 시작")
        for i in range(n):
            log.info(f"[{i + 1}/{n}] pick {i} -> place {i}")
            pick(i)
            while not carry(i):
                pick(i)
            place(i)

        # 돌아올 때도 이동 높이에서 home 바로 위까지 수평 이동 → 수직으로 내려감
        log.info("완료 - 이동 높이로 home 위까지 간 뒤 수직으로 내려가 home 복귀")
        movel(posx(home_x[0], home_x[1], travel_z, *home_x[3:]), vel=VEL_MOVE, acc=ACC_MOVE)
        movel(posx(*home_x), vel=VEL_SLOW, acc=ACC_SLOW)
        movej(home, vel=VEL_J, acc=ACC_J)              # 같은 자리, 관절값만 정확히 맞춤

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
        guard.close()
        grip_node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
    if failed:
        # 종료 코드 1: 연속 실행(launch)이 실패를 알고 다음 단계를 시작하지 않게 한다.
        # 종료 코드 3 (2026-12-18 cha): 팔을 움직이는 명령을 아직 하나도 보내지 않은 채 실패 (대개 드라이버 통신).
        #   launch 가 드라이버 응답을 기다렸다가 이 단계를 처음부터 다시 실행한다 (다시 해도 안전).
        sys.exit(1 if motion_sent[0] else 3)


if __name__ == "__main__":
    main()
