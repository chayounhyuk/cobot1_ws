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
※ 그리퍼: 실물·가상 모두 /onrobot/sendCommand 서비스. 실물은 bringup 의 OnRobotRGControllerServer 가
  Modbus TCP 로 Compute Box(192.168.1.1)에 전달 (폭 28mm / 45mm, 힘 2.5N)
"""
import json
import math
import os
import time

import rclpy
import DR_init

from onrobot_rg_msgs.srv import SetCommand

from step2_place_on_griddle.takoyaki_rviz_markers import TakoyakiRvizMarkers

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ================================================================ 실행 환경
# "virtual": 에뮬레이터 (그리퍼 = /onrobot/sendCommand 서비스, Tool/TCP 를 코드에서 등록)
# "real"   : 실물      (그리퍼 = /onrobot/sendCommand → Modbus 드라이버, Tool/TCP 는 펜던트에 등록된 이름 사용)
RUN_MODE = "real"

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
# 가상: 에뮬레이터에 같은 이름으로 등록 (값 = 실물 펜던트 값, 2026-12-14 확인)
VIRTUAL_TCP = [0.0, 0.0, 208.4, 0.0, 0.0, 0.0]
VIRTUAL_TOOL_WEIGHT = 1.4                  # kg
VIRTUAL_TOOL_COG = [4.5, 14.8, 19.9]       # mm
VIRTUAL_TOOL_INERTIA = [0.0] * 6

# ---------------------------------------------------------------- 그리퍼
GRIP_WAIT = 1.0                            # 쥐기/놓기 후 대기 (s)
# 실물: /onrobot/sendCommand 에 폭을 0.1mm 단위 숫자 문자열로 보냄 (드라이버가 Modbus 로 전달)
#   힘은 명령에 못 넣음. 드라이버가 기억하는 값(시작 40N)을 'd' -2.5N / 'i' +2.5N 으로만 바꿀 수 있음
#   → 시작할 때 'd' 를 16번 보내 0N 으로 내리고 'i' 를 1번 보내 2.5N 으로 맞춤 (DO 방식 3N 대신)
REAL_FORCE_DOWN_STEPS = 16                 # 40N 에서 2.5N 씩 16번 → 0N
REAL_FORCE_UP_STEPS = 1                    # 0N 에서 2.5N 씩 1번 → 2.5N
# 쥐기 = 폭 28mm (2026-12-14 실물 웹 화면에서 결정)
REAL_GRIP_CMD = "280"                      # 실물: 28mm
VIRTUAL_GRIP_CMD = "0.513"                 # 가상: 손가락 사이 28mm
# 열기 폭 = 45mm (2026-12-14 실물에서 결정: 공 30mm 양옆 7.5mm 여유, 다른 줄 공에 안 닿음)
#   가상: 같은 45mm 가 되도록 손가락 관절 각도로 지정
REAL_OPEN_CMD = "450"                      # 실물: 45mm
VIRTUAL_OPEN_CMD = "0.347"                 # 가상: 손가락 사이 45mm (잡기 전)
VIRTUAL_PLACE_OPEN_CMD = "0.347"           # 가상: 놓을 때도 실물과 같은 45mm

# ---------------------------------------------------------------- 속도  [직선 mm/s, 회전 deg/s]
VEL_MOVE, ACC_MOVE = [60, 30], [60, 30]    # 이동 높이에서 이동
VEL_SLOW, ACC_SLOW = [20, 10], [20, 10]    # 잡으러 내려가기 / 들어 올리기
VEL_PLACE, ACC_PLACE = [10, 10], [10, 10]  # 판에 내려놓기 (순응제어 중)
VEL_J, ACC_J = 30, 30
# 전체 속도 비율 (%) = 펜던트 속도 슬라이더와 같은 기능. 모든 동작에 곱해짐
# 실행할 때 숫자를 붙이면 그 값으로: ros2 run step2_place_on_griddle takoyaki_pick_and_place 50
OP_SPEED = 30

# ---------------------------------------------------------------- 높이
PICK_APPROACH_DZ = 80.0   # pick: 교시 자세 80mm 위에서부터 수직으로 천천히 내려감 (다른 공에 안 닿게)
PLACE_APPROACH_DZ = 40.0  # place: 교시 자세 40mm 위에서부터 순응제어로 천천히 내려감
TRAVEL_DZ = 60.0          # 이동 높이 = 교시 좌표 중 가장 높은 z + 이 값

# ---------------------------------------------------------------- 순응제어 (place 할 때)
USE_COMPLIANCE = True
COMPLIANCE_STX = [3000, 3000, 500, 200, 200, 200]   # z 를 낮게 → 닿아도 세게 누르지 않음

BALL_D = 30.0

# ---------------------------------------------------------------- place 손가락 방향 자동 보정
# 이미 놓인 옆 칸 공에 손가락이 닿지 않도록, 필요한 칸만 손목(툴 Z)을 돌려서 손가락 방향을 바꿈.
# TCP(손가락 중심) 기준 회전이라 공 위치는 그대로. 교시 자세로 충분히 여유가 있으면 돌리지 않음.
AUTO_FINGER_YAW = False   # 2026-12-14: 교시 좌표 그대로 실물 테스트 (True 로 바꾸면 옆 공 피해 손목 자동 회전)
FINGER_THICK = 8.0        # 손가락 두께 (벌어지는 방향, mm)  ※ 실측값으로 바꾸면 더 정확
FINGER_WIDTH = 16.0       # 손가락 폭 (그와 수직 방향, mm)
FINGER_MARGIN = 5.0       # 옆 공과 최소 여유 (mm, 손가락 모양을 근사해서 넉넉하게)
HOLD_WIDTH = 28.0         # 쥐었을 때 손가락 사이
OPEN_WIDTH = 45.0         # 열었을 때 손가락 사이
PLATE_SLOTS = [range(0, 4), range(4, 8)]   # 같은 판에 속한 place 번호


# ---------------------------------------------------------------- 가짜 좌표 (교시 파일이 없을 때, 가상 전용)
def _fake_poses():
    """이전 가정(바닥 2x4 격자, 도착 판 T1/T2 2x2, 손가락 대각선)으로 만든 임시 좌표"""
    pick = []
    for r in range(2):
        for c in range(4):
            pick.append([350.0 + c * 70.0, -280.0 + r * 70.0, 16.6, 0.0, 180.0, -45.0])
    place = []
    order = [(0, 0), (1, 0), (1, 1), (0, 1)]
    for px, py in ((400.0, 160.0), (400.0, 260.0)):
        cx, cy = px + 15.0, py + 15.0
        for i, j in order:
            x, y = px + i * 30.0, py + j * 30.0
            diag = math.degrees(math.atan2(y - cy, x - cx))
            c = (-diag + 90.0) % 180.0 - 90.0
            place.append([x, y, 61.6, 0.0, 180.0, c])
    return {"pick": pick, "place": place}


def _zyz(a, b, c):
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


def finger_axis_deg(pose):
    """손가락이 벌어지는 축(link_6 X)의 base XY 방향"""
    r = _zyz(*pose[3:])
    return math.degrees(math.atan2(r[1][0], r[0][0]))


def finger_clearance(pose, axis_deg, others):
    """손가락(쥔 상태/연 상태 모두)과 옆 공 표면 사이 최소 거리 (XY 평면 근사, mm)"""
    ux, uy = math.cos(math.radians(axis_deg)), math.sin(math.radians(axis_deg))
    vx, vy = -uy, ux
    best = 1e9
    for half in (HOLD_WIDTH / 2.0, OPEN_WIDTH / 2.0):
        for sgn in (1, -1):
            for k in range(5):
                a = half + FINGER_THICK * k / 4.0
                for m in range(-2, 3):
                    b = FINGER_WIDTH / 2.0 * m / 2.0
                    px = pose[0] + sgn * a * ux + b * vx
                    py = pose[1] + sgn * a * uy + b * vy
                    for o in others:
                        best = min(best, math.hypot(px - o[0], py - o[1]) - BALL_D / 2.0)
    return best


def adjust_place_yaw(place):
    """칸마다 (보정 각도, 보정 전 여유, 보정 후 여유) 를 구하고 자세 C 에 보정 각도를 더한 새 목록 반환"""
    out, report = [], []
    for i, p in enumerate(place):
        group = next(g for g in PLATE_SLOTS if i in g)
        others = [place[j] for j in group if j < i]          # 이 칸보다 먼저 놓인 공
        if not others:
            out.append(list(p))
            report.append((i, 0, None, None))
            continue
        base = finger_axis_deg(p)
        before = finger_clearance(p, base, others)
        best = (0, before)
        if before < FINGER_MARGIN:
            for d in sorted(range(-90, 91, 5), key=abs):
                c = finger_clearance(p, base + d, others)
                if c >= FINGER_MARGIN:
                    best = (d, c)
                    break
                if c > best[1]:
                    best = (d, c)
        q = list(p)
        q[5] = p[5] + best[0]          # ZYZ 에서 C 에 더하면 툴 Z 축 기준 회전
        out.append(q)
        report.append((i, best[0], before, best[1]))
    return out, report


def load_poses(log, virtual):
    if os.path.exists(POSES_FILE):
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
    if not virtual:
        raise RuntimeError(f"실물 모드인데 교시 파일이 없습니다: {POSES_FILE}")
    log.warn("교시 파일이 없어 가짜 좌표로 실행합니다 (가상 전용)")
    return _fake_poses()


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
    op_speed = OP_SPEED
    if argv and argv[0].isdigit():
        op_speed = int(argv[0])
    if not 1 <= op_speed <= 100:
        print(f"속도는 1~100 (%) 이어야 합니다: {op_speed}")
        return
    rclpy.init(args=args)
    node = rclpy.create_node("takoyaki_pick_and_place", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            movej, movel, get_current_posx,
            add_tcp, set_tcp, get_tcp, add_tool, set_tool, get_tool, del_tcp, del_tool,
            set_robot_mode, ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            task_compliance_ctrl, release_compliance_ctrl,
            change_operation_speed,
        )
        from DR_common2 import posj, posx
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        return

    log = node.get_logger()
    virtual = RUN_MODE == "virtual"

    # ---------------------------------------------------- 이동 명령 확인 (안전장치)
    # 컨트롤러가 이동을 거부하면(예: 팔이 닿지 않는 위치 NOT REACHABLE) 그 자리에 멈춰 있는데,
    # 확인 없이 다음 명령으로 넘어가면 예상 못 한 대각선 경로로 움직임 -> 거부되면 즉시 중단
    _movel_raw, _movej_raw = movel, movej

    def movel(pos, **kw):
        if _movel_raw(pos, **kw) != 0:
            raise RuntimeError(f"직선 이동 실패(도달 불가 등) - 그 자리에서 중단: {[round(v, 1) for v in pos]}")

    def movej(pos, **kw):
        if _movej_raw(pos, **kw) != 0:
            raise RuntimeError(f"관절 이동 실패 - 그 자리에서 중단: {[round(v, 1) for v in pos]}")
    log.info(f"RUN_MODE = {RUN_MODE}")

    try:
        poses = load_poses(log, virtual)
    except (RuntimeError, OSError, ValueError) as e:
        log.error(str(e))
        node.destroy_node()
        rclpy.shutdown()
        return
    PICK, PLACE = poses["pick"], poses["place"]
    if AUTO_FINGER_YAW:
        PLACE, yaw_report = adjust_place_yaw(PLACE)
        for i, d, before, after in yaw_report:
            if before is None:
                continue
            msg = f"place {i}: 손가락 여유 {before:.1f}mm"
            if d:
                msg += f" -> 손목 {d:+d}도 돌려서 {after:.1f}mm"
            if after < FINGER_MARGIN:
                log.warn(msg + f"  (!! {FINGER_MARGIN:.0f}mm 미만 - 옆 공에 닿을 수 있음, 천천히 확인)")
            else:
                log.info(msg)
    travel_z = max(p[2] for p in PICK + PLACE) + TRAVEL_DZ

    scene_node = rclpy.create_node("takoyaki_rviz_markers")
    scene = TakoyakiRvizMarkers(scene_node, PICK, PLACE, BALL_D, tcp_z=VIRTUAL_TCP[2])
    scene.start()

    grip_node = rclpy.create_node("takoyaki_gripper")
    grip_cli = grip_node.create_client(SetCommand, "/onrobot/sendCommand")

    for cli in (DSR_ROBOT2._ros2_movej, DSR_ROBOT2._ros2_movel,
                DSR_ROBOT2._ros2_set_current_tcp, DSR_ROBOT2._ros2_set_current_tool,
                DSR_ROBOT2._ros2_set_robot_mode,
                DSR_ROBOT2._ros2_change_operation_speed):
        while not cli.wait_for_service(timeout_sec=1.0):
            log.info(f"waiting for service {cli.srv_name} ...")
    time.sleep(0.5)

    # ---------------------------------------------------- 그리퍼
    def gripper_service(cmd):
        if not grip_cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("/onrobot/sendCommand 서비스가 없습니다 (가상: 가상 그리퍼 노드 / 실물: bringup 의 OnRobotRGControllerServer 와 pymodbus 확인)")
        req = SetCommand.Request()
        req.command = cmd
        fut = grip_cli.call_async(req)
        rclpy.spin_until_future_complete(grip_node, fut, timeout_sec=10.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError(f"그리퍼 명령 실패: {cmd}")

    def prepare_gripper():
        """실물: 45mm 로 연 뒤 쥐는 힘을 2.5N 으로 맞춤 (힘은 드라이버에 남아 있어 매번 0 부터 다시)"""
        if virtual:
            return
        gripper_service(REAL_OPEN_CMD)
        time.sleep(GRIP_WAIT)
        for _ in range(REAL_FORCE_DOWN_STEPS):
            gripper_service("d")
        for _ in range(REAL_FORCE_UP_STEPS):
            gripper_service("i")
        time.sleep(GRIP_WAIT)
        log.info(f"그리퍼 준비: 열기 {int(REAL_OPEN_CMD) / 10:g}mm, 힘 {REAL_FORCE_UP_STEPS * 2.5:g}N")

    def grip():
        if virtual:
            gripper_service(VIRTUAL_GRIP_CMD)
        else:
            gripper_service(REAL_GRIP_CMD)
            time.sleep(GRIP_WAIT)

    def release(small=False):
        if virtual:
            gripper_service(VIRTUAL_PLACE_OPEN_CMD if small else VIRTUAL_OPEN_CMD)
        else:
            gripper_service(REAL_OPEN_CMD)
            time.sleep(GRIP_WAIT)

    # ---------------------------------------------------- 이동 도우미
    def go(p, z=None, vel=VEL_MOVE, acc=ACC_MOVE):
        """교시 자세 p 의 x, y, 자세를 그대로 쓰고 높이만 z 로"""
        x, y, pz, a, b, c = p
        movel(posx(x, y, pz if z is None else z, a, b, c), vel=vel, acc=acc)

    def pick(i):
        p = PICK[i]
        log.info(f"  Pick  {i}  {[round(v, 1) for v in p]}")
        release()                                          # 45mm 로 벌린 채로 이동
        go(p, travel_z)
        go(p, p[2] + PICK_APPROACH_DZ)                     # 공 80mm 위 (수직으로 내려옴)
        go(p, vel=VEL_SLOW, acc=ACC_SLOW)                  # 80mm 를 수직으로 천천히 → 교시한 잡는 자세
        grip()                                             # 28mm / 2.5N
        scene.picked(i)
        go(p, p[2] + PICK_APPROACH_DZ, vel=VEL_SLOW, acc=ACC_SLOW)   # 수직으로 천천히 빠져나옴
        go(p, travel_z)

    def place(i):
        p = PLACE[i]
        log.info(f"  Place {i}  {[round(v, 1) for v in p]}")
        go(p, travel_z)
        go(p, p[2] + PLACE_APPROACH_DZ, vel=VEL_SLOW, acc=ACC_SLOW)
        if USE_COMPLIANCE:
            task_compliance_ctrl(COMPLIANCE_STX)
            time.sleep(0.3)
        try:
            go(p, vel=VEL_PLACE, acc=ACC_PLACE)            # 교시한 놓는 자세
            release(small=True)
            scene.placed(i)
        finally:
            if USE_COMPLIANCE:
                release_compliance_ctrl()
                time.sleep(0.3)
        cur = get_current_posx()[0]                        # 순응제어로 살짝 밀렸을 수 있어 현재 위치에서 수직 상승
        movel(posx(cur[0], cur[1], travel_z, p[3], p[4], p[5]), vel=VEL_SLOW, acc=ACC_SLOW)

    # ---------------------------------------------------- Tool / TCP
    def setup_tool_tcp():
        set_robot_mode(ROBOT_MODE_MANUAL)               # Tool/TCP 설정은 수동 모드에서만 받아줌
        if virtual:
            del_tool(TOOL_NAME)                         # 예전 값이 남아 있을 수 있어 지우고 다시 등록
            del_tcp(TCP_NAME)
            add_tool(TOOL_NAME, VIRTUAL_TOOL_WEIGHT, VIRTUAL_TOOL_COG, VIRTUAL_TOOL_INERTIA)
            add_tcp(TCP_NAME, VIRTUAL_TCP)
        set_tool(TOOL_NAME)
        set_tcp(TCP_NAME)
        set_robot_mode(ROBOT_MODE_AUTONOMOUS)
        tool_now, tcp_now = get_tool(), get_tcp()
        log.info(f"tool = '{tool_now}', tcp = '{tcp_now}'")
        if tool_now != TOOL_NAME or tcp_now != TCP_NAME:
            raise RuntimeError(f"Tool/TCP 설정 실패 (tool='{tool_now}', tcp='{tcp_now}') - 움직이기 전에 중단")

    # ---------------------------------------------------- 실행
    home = posj(0.0, 0.0, 90.0, 0.0, 90.0, 0.0)
    try:
        setup_tool_tcp()
        prepare_gripper()                              # 서비스가 없으면 움직이기 전에 중단
        if change_operation_speed(op_speed) != 0:
            raise RuntimeError(f"속도 {op_speed}% 설정 실패 - 움직이기 전에 중단")
        log.info(f"전체 속도 {op_speed}%")
        movej(home, vel=VEL_J, acc=ACC_J)
        home_x = get_current_posx()[0]                 # home 자세의 TCP 위치/자세
        log.info(f"이동 높이 z = {travel_z:.1f}")

        n = ask_count(node, len(PICK))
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
            place(i)

        # 돌아올 때도 이동 높이에서 home 바로 위까지 수평 이동 → 수직으로 내려감
        log.info("완료 - 이동 높이로 home 위까지 간 뒤 수직으로 내려가 home 복귀")
        movel(posx(home_x[0], home_x[1], travel_z, *home_x[3:]), vel=VEL_MOVE, acc=ACC_MOVE)
        movel(posx(*home_x), vel=VEL_SLOW, acc=ACC_SLOW)
        movej(home, vel=VEL_J, acc=ACC_J)              # 같은 자리, 관절값만 정확히 맞춤

    except KeyboardInterrupt:
        log.info("중단됨")
    except RuntimeError as e:
        log.error(str(e))
    finally:
        scene.stop()
        scene_node.destroy_node()
        grip_node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
