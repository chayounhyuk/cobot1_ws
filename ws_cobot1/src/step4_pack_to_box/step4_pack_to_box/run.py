"""step4 실행: 송곳을 쥔 채 판 T1 의 공 4개를 하나씩 찍어 포장대로 옮기고, 끝나면 송곳을 거치대에 반납한다.

    ros2 run step4_pack_to_box pack_to_box                  칸마다, 포장대 하강 전, 반납 전에 Enter (기본, 추천)
    ros2 run step4_pack_to_box pack_to_box --no-step        Enter 없이 연속
    ros2 run step4_pack_to_box pack_to_box --cells T1-0     일부 칸만
    ros2 run step4_pack_to_box pack_to_box --no-return      송곳 반납 안 함 (쥔 채 끝남)
    ros2 run step4_pack_to_box pack_to_box --return-only    송곳 반납만 (거치대 안에서 멈춘 상태면 그 자리에서 열고 홈으로)
    ros2 run step4_pack_to_box pack_to_box --preview        로봇 연결 없이 DRL 미리보기
    ros2 run step4_pack_to_box pack_to_box --check          로봇 이동 없이 MID_J 기준 경로 검사만 (결과 저장)

시작 조건: 펜던트 자동 모드, 송곳을 쥔 상태, 송곳 끝 Z 250 이상. step3 끝 자세(MID_J)에서 시작하는 게 기본.
TCP/Tool 이 Skewer / Skewer_Weight 가 아니면 수동 모드에서 바꾸고 자동으로 돌아온다.
시작 전에 경로를 제어기 역기구학으로 검사한다 (관절 한계·급변·특이점, 장애물 충돌은 아님).
경로 구간마다 처음 한 번만 검사하고 결과를 저장한다. 같은 구간은 칸 조합이 달라도 다시 검사하지 않는다.
포장대에서 후퇴하는 동안 힘 값을 기록해 logs/ 에 저장하고 요약을 보여준다.
Ctrl+C 는 로봇을 멈추지 않는다. 멈출 때는 펜던트 / 비상정지.
"""
import argparse
import json
import math
import os
import time

from . import config as c
from . import drl

LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "logs")
SPACE_TOL = 10.0   # 기록 관절각과 역기구학 해의 관절별 허용 차이(도)
CACHE_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "config", "preflight_cache.json")
CACHE_VERSION = 2  # 검사 방식(follow 등)을 바꾸면 올린다. 경로 자세가 같으면 코드를 고쳐도 그대로 둔다


# ---------------------------------------------------------------- 검사
def choose_space(robot, poses, names):
    """기록한 자세들의 팔 자세 해(solution space). 모두 같아야 직선 이동으로 이어갈 수 있다."""
    from step3_flip_with_awl.roll.runner import ikin
    spaces = set()
    for name in names:
        posx, posj = poses[name]
        best = None
        for space in range(8):
            try:
                angles = ikin(robot, posx, space)
            except SystemExit:
                continue
            diff = max(abs(math.remainder(a - r, 360)) for a, r in zip(angles, posj))
            if best is None or diff < best[0]:
                best = (diff, space)
        if best is None or best[0] > SPACE_TOL:
            raise SystemExit(f"{name}: 기록한 관절각과 맞는 팔 자세 해가 없습니다.")
        spaces.add(best[1])
    if len(spaces) != 1:
        raise SystemExit(f"기록 자세들의 팔 자세 종류가 서로 다릅니다 {sorted(spaces)}. 직선 이동으로 이어갈 수 없습니다.")
    return spaces.pop()


def plan_jobs(pose, cells, poses, do_return):
    """현재 자세에서 시작하는 칸별 프로그램과 검사할 구간 목록.

    jobs: [(종류, 계획, 시작 구간들)]. checks: [(종류, 이름, 구간들)] 종류 "walk" = 이어서 검사,
    "branch" = 그 자리에서 갈라지는 경우만 따로 검사 (힘 정지 직후 상승). checks[0] 은 현재 자세에서 첫 목적지까지.
    """
    jobs, checks, here = [], [], tuple(pose)
    for name in cells:
        p = c.cell_plan(name, poses)
        start = c.travel(here, p.pick, c.SAFE_Z)
        checks.append(("walk", name, start))
        checks.append(("branch", name, [("힘 정지 후 상승", p.pick, c.with_z(p.pick, p.carry_z))]))
        checks.append(("walk", name, [("꽂기", p.pick, p.insert), ("상승", p.insert, p.lift),
                                      ("포장대 위로", p.lift, p.box_above), ("포장대 하강", p.box_above, p.box),
                                      ("Z 내림", p.box, p.drop), ("후퇴", p.drop, p.out), ("상승", p.out, p.clear)]))
        jobs.append(("cell", p, start))
        here = p.clear
    if do_return:
        h = c.holder_plan()
        start = c.travel(here, h.above, c.SAFE_Z)
        checks.append(("walk", "반납", start))
        checks.append(("walk", "반납", [("거치대 하강", h.above, h.tip), ("상승", h.tip, h.above),
                                       ("홈 위로", h.above, c.grip_to_skewer(h.home_above))]))
        jobs.append(("return", h, start))
    return jobs, checks


def _hash(data):
    import hashlib
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()[:16]


def _checks_setting():
    from step3_flip_with_awl.common import settings
    return [CACHE_VERSION, settings.LIMITS, settings.MARGIN, settings.MAX_CHANGE, settings.STEP, settings.ANGLE_STEP]


def segment_key(kind, stages, space):
    """검사 구간 하나의 이름표: 구간의 시작·끝 자세(1 mm·1도로 반올림), 팔 자세 해, 검사 설정.

    좌표나 동작 설정(꽂는 깊이 등)이 바뀌면 구간 자세가 달라져 그 구간만 다시 검사한다. 코드를 고쳐도 경로가 같으면
    이름표가 같아 저장된 결과를 쓴다. 칸 조합(count, --cells)이 달라도 같은 구간이면 다시 쓴다.
    """
    rounded = [[name, [round(v) for v in before], [round(v) for v in goal]] for name, before, goal in stages]
    return _hash({"kind": kind, "space": space, "stages": rounded, "checks": _checks_setting()})


def load_cache():
    try:
        with open(CACHE_FILE, encoding="utf-8") as f:
            cache = json.load(f)
    except (OSError, ValueError):
        cache = {}
    if "segments" not in cache:          # 예전 형식(칸 조합 단위)은 버린다
        cache = {"segments": {}, "spaces": {}}
    return cache


def save_cache(cache):
    tmp = CACHE_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cache, f, ensure_ascii=False, indent=1)
    os.replace(tmp, CACHE_FILE)


def same(a, b, tol=0.5):
    return a is not None and b is not None and max(abs(x - y) for x, y in zip(a, b)) <= tol


def preflight(robot, joints, pose, cells, poses, do_return, *, use_cache=True):
    """경로 검사 (제어기 역기구학, 관절 한계·급변·특이점). 칸별 프로그램을 돌려준다.

    경로를 구간(칸으로 가기, 칸 안 동작, 반납 등)으로 나눠 구간마다 통과 결과를 config/preflight_cache.json 에 저장한다.
    같은 구간을 같은 관절각(0.5도 이내)에서 시작하면 다시 검사하지 않는다. 그래서
      - 한 번 돌려 본 경로는 칸 개수·순서를 바꿔도, 코드를 고쳐도 바로 시작한다
      - 좌표를 다시 찍거나 꽂는 깊이 같은 동작 값을 바꾸면 바뀐 구간만 다시 검사한다
    """
    from step3_flip_with_awl.common.checks import limits
    from step3_flip_with_awl.pick.config import HOME
    from step3_flip_with_awl.roll.runner import follow
    jobs, checks = plan_jobs(pose, cells, poses, do_return)
    cache = load_cache() if use_cache else {"segments": {}, "spaces": {}}
    spaces = set()
    for name in list(cells) + ["BOX"]:          # 기록 자세마다 팔 자세 해를 저장 (칸 조합과 무관)
        key = _hash({"pose": poses[name], "checks": _checks_setting()})
        if key not in cache["spaces"]:
            cache["spaces"][key] = choose_space(robot, poses, [name])
        spaces.add(cache["spaces"][key])
    if len(spaces) != 1:
        raise SystemExit(f"기록 자세들의 팔 자세 종류가 서로 다릅니다 {sorted(spaces)}. 직선 이동으로 이어갈 수 없습니다.")
    space = spaces.pop()
    current_j = list(joints)
    reused = fresh = 0
    for kind, label, stages in checks:
        key = segment_key(kind, stages, space)
        known = cache["segments"].setdefault(key, [])
        end = next((e for s, e in known if same(current_j, s)), None)
        if end is None:
            if fresh == 0:
                print("경로 검사: 처음 가는 구간 검사 중 (구간마다 수 초~수십 초, 통과하면 저장)")
            end = list(current_j)
            for stage, before, goal in stages:
                end = follow(robot, space, end, before, goal, f"{label} {stage}")
            known.append([[round(v, 3) for v in current_j], [round(v, 3) for v in end]])
            del known[:-5]
            fresh += 1
        else:
            reused += 1
        if kind == "walk":
            current_j = list(end)
    if do_return:
        limits(HOME)
    if use_cache:
        save_cache(cache)
    print(f"경로 검사 통과 · 팔 자세 해 {space} · 저장된 구간 {reused}개 사용, 새로 검사 {fresh}개 "
          "(관절 한계·급변·특이점. 장애물 간섭은 직접 확인)")
    return jobs


# ---------------------------------------------------------------- 실행 · 기록
class ForceLog:
    """DRL 실행 중 PC 에서 힘(Base X·Y·Z)과 송곳 끝 좌표를 계속 읽어 저장한다 (감시 전용, 실패는 무시)."""

    def __init__(self, robot):
        self.robot = robot
        self.rows = []
        self.begin = time.monotonic()

    def sample(self, phase):
        from dsr_msgs2.srv import GetCurrentPosx, GetToolForce
        try:
            force = list(self.robot.call(GetToolForce, "aux_control/get_tool_force", ref=0).tool_force[:3])
            pos = list(self.robot.call(GetCurrentPosx, "aux_control/get_current_posx",
                                       ref=0).task_pos_info[0].data[:6])
        except (SystemExit, AttributeError, IndexError, TypeError):
            time.sleep(0.05)
            return
        self.rows.append({"t": round(time.monotonic() - self.begin, 3), "phase": phase,
                          "pos": [round(v, 2) for v in pos], "f": [round(v, 2) for v in force]})

    def save(self):
        if not self.rows:
            return None
        os.makedirs(LOG_DIR, exist_ok=True)
        path = os.path.join(LOG_DIR, time.strftime("force_%Y%m%d_%H%M%S.json"))
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"note": "f = 툴 외력 Base X,Y,Z (N), pos = 송곳 끝 Base", "rows": self.rows},
                      f, ensure_ascii=False, indent=1)
        return path


def segment(rows, start, ax, length):
    """start 에 도착한 뒤 start + ax 방향 직선 위(0 ~ length mm)에 있는 표본만 (거리, 축 방향 ΔF, |ΔF|)."""
    out, ref = [], None
    started = False
    for row in rows:
        d = [row["pos"][k] - start[k] for k in range(3)]
        s = sum(d[k] * ax[k] for k in range(3))
        off = math.sqrt(max(0.0, sum(v * v for v in d) - s * s))
        if not started:
            started = math.dist(row["pos"][:3], start[:3]) < 0.5
            if not started:
                continue
        if off > 1.5 or s < -0.5 or s > length + 0.5:
            if out:
                break
            continue
        if ref is None:
            ref = row["f"]
        df = [row["f"][k] - ref[k] for k in range(3)]
        out.append((s, sum(df[k] * ax[k] for k in range(3)), math.sqrt(sum(v * v for v in df))))
    return out


def report_insert(log, p):
    rows = [r for r in log.rows if r["phase"] in (f"{p.name} 꽂기", p.name)]
    seg = segment(rows, p.pick, c.axis(p.pick), c.INSERT_MM)
    if not seg:
        print(f"  {p.name} 꽂기 힘: 표본 없음 (펜던트 로그 inserted / FORCE STOP 확인)")
        return
    depth = max(s for s, _, _ in seg)
    peak = max(m for _, _, m in seg)
    print(f"  {p.name} 꽂기: 최대 깊이 {depth:.1f} mm, 최대 |ΔF| {peak:.1f} N (표본 {len(seg)}개)"
          + ("  ← 힘 정지로 덜 꽂혔을 수 있음" if depth < c.INSERT_MM - 1.5 else ""))


def report_release(log, p):
    """후퇴 거리별 송곳 축 방향 힘 변화. 공이 빠질 때 힘이 확 떨어지는지 보려는 것."""
    rows = [r for r in log.rows if r["phase"] in (f"{p.name} 포장", p.name)]
    back = tuple(-v for v in c.axis(p.drop))
    seg = [(s, -f, m) for s, f, m in segment(rows, p.drop, back, c.RELEASE_MM)]   # 힘은 송곳 끝 방향이 +
    if len(seg) < 3:
        print(f"  {p.name} 후퇴 힘: 표본 부족 ({len(seg)}개). 펜던트 로그 'pull force peak' 를 확인하세요.")
        return
    print(f"  {p.name} 후퇴 힘 (송곳 축 방향 ΔF, + = 송곳 끝 쪽으로 당겨짐):")
    for low in range(0, int(c.RELEASE_MM), 2):
        part = [(f, m) for s, f, m in seg if low <= s < low + 2]
        if part:
            f = max(part, key=lambda x: abs(x[0]))[0]
            m = max(x[1] for x in part)
            print(f"    {low:2d}~{low + 2:2d} mm  축 {f + 0.0:+6.1f} N  |ΔF| {m:5.1f} N  {'#' * min(40, int(abs(f) * 4))}")


DRL_SETTLE = 1.0  # s, 앞 DRL 이 끝난 뒤 다음 DRL 을 보내기 전 쉬는 시간
FORCE_SAMPLE_GAP = 0.15  # s, PC 힘 기록 간격 (예전 0 = 쉬지 않음, 0.05, 2026-12-18 cha 0.15: 초당 약 13번 × 2)
_last_drl_end = -1e9


def run_drl(robot, code, log=None, phase=""):
    """DRL 하나를 보내고 끝날 때까지 기다린다. 기다리는 동안 힘을 기록한다. 끝난 뒤 (관절각, 좌표)."""
    from step3_flip_with_awl.common.checks import read_pose
    # 2026-12-17 HMI: 앞 DRL 이 끝나자마자(0.1~0.3초) 다음 DRL 을 보내면 드라이버가 drl_start 에서 멈춘 적이 있다
    # (실기: T1-0 끝 직후 드라이버 무응답 → step4 실패). 앞 프로그램이 끝난 뒤 DRL_SETTLE 초는 쉬고 보낸다.
    global _last_drl_end
    wait = DRL_SETTLE - (time.monotonic() - _last_drl_end)
    if wait > 0:
        time.sleep(wait)
    robot.check_controller()
    robot.start(code)
    begin, last, playing = time.monotonic(), 0.0, False
    while True:
        now = time.monotonic()
        if now - last >= 0.5:  # 2026-12-18 cha: DRL 상태 확인 0.3 → 0.5초
            last = now
            state = robot.call(robot.srv.GetDrlState, "drl/get_drl_state").drl_state
            if state == 0:
                playing = True
            if state in (1, 3) and (playing or now - begin > 5):
                break
            if now - begin > 300:
                raise SystemExit("5분 넘게 끝나지 않음. 로봇 상태를 확인하세요.")
        if log:
            # 2026-12-17 HMI: 쉬지 않고 기록하면 초당 약 470번 x 2 조회가 드라이버에 몰림. 실기에서 긴 DRL 이 끝나는 순간
            # 드라이버가 두 번 멈춤(no-step). 힘 기록은 PC 기록용(보호 정지는 DRL 안에서) → 초당 약 20번으로 줄임.
            log.sample(phase)
            time.sleep(FORCE_SAMPLE_GAP)
        else:
            time.sleep(0.3)  # 2026-12-18 cha: 0.1 → 0.3
    _last_drl_end = time.monotonic()
    if not playing:
        raise SystemExit("실행 상태를 확인하지 못했습니다. DRL 시작 오류 가능")
    return read_pose(robot.call)


def last_alarm(robot):
    """제어기의 마지막 알람 (펜던트 알람과 같은 내용). 읽기 실패면 빈 문자열."""
    try:
        alarm = robot.call(robot.srv.GetLastAlarm, "system/get_last_alarm").log_alarm
        return f"level {alarm.level}, group {alarm.group}, index {alarm.index}, {[p for p in alarm.param if p]}"
    except (SystemExit, AttributeError):
        return ""


def check_arrival(robot, pose, expected, what):
    """DRL 이 끝난 자리가 목표인지. 아니면 DRL 이 중간에 끝난 것 (알람, 정지, 모드 변경 등)."""
    from step3_flip_with_awl.common.geometry import verify
    try:
        verify(pose, expected)
    except SystemExit as error:
        raise SystemExit(
            f"{what}: 로봇 프로그램(DRL)이 목표에 도착하지 않고 끝났습니다 ({error}).\n"
            f"  지금 송곳 끝 {[round(v, 1) for v in pose[:3]]}, 목표 {[round(v, 1) for v in expected[:3]]}\n"
            f"  제어기 마지막 알람: {last_alarm(robot) or '읽지 못함'}  → 펜던트 알람/로그 창도 확인하세요.") from None


def ask(step, text):
    if step and input(f"\n>>> {text} Enter / 여기서 끝내려면 q 후 Enter > ").strip().lower() == "q":
        raise SystemExit("사용자가 중단 (로봇은 지금 자리에 그대로)")


def ensure_tool(robot, tcp, tool):
    """활성 TCP / Tool 이 다르면 바꾼다 (정지 상태에서 수동 → 설정 → 자동)."""
    robot.tcp, robot.tool = tcp, tool
    active = robot.call(robot.srv.GetCurrentTcp, "tcp/get_current_tcp").info
    if active != tcp or robot.active_tool() != tool:
        print(f"TCP/Tool 전환: {active} → {tcp} / {tool}")
        robot.change_tcp()
    robot.check_controller()
    print(f"활성 TCP {tcp} · Tool {tool}")


def run_cell(robot, p, start, log, step):
    from step3_flip_with_awl.common.checks import snapshot
    ask(step, f"{p.name} 공 찍으러 가려면")
    snapshot(robot, start[0][1])
    if not step:
        # 연속 실행: 공 하나를 프로그램 하나로 보내 포장대 위에서 멈췄다 가지 않게 한다.
        _, pose = run_drl(robot, drl.carry(p, start) + drl.release(p), log, p.name)
        check_arrival(robot, pose, p.clear, f"{p.name} 꽂고 포장대에서 빼기")
        report_insert(log, p)
        report_release(log, p)
        print(f"{p.name} 완료. 공이 포장대에 빠졌는지 직접 확인하세요.")
        return
    _, pose = run_drl(robot, drl.carry(p, start), log, f"{p.name} 꽂기")
    check_arrival(robot, pose, p.box_above, f"{p.name} 꽂고 포장대 위로")
    report_insert(log, p)
    ask(step, f"{p.name} 포장대 위 도착. 공이 꽂혀 있으면 내려가서 빼기:")
    snapshot(robot, p.box_above)
    _, pose = run_drl(robot, drl.release(p), log, f"{p.name} 포장")
    check_arrival(robot, pose, p.clear, f"{p.name} 포장대에서 빼기")
    report_release(log, p)
    print(f"{p.name} 완료. 공이 포장대에 빠졌는지 직접 확인하세요.")


def run_return(robot, h, start, log, step):
    from step3_flip_with_awl.common.checks import snapshot
    ask(step, "송곳 반납하러 가려면")
    snapshot(robot, start[0][1])
    _, pose = run_drl(robot, drl.holder_down(h, start), log, "반납")
    if math.dist(pose[:3], h.tip[:3]) > 1.0:
        # 사용자 결정 (2026-12-16): 거치대에 걸려 힘으로 멈추면 더 내려가지 않고 그 자리에서 그리퍼를 연다.
        print(f"! 거치대 바닥 {pose[2] - h.tip[2]:.1f} mm 위에서 힘 정지 (Z {pose[2]:.1f}). 그 자리에서 그리퍼를 엽니다. "
              "송곳이 거치대에 제대로 들어갔는지 확인하세요.")
    release_skewer(robot, h)


def in_holder(pose, h):
    """거치대 안(바로 위 수직선 위, 방향 같음)에서 멈춰 있는지. --return-only 로 이어서 반납할 때."""
    from step3_flip_with_awl.common.geometry import rotation
    angle = math.degrees((rotation(pose).inv() * rotation(h.tip)).magnitude())
    return (math.dist(pose[:2], h.tip[:2]) <= 2.0 and h.tip[2] - 1.0 <= pose[2] < c.SAFE_Z - 1.0
            and angle <= 2.0)


def release_skewer(robot, h):
    """지금 자리에서 그리퍼를 열고 → 수직 상승 → TCP GripperDA_v1 / Tool Weight → 홈."""
    from step3_flip_with_awl.pick.config import GRIP_WAIT, HOME, OPEN_CMD
    robot.check_controller()
    robot.gripper(OPEN_CMD)
    time.sleep(GRIP_WAIT)
    print("그리퍼 열기 45 mm")
    _, pose = run_drl(robot, drl.holder_up(h))
    check_arrival(robot, pose, h.above, "거치대에서 상승")
    ensure_tool(robot, c.GRIP_TCP, c.GRIP_TOOL)
    joints, _ = run_drl(robot, drl.go_home(h))
    if max(abs(a - b) for a, b in zip(joints, HOME)) > 0.5:
        raise SystemExit("홈 도착 미확인")
    print("송곳 반납 완료. 홈 자세, TCP GripperDA_v1 / Tool Weight.")


def check_only(robot, cells, poses, do_return):
    """로봇을 움직이지 않고 step3 끝 자세(MID_J)에서 시작한다고 보고 전체 경로를 검사해 결과를 저장한다."""
    from step3_flip_with_awl.roll.config import MID_J
    from step3_flip_with_awl.roll.runner import tip_pose
    active = robot.call(robot.srv.GetCurrentTcp, "tcp/get_current_tcp").info
    if active != c.TCP:
        raise SystemExit(f"활성 TCP 가 {active!r} 입니다. 역기구학이 활성 TCP 기준이라 {c.TCP} 일 때만 검사합니다 "
                         "(이 옵션은 TCP 를 바꾸지 않음).")
    joints = list(MID_J)
    preflight(robot, joints, tip_pose(robot, joints), cells, poses, do_return)
    print("검사 결과 저장 완료. 이제 MID_J 에서 시작하면 검사 없이 바로 시작합니다. (로봇은 움직이지 않았습니다)")


def connect_and_run(args):
    import rclpy
    from step3_flip_with_awl.common.checks import check_environment, snapshot
    from step3_flip_with_awl.pick.runner import PickRobot
    check_environment()
    poses = c.load_poses()
    cells = [] if args.return_only else args.cells
    rclpy.init(args=[])
    node = rclpy.create_node("step4_pack_to_box", namespace="/dsr01/dsr_controller2")
    robot = PickRobot(node, c.TCP, c.TOOL)
    log = ForceLog(robot)
    if not args.preview:
        robot.warm_up()
    try:
        if robot.call(robot.srv.GetRobotSystem, "system/get_robot_system").robot_system != 0:
            raise SystemExit("실물 제어기 미확인")
        if args.check:
            check_only(robot, cells, poses, not args.no_return)
            return
        robot.set_operation_speed()   # 앞 프로그램이 남긴 전체 속도를 따라가지 않게 (step3 settings.OPERATION_SPEED)
        robot.check_idle()
        if robot.get_mode() != 1:
            raise SystemExit("펜던트를 자동 모드로 바꾼 뒤 다시 실행하세요.")
        ensure_tool(robot, c.TCP, c.TOOL)
        joints, pose = snapshot(robot)
        h = c.holder_plan()
        if args.return_only and in_holder(pose, h):
            # 반납 중 거치대에서 멈춘 상태: 그 자리에서 열고 올라가 홈으로
            from step3_flip_with_awl.roll.runner import follow
            space = choose_space(robot, poses, ["BOX"])
            current = follow(robot, space, joints, pose, h.above, "거치대에서 상승")
            follow(robot, space, current, h.above, c.grip_to_skewer(h.home_above), "홈 위로")
            print(f"거치대 안에서 멈춘 상태 (바닥보다 {pose[2] - h.tip[2]:.1f} mm 위). 검사 통과.")
            ask(not args.no_step, "여기서 그리퍼를 열고 올라가 홈으로 가려면")
            release_skewer(robot, h)
            return
        if pose[2] < c.MIN_START_Z:
            raise SystemExit(f"송곳 끝 Z {pose[2]:.1f} < {c.MIN_START_Z:g}. 펜던트로 송곳을 위로 올린 뒤 다시 실행하세요.")
        print(c.describe())
        jobs = preflight(robot, joints, pose, cells, poses, not args.no_return)
        for kind, plan, start in jobs:
            print(f"\n=== {plan.name if kind == 'cell' else '송곳 반납'} ===")
            (run_cell if kind == "cell" else run_return)(robot, plan, start, log, not args.no_step)
        print("\nstep4 완료.")
    except BaseException:
        print("중간에 멈췄습니다. 재실행 전에 로봇 자세와 공·송곳 상태를 확인하세요.")
        raise
    finally:
        path = log.save()
        if path:
            print(f"힘 기록 저장: {path}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def preview(cells):
    poses = c.load_poses()
    print("오프라인 미리보기 (로봇 연결 없음) · Base / Skewer\n" + c.describe())
    here = None
    for name in cells:
        p = c.cell_plan(name, poses)
        start = c.travel(here or p.above, p.pick, c.SAFE_Z)
        print(f"\n# ===== {name}: 이동 높이 Z {p.carry_z:.1f} =====\n# [1] 꽂고 포장대 위까지\n" + drl.carry(p, start)
              + "# [2] 포장대에서 빼기\n" + drl.release(p))
        here = p.clear
    h = c.holder_plan()
    print("# ===== 송곳 반납 =====\n" + drl.holder_down(h, c.travel(here or h.above, h.above, c.SAFE_Z))
          + "# (PC) 그리퍼 열기 450\n" + drl.holder_up(h) + "# (PC) TCP GripperDA_v1 / Tool Weight\n" + drl.go_home(h))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cells", nargs="+", choices=list(c.ORDER), default=list(c.ORDER), metavar="CELL")
    parser.add_argument("--no-step", action="store_true", help="Enter 없이 연속 실행")
    parser.add_argument("--no-return", action="store_true", help="송곳 반납 안 함")
    parser.add_argument("--return-only", action="store_true", help="송곳 반납만")
    parser.add_argument("--preview", action="store_true", help="로봇 연결 없이 DRL 미리보기")
    parser.add_argument("--check", action="store_true",
                        help="로봇을 움직이지 않고 MID_J 시작 기준 전체 경로 검사만 해서 저장 (활성 TCP Skewer 필요)")
    args = parser.parse_args(argv)
    if args.no_return and args.return_only:
        parser.error("--no-return 과 --return-only 는 같이 쓸 수 없습니다.")
    if args.preview:
        preview([] if args.return_only else args.cells)
    else:
        from step3_flip_with_awl.pick.runner import run_safely   # 2026-12-18 cha: 움직이기 전 실패면 종료 코드 3
        run_safely(lambda: connect_and_run(args))


if __name__ == "__main__":
    main()
