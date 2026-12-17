"""실물 굴리기(뒤집기) 시험. 송곳을 쥔 상태에서 칸들을 차례로 뒤집는다.

python3 -m step3_flip_with_awl.manual_tests.roll_trial --run [--cells T1-0 T1-1 …] [--step]
TCP 가 다르면 수동 모드에서 Skewer 를 선택하고 자동 모드로 전환한다.
칸마다 현재 자세를 다시 읽고 전체 경로를 검사한 뒤 그 칸의 DRL 을 한 번 전송하고, 경유 자세 도착을 확인한다.
회전 후에는 찌른 높이까지 좌표로 내려오고(힘이 안전값을 넘으면 그 자리에서 정지), 송곳 축으로 후퇴한다.
--step 을 주면 칸마다 Enter 를 눌러야 전송한다. 없으면 검사 통과 즉시 진행한다.
"""
import argparse
import hashlib
import json
import math
import os
import time

from ..roll import config as c
from ..roll import runner as roll
from ..roll.drl import build


class DepthMonitor:
    """실행 중 송곳 끝 Base Z 를 주기적으로 읽어 최저 높이를 기록한다 (힘 감지 정지 높이 확인용).

    PickRobot.wait_for_finish 가 반복마다 collect(초) 를 부른다. 읽기 실패는 무시한다(감시 전용).
    """

    def __init__(self, robot):
        self.robot = robot
        self.lowest = math.inf
        self.end = None

    def collect(self, seconds):
        try:
            result = self.robot.call(self.robot.srv.GetCurrentPosx, "aux_control/get_current_posx", ref=0)
            self.lowest = min(self.lowest, float(result.task_pos_info[0].data[2]))
        except (SystemExit, AttributeError, IndexError, TypeError, ValueError):
            pass
        time.sleep(seconds)


def report_depth(p, lowest):
    """최저 높이로 보호 하강이 끝까지 내려왔는지(done), 안전 힘으로 먼저 멈췄는지(stopped) 판단해 출력한다."""
    if not math.isfinite(lowest):
        print(f"{p.name}: 실행 중 높이를 읽지 못했습니다. 펜던트 로그(reached / SAFETY STOP)로 확인하세요.")
        return "unknown"
    if lowest <= p.bottom[2] + 1.0:
        verdict = "done"
        text = "찌른 높이까지 내려옴 (정상)"
    else:
        verdict = "stopped"
        text = (f"목표보다 {lowest - p.bottom[2]:.1f} mm 위에서 멈춤 → 안전 힘({c.CONTACT_FORCE:g} N) 정지. "
                "공·판을 누르고 있었을 수 있으니 좌표를 확인하세요")
    print(f"{p.name}: 송곳 끝 최저 Z {lowest:.1f} mm (목표 {p.bottom[2]:.1f}) · {text}")
    return verdict


# 칸별 경로 검사 결과 저장 (실물 실행에서만 사용, 테스트는 사용하지 않음).
CACHE_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))),
                          "config", "roll_preflight_cache.json")
CACHE_VERSION = 1  # 검사 방식이나 칸 동작 코드를 바꾸면 올린다 (저장된 결과 무효화)


def cache_key(name):
    """칸 좌표·동작·검사 설정이 하나라도 바뀌면 달라지는 값."""
    from ..common import settings
    data = {"v": CACHE_VERSION, "plan": c.plan(name), "mid": c.MID_J, "safe": c.SAFE_Z, "turn": c.TURN,
            "retract": c.RETRACT_MM, "transit": [c.TRANSIT_MIN_Z, c.TRANSIT_SAMPLES, c.REF_J_TOL],
            "checks": [settings.LIMITS, settings.MARGIN, settings.MAX_CHANGE, settings.STEP, settings.ANGLE_STEP]}
    return name + ":" + hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()[:16]


def _load_cache():
    try:
        with open(CACHE_FILE, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def _save_cache(cache):
    os.makedirs(os.path.dirname(CACHE_FILE), exist_ok=True)
    tmp = CACHE_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cache, f, ensure_ascii=False, indent=1)
    os.replace(tmp, CACHE_FILE)


def cached_preflight(robot, joints, name):
    """칸 경로 검사. 한 번 통과한 칸은 결과를 저장해 두고 다음부터 다시 검사하지 않는다.

    칸 경로(MID_J → 칸 → MID_J)는 시작 자세와 무관하게 같으므로 저장값을 쓴다. 시작 자세에서 MID_J 까지 가는
    관절 이동만 시작 자세에 따라 다르므로, 처음 보는 시작 자세면 그 구간만 검사한다 (몇 초).
    """
    key = cache_key(name)
    cache = _load_cache()
    entry = cache.get(key)
    if entry is None:
        checked = roll.preflight(robot, joints, name)
        entry = {"space": checked.space, "approach_j": list(checked.approach_j),
                 "mid_pose": list(checked.mid_pose), "starts": [list(joints)]}
        cache[key] = entry
        _save_cache(cache)
        return checked
    known = any(max(abs(a - b) for a, b in zip(joints, start)) <= 0.5 for start in entry["starts"])
    if not known:
        roll.limits(joints)
        roll.check_transit(robot, joints, c.MID_J, f"{name} 경유 자세 이동")
        entry["starts"] = (entry["starts"] + [list(joints)])[-10:]
        _save_cache(cache)
    print(f"{name}: 저장된 경로 검사 결과 사용 (좌표·설정 변경 없음)")
    return roll.Checked(c.plan(name), entry["space"], entry["approach_j"], entry["mid_pose"])


def run_cell(robot, name, *, step=False, use_cache=False):
    """현재 자세에서 칸 하나를 검사·전송하고 경유 자세 도착을 확인한다."""
    joints, pose = roll.snapshot(robot)
    checked = cached_preflight(robot, joints, name) if use_cache else roll.preflight(robot, joints, name)
    if step and input(f"\n>>> {name} 시작하려면 Enter / 여기서 끝내려면 q 후 Enter > ").strip().lower() == "q":
        raise SystemExit(f"{name} 전에 사용자가 중단 (로봇은 경유 자세에 그대로)")
    latest, _ = roll.snapshot(robot, pose)
    if math.dist(latest, joints) > 0.2:
        raise SystemExit("검사 중 자세 변경으로 취소")
    try:
        monitor = DepthMonitor(robot)
        robot.start(build(checked.plan, checked.approach_j))
        robot.wait_for_finish(checked.mid_pose, monitor, timeout_sec=None)
        report_depth(checked.plan, monitor.lowest)
        actual, _ = roll.snapshot(robot, checked.mid_pose)
        if max(abs(a - b) for a, b in zip(actual, c.MID_J)) > 1:
            raise SystemExit("경유 관절각 불일치")
    except BaseException:
        print(f"{name} 완료 미확인. 재전송하지 말고 현장 상태를 확인하세요.")
        raise
    print(f"{name} 완료. 실제 뒤집힘과 송곳 분리 여부는 직접 확인하세요. "
          "안전 정지 여부는 펜던트 로그(reached / SAFETY STOP)에도 표시됩니다.")


class SkewerLost(RuntimeError):
    """뒤집는 중 송곳을 떨어뜨렸고 작업자가 [다시 잡기] 를 눌렀다. cells: 다시 할 칸(이 칸부터)."""
    def __init__(self, cells):
        super().__init__("송곳 다시 집기")
        self.cells = cells


def trial(robot, cells=c.ORDER, *, step=False, use_cache=False, grip_check=False):
    """TCP 준비 후 칸들을 차례로 실행한다. 한 칸이라도 실패하면 그 자리에서 멈춘다.

    grip_check (2026-12-17 HMI): 칸마다 끝난 뒤 RG2 잡음 신호를 본다. 떨어뜨렸으면 그리퍼를 열고 HMI 팝업 답을 기다린 뒤
    SkewerLost(이 칸부터) 를 올려 송곳 집기부터 다시 하게 한다.
    """
    roll.prepare_tcp(robot, True)
    roll.describe()
    print(f"실물 굴리기 {len(cells)}칸: {' → '.join(cells)}. Ctrl+C는 로봇을 멈추지 않습니다.")
    guard = None
    if grip_check:
        from robot_common import grip_guard
        guard = grip_guard.make("step3")
    try:
        for index, name in enumerate(cells, 1):
            print(f"\n=== [{index}/{len(cells)}] {name} ===")
            run_cell(robot, name, step=step, use_cache=use_cache)
            if guard and guard.held() is False:
                from ..pick.config import OPEN_CMD, GRIP_WAIT
                import time
                robot.check_controller()
                robot.gripper(OPEN_CMD)
                time.sleep(GRIP_WAIT)
                guard.wait_operator("송곳", f"{name} 칸을 뒤집다 송곳을 떨어뜨렸어요. 송곳을 거치대에 다시 놓고 확인을 누르세요. "
                                    "송곳을 다시 집고 이 칸부터 다시 합니다.")
                raise SkewerLost(list(cells[index - 1:]))
    finally:
        if guard:
            guard.close()
    print("\n모든 칸 완료. 송곳을 쥔 채 경유 자세에서 정지했습니다.")


def main():
    """명시적인 --run 옵션이 있어야 실물 시험 절차에 진입한다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", action="store_true", required=True,
                        help="송곳 고정, 삽입 방향·깊이와 간섭을 미리 확인하세요. 검사 후 실행")
    parser.add_argument("--step", action="store_true", help="칸마다 Enter 를 눌러야 전송")
    roll.add_cells_option(parser)
    args = parser.parse_args()
    roll.connect(lambda robot: trial(robot, args.cells, step=args.step, use_cache=True))


if __name__ == "__main__":
    main()
