"""RG2 그리퍼 동작: 열기, 잡기, 파지 힘 맞추기, 멈출 때까지 기다리기. 그리퍼가 실제로 움직인다.

2026-12-16 step1 brush_oil/gripper.py에서 옮겼다. 열기와 잡기는 각 step이 함수로 직접 고른다
(예전에는 step1의 열기 폭 30 mm와 비교해 자동으로 구분했다).
  - open_gripper: 덜 열리면 같은 명령을 다시 보낸다(최대 config.OPEN_RESEND_COUNT번).
  - grip: 물체 때문에 넓게 멈추는 것이 정상이라 다시 보내지 않는다.
서비스 통신은 rg2.py가 맡는다. 실물 RG2 폭이 움직이는 도중에 읽힐 수 있어(2026-12-16 27.4 mm 사례) 멈춤을 확인한다.
"""
import time

from . import config, rg2
from .robot_mode import require_ready


def show_status(robot):
    """RG2 서비스가 있는지 확인하고 현재 상태를 출력한다. 그리퍼를 움직이지 않는다."""
    rg2.check_service(robot)
    busy, grip_on, width = rg2.read_status(robot)
    print(f"RG2 상태 · 동작 중 {busy} · 파지 감지 {grip_on} · 폭 {width:.1f} mm")


def wait_still(robot):
    """RG2가 멈출 때까지 기다린 뒤 (파지 감지, 폭 mm)를 반환한다.

    "동작 중"이 꺼져 있고 폭 변화가 GRIPPER_STABLE_MM 이하인 조회가 GRIPPER_STABLE_COUNT번 연속돼야 멈춘 것으로 본다.
    "동작 중" 표시만 믿으면 움직이는 도중의 폭을 읽을 수 있기 때문이다. 시간을 넘기면 중단한다.
    """
    time.sleep(0.5)  # 명령 직후에는 아직 "동작 중"이 켜지지 않았을 수 있다
    begin = time.monotonic()
    last_width = None
    still = 0
    while True:
        busy, grip_on, width = rg2.read_status(robot)
        if not busy and last_width is not None and abs(width - last_width) <= config.GRIPPER_STABLE_MM:
            still += 1
        else:
            still = 0
        if still >= config.GRIPPER_STABLE_COUNT:
            return grip_on, width
        if time.monotonic() - begin > config.GRIPPER_TIMEOUT_SEC:
            raise SystemExit("RG2 동작이 끝나지 않습니다. 재전송하지 않고 중단합니다.")
        last_width = width
        time.sleep(config.GRIPPER_POLL_SEC)


def move_once(robot, width_mm, attempt):
    """폭 명령(0.1 mm 단위 숫자 글자)을 한 번 보낸 뒤 멈출 때까지 기다려 폭(mm)을 반환한다."""
    rg2.send(robot, str(round(width_mm * 10)))
    grip_on, width = wait_still(robot)
    print(f"  RG2 · 파지 감지 {grip_on} · 폭 {width:.1f} mm (요청 {width_mm:g} mm, {attempt}번째)")
    return width


def open_gripper(robot, label, width_mm, tol_mm=None):
    """RG2를 width_mm(mm)로 연다. 실제 폭이 width_mm - tol_mm 미만이면 같은 명령을 다시 보내고, 끝내 모자라면 중단한다.

    tol_mm: 허용 오차(mm). None이면 config.OPEN_TOL_MM(2 mm)을 쓴다.
    """
    if tol_mm is None:
        tol_mm = config.OPEN_TOL_MM
    print(f"[그리퍼] {label}")
    require_ready(robot)
    tries = 1 + config.OPEN_RESEND_COUNT
    for attempt in range(1, tries + 1):
        width = move_once(robot, width_mm, attempt)
        if width >= width_mm - tol_mm:
            return
        if attempt < tries:
            print("  덜 열렸습니다. 같은 열기 명령을 다시 보냅니다.")
    raise SystemExit("그리퍼가 다 열리지 않았습니다. 중단합니다.")


def grip(robot, label, width_mm):
    """RG2를 width_mm(mm) 목표로 닫아 물체를 잡는다. 물체에 막혀 넓게 멈추는 것이 정상이라 다시 보내지 않는다."""
    print(f"[그리퍼] {label}")
    require_ready(robot)
    move_once(robot, width_mm, 1)


def force_up_count(force_n):
    """0 N에서 목표 힘(N)까지 "i"를 몇 번 보낼지 반환한다. 2.5 N 단위의 2.5~40 N이 아니면 중단한다."""
    count = round(force_n / config.FORCE_STEP_N)
    if force_n <= 0 or force_n > config.RG2_MAX_FORCE_N:
        raise SystemExit(f"힘 {force_n:g} N은 맞출 수 없습니다. 2.5 N 단위로 2.5~40 N만 됩니다.")
    if abs(count * config.FORCE_STEP_N - force_n) > 1e-9:
        raise SystemExit(f"힘 {force_n:g} N은 맞출 수 없습니다. 2.5 N 단위로 2.5~40 N만 됩니다.")
    return count


def set_force(robot, label, force_n):
    """RG2 파지 힘을 force_n(N)으로 맞춘다. "d"를 FORCE_DOWN_COUNT번 보내 0 N으로 만든 뒤 "i"를 필요한 만큼 보낸다.

    RG2 서버에는 힘을 숫자로 정하는 명령이 없고 2.5 N씩 바꾸는 "i"/"d"만 있다. 지금 힘은 조회할 수 없다.
    두 명령 모두 마지막에 보낸 폭으로 다시 움직이는 명령도 함께 보내므로, 그리퍼를 연 직후(같은 폭 유지)에만 쓴다.
    """
    print(f"[그리퍼] {label}")
    up_count = force_up_count(force_n)
    commands = ["d"] * config.FORCE_DOWN_COUNT + ["i"] * up_count
    for command in commands:
        rg2.send(robot, command)
        time.sleep(0.1)
    print(f"  힘 명령 전송 · d {config.FORCE_DOWN_COUNT}번(0 N) → i {up_count}번({force_n:g} N) · 실제 힘은 조회 불가")
