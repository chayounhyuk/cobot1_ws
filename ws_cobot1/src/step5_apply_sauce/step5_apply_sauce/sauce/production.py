"""RG2 도포 1회 실행. 모든 구간의 목표를 검사하고 확인된 상태에서만 다음 명령을 보낸다."""
import math
import time

from robot_common import checks
from . import controller, cycle_config as cfg, cycle_motion
from . import new_box_preview as box, real_config


def approve(tuned, home, phases, auto):
    """현장 조건을 표시한다. 자동 모드는 명시적인 --auto --run 요청과 센서 검사로 진행한다."""
    if not auto:
        controller.confirm_empty()
    print("홈 복귀 후 시작" if home else "홈에서 시작")
    print(f"Base 박스 왼쪽 중앙 X {box.EDGE[0]+box.BOX_DX_MM:.2f}, Y {box.EDGE[1]:.2f} mm · 뒤집은 후 -Y 진행")
    print(f"도포 TCP Z {phases[3][2][0][2]:.2f} mm · 통 끝과 음식·박스 간격, 손목과 케이블 여유 확인")
    print(f"RG2 단독 제어 · 다른 제어 비활성 · 서버 힘 {real_config.PROFILES['hold'][1]:g} N 확인")
    if tuned:
        print(f"미검증 가속도 · 이송 {cfg.TRANSFER_A}, 도포 {cfg.STROKE_A} mm/s² · 현장 허용 범위 확인 필요")
    if auto:
        print("자동 1회 · 입력 대기 없이 반납과 후퇴까지 진행합니다. 받침 고정, 통 지지 위치, 개방과 후퇴 공간 확인")
        print("Ctrl+C와 통신 종료는 로봇을 정지시키지 않습니다.")
        return
    controller.confirm("전체 경로와 위 조건을 확인한 경우에만 도포 1회 시작")


def move(robot, code, target, expected, tracker=None):
    """한 구간의 소요 시간과 실제 도착 관절각을 반환한다. 실패 시 재전송하지 않는다."""
    begin = time.monotonic()
    robot.start(code)
    robot.wait_for_finish(target, tracker, timeout_sec=600)  # HMI STOP 이 길어도 실패로 끝나지 않게 120 → 600 (2026-12-17 HMI)
    elapsed = time.monotonic() - begin
    joints, _ = checks.snapshot(robot, target)
    if math.dist(joints, expected) > 1:
        raise SystemExit("구간 종료 관절각 불일치")
    if tracker:
        tracker.update(tracker.stroke.length)
    return joints, elapsed


def apply(robot, hand, start, phases, ends, joints, tuned):
    """파지부터 후퇴까지 동작별 확인을 유지하고 구간별 시간만 요약한다."""
    before = start
    total = 0.0
    for number, (phase, expected) in enumerate(zip(phases, ends, strict=True), 1):
        name, _, goals = phase
        print(f"[{number}/9] {cfg.LABELS[number-1]}", flush=True)
        code = cycle_motion.program(number, before, phase, tuned)
        controller.unchanged(robot, before, joints)
        tracker = hand.prepare(name, before, goals, joints)
        if name is not None:
            controller.unchanged(robot, before, joints)
        hand.check()
        before = goals[-1]
        joints, elapsed = move(robot, code, before, expected, tracker)
        total += elapsed
        print(f"도착 · {elapsed:.1f}초", flush=True)
    return total
