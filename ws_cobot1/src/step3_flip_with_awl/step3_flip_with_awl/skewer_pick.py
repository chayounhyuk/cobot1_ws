"""송곳 집기 실행 단계 조립 (step3_run 이 사용). 로봇에 연결하지 않는다."""

from step3_flip_with_awl.pick import drl
from step3_flip_with_awl.pick.config import (
    CLEARANCE_SPEEDS, DEFAULT_CLEARANCE, DEFAULT_LIFT_MM, DEFAULT_SCALE, GRIP_CMD, OPEN_CMD, SPEEDS, target_pose,
)
from step3_flip_with_awl.pick.drl import Step


def build_steps(lift_mm=DEFAULT_LIFT_MM, scale=DEFAULT_SCALE, clearance_speed=DEFAULT_CLEARANCE):
    """Modbus 그리퍼용 실행 단계. 그리퍼는 PC 가 서비스로 움직이므로 DRL 을 그리퍼 동작 앞뒤로 나눈다.

    홈 복귀 → (PC) 열기 + 힘 40 N → XY 접근·정렬·하강 → (PC) 닫기 → 상승.
    여기서는 로봇이 움직이지 않는다.
    """
    if scale not in SPEEDS or clearance_speed not in CLEARANCE_SPEEDS:
        raise ValueError("지원하지 않는 속도입니다.")
    home, xy, align, vertical = SPEEDS[scale]
    target_pose(lift_mm)  # 잘못된 상승 거리는 여기서 거부한다.
    steps = [
        Step("drl", drl.go_home(home, clearance_speed) + drl.home_check_log(), "home"),
        Step("grip", "open", None),
        Step("drl", drl.read_pose() + drl.approach(xy, align) + drl.descend(vertical), "grip"),
        Step("grip", "close", None),
    ]
    if lift_mm != 0:
        steps.append(Step("drl", drl.lift_from_grip(vertical, lift_mm), None))
    return steps


def describe_steps(steps):
    """미리보기: 단계별로 DRL 또는 그리퍼 명령을 보여준다."""
    names = {"open": f"그리퍼 열기 {OPEN_CMD} (45 mm) + 힘 40 N", "close": f"그리퍼 닫기 {GRIP_CMD} (24 mm)"}
    lines = []
    for index, step in enumerate(steps, 1):
        if step.kind == "grip":
            lines.append(f"# [{index}] PC → /onrobot/sendCommand: {names[step.value]}")
        else:
            lines.append(f"# [{index}] DRL (끝나면 확인: {step.check or '최종 목표'})")
            lines.append(step.value.rstrip())
    return "\n".join(lines)
