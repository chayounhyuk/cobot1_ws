"""PICK 실행 파일. 기본은 DRL 미리보기이며 --execute를 지정해야 로봇에 전송한다."""
import argparse

from step3_flip_with_awl.pick import drl
from step3_flip_with_awl.pick.config import (
    CLEARANCE_SPEEDS, DEFAULT_CLEARANCE, DEFAULT_LIFT_MM, DEFAULT_SCALE, GRIP_CMD, OPEN_CMD, P_GRIP, SPEEDS,
    TCP_NAME, target_pose,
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


def parse_options():
    """실행 옵션을 읽고 잘못된 조합은 로봇에 연결하기 전에 거부한다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--timing", action="store_true", help="집기 구간별 시간과 센서 기록 저장")
    parser.add_argument("--clearance-speed", type=int, choices=CLEARANCE_SPEEDS,
                        default=DEFAULT_CLEARANCE, help="첫 수직 이탈 속도(mm/s), 기본 15")
    parser.add_argument("--lift-mm", type=float, default=DEFAULT_LIFT_MM,
                        help="파지점에서 수직 상승 거리(mm). 기본 %(default)g, 0은 잡고 종료")
    speeds = parser.add_mutually_exclusive_group()
    speeds.add_argument("--speed", type=float, choices=list(SPEEDS), default=DEFAULT_SCALE,
                        help="기본 5배. 홈과 회전은 3배까지만 적용")
    speeds.add_argument("--original-speed", dest="speed", action="store_const", const=1,
                        help="--speed 1과 동일. 이탈 속도는 별도 설정")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", choices=[TCP_NAME], help="빈 그리퍼와 경로를 미리 확인하세요. 상태 검사 후 추가 입력 없이 1회 실행")
    mode.add_argument("--tcp-only", action="store_true", help="TCP만 GripperDA_v1으로 변경")
    args = parser.parse_args()
    if args.timing and not args.execute:
        parser.error("--timing은 --execute GripperDA_v1과 함께 사용하세요.")
    try:
        steps = build_steps(args.lift_mm, args.speed, args.clearance_speed)
    except ValueError as error:
        parser.error(str(error))
    return args, steps


def main():
    """기본은 미리보기다. TCP 설정 또는 실기 실행을 선택하면 ROS 2에 연결한다."""
    args, steps = parse_options()
    if not args.tcp_only and args.lift_mm == DEFAULT_LIFT_MM:
        print(f"{TCP_NAME} · Base Z {P_GRIP[2]} → {target_pose()[2]} mm · 상승 {args.lift_mm} mm")
        print(f"도착·정지 확인 후 {TCP_NAME} TCP를 유지합니다.")
    if not args.execute and not args.tcp_only:
        print("미리보기 (로봇 연결 없음)")
        print(describe_steps(steps))
        return

    from step3_flip_with_awl.pick.runner import submit
    if not args.tcp_only:
        print("실물 PICK · 상태 검사 후 추가 입력 없이 한 번 실행합니다.")
        home, xy, _, lift = SPEEDS[args.speed]
        print(f"PICK {args.speed:g}배 · 홈 {home}도/s · XY {xy[0]} mm/s · 상하 {lift[0]} mm/s")
        print(f"거치대 이탈 {args.clearance_speed} mm/s")
        if args.clearance_speed == 20:
            print("20 mm/s 이탈은 실기 미검증 설정입니다.")
    submit(steps, TCP_NAME, args.lift_mm, tcp_only=args.tcp_only, timing=args.timing)


if __name__ == "__main__":
    main()
