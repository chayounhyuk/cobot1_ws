"""PICK 실행 파일. 기본은 DRL 미리보기이며 --execute를 지정해야 로봇에 전송한다."""
import argparse
from textwrap import indent

from takoyaki.pick import drl
from takoyaki.pick.config import (
    CLEARANCE_SPEEDS, DEFAULT_CLEARANCE, DEFAULT_SCALE, SPEEDS, TCP_NAME,
)


def build_drl_code(lift_mm=None, scale=DEFAULT_SCALE, clearance_speed=DEFAULT_CLEARANCE):
    """각 단계의 DRL을 한 프로그램으로 조립한다. 여기서는 로봇이 움직이지 않는다."""
    if scale not in SPEEDS or clearance_speed not in CLEARANCE_SPEEDS:
        raise ValueError("지원하지 않는 속도입니다.")
    home, xy, align, vertical = SPEEDS[scale]
    # 위에서 아래로 읽으면 실제 작업 순서가 된다.
    program = drl.go_home(home, clearance_speed)
    steps = drl.open_gripper()
    steps += drl.approach(xy, align)
    steps += drl.descend(vertical)
    steps += drl.close_gripper()
    steps += drl.lift(vertical, lift_mm)

    # 홈 도착 확인에 성공한 경우에만 위 다섯 단계를 실행한다.
    program += "if at_home:\n"
    program += indent(steps, "    ")
    program += 'else:\n    tp_log("Skipped: check home joints and TCP position")\n'
    return program


def parse_options():
    """실행 옵션을 읽고 잘못된 조합은 로봇에 연결하기 전에 거부한다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--timing", action="store_true", help="집기 구간별 시간과 센서 기록 저장")
    parser.add_argument("--clearance-speed", type=int, choices=CLEARANCE_SPEEDS,
                        default=DEFAULT_CLEARANCE, help="첫 수직 이탈 속도(mm/s), 기본 15")
    parser.add_argument("--lift-mm", type=float, help="상승 거리(mm). 생략 시 원래 높이, 0은 잡고 종료")
    speeds = parser.add_mutually_exclusive_group()
    speeds.add_argument("--speed", type=float, choices=list(SPEEDS), default=DEFAULT_SCALE,
                        help="기본 5배. 홈과 회전은 3배까지만 적용")
    speeds.add_argument("--original-speed", dest="speed", action="store_const", const=1,
                        help="--speed 1과 동일. 이탈 속도는 별도 설정")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", choices=[TCP_NAME], help="TCP 확인 후 GO로 실기 실행")
    mode.add_argument("--tcp-only", action="store_true", help="TCP만 GripperDA_v1으로 변경")
    args = parser.parse_args()
    if args.timing and not args.execute:
        parser.error("--timing은 --execute GripperDA_v1과 함께 사용하세요.")
    try:
        code = build_drl_code(args.lift_mm, args.speed, args.clearance_speed)
    except ValueError as error:
        parser.error(str(error))
    return args, code


def main():
    """기본은 미리보기다. TCP 설정 또는 실기 실행을 선택하면 ROS 2에 연결한다."""
    args, code = parse_options()
    if not args.execute and not args.tcp_only:
        print("미리보기 (로봇 연결 없음)")
        print(code)
        return

    from takoyaki.pick.runner import submit
    if not args.tcp_only:
        home, xy, _, lift = SPEEDS[args.speed]
        print(f"PICK {args.speed:g}배 · 홈 {home}도/s · XY {xy[0]} mm/s · 상하 {lift[0]} mm/s")
        print(f"거치대 이탈 {args.clearance_speed} mm/s")
        if args.clearance_speed == 20:
            print("20 mm/s 이탈은 실기 미검증 설정입니다.")
    submit(code, TCP_NAME, args.lift_mm, tcp_only=args.tcp_only, timing=args.timing)


if __name__ == "__main__":
    main()
