"""step3 전체 실행: 송곳 집기(skewer_pick) → 판 T1 4칸 뒤집기(roll_flip) 를 한 번에.

    ros2 run step3_flip_with_awl step3_run                 칸마다 Enter (기본, 추천)
    ros2 run step3_flip_with_awl step3_run --no-step       Enter 없이 4칸 연속
    ros2 run step3_flip_with_awl step3_run --cells T1-0 T1-1

1. 송곳 집기: 홈 → (Modbus) 45 mm 열기 + 40 N → 송곳 위 → 하강 → 24 mm 닫기 → Z 366 상승
   → TCP Skewer / Tool Skewer_Weight 로 전환. 여기서 하나라도 실패하면 뒤집기는 하지 않는다.
2. 뒤집기: 칸마다 경로 검사 → (Enter) → 칸 실행 → 경유 자세. 칸 하나가 실패하면 그 자리에서 멈춘다.

Ctrl+C 는 로봇을 멈추지 않는다. 멈출 때는 펜던트 / 비상정지.
"""
import argparse

from .pick.config import TCP_NAME
from .roll import config as c


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-step", action="store_true", help="칸마다 Enter 를 기다리지 않고 연속 실행")
    parser.add_argument("--cells", nargs="+", choices=list(c.CELLS), default=list(c.ORDER),
                        metavar="CELL", help=f"뒤집을 칸과 순서 (기본 {' '.join(c.ORDER)})")
    args = parser.parse_args()

    from .pick.runner import run_safely
    run_safely(lambda: run(args))


def run(args):
    from .common.checks import check_environment
    from .pick.runner import submit
    from .roll.runner import connect
    from .manual_tests.roll_trial import trial
    from .skewer_pick import build_steps

    check_environment()
    from .manual_tests.roll_trial import SkewerLost
    cells = list(args.cells)
    while True:
        print("=== 1/2 송곳 집기 ===")
        submit(build_steps(), TCP_NAME)          # 실패하면 SystemExit 로 여기서 끝남
        print(f"\n=== 2/2 뒤집기 {' → '.join(cells)} ===")
        if not args.no_step:
            print("칸마다 경로 검사 후 Enter 를 기다립니다. 송곳이 잘 잡혔는지 먼저 확인하세요.")
        try:
            connect(lambda robot: trial(robot, cells, step=not args.no_step, use_cache=True, grip_check=True))
            break
        except SkewerLost as lost:               # 2026-12-17 HMI: 떨어뜨린 칸부터 송곳 집기부터 다시
            cells = lost.cells
    print("\nstep3 완료.")


if __name__ == "__main__":
    main()
