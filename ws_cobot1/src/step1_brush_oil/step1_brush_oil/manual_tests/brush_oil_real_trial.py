"""붓 기름칠 실물 실행: 붓 집기 → 2판 붓칠 → 붓 반납 → 홈 복귀 (M0609 + RG2).

실행 환경: 실물 드라이버(bringup)가 켜진 터미널과 같은 ROS 설정 (도메인 30 로컬, 또는 Discovery Server 를 쓰는 도메인 30·31).
준비 조건:
  - 로봇이 자동 모드, 대기 상태. 시작 자세는 어디든 되며 첫 동작으로 붓 앞 접근점까지 관절 이동한다
    (화면의 "가장 크게 도는 관절" 각도를 보고, 그 사이에 걸리는 것이 없는지 확인한 뒤 GO를 한 번 입력한다)
  - 그리퍼는 비어 있고, 붓은 거치대에 세워져 있다. 2판과 경로 주변에 사람·물체가 없다
  - 펜던트에 TCP "GripperDA_v1", "Brush"와 툴 무게 "Tool Weight", "Brush_Weight"가 등록되어 있다
  - RG2 서비스 /onrobot/sendCommand, 상태 서비스 /dsr01/rg2/status가 켜져 있다
  - 비상정지 버튼을 손에 둔다. Ctrl+C는 로봇을 멈추지 않는다
실행 방법 (ws_cobot1 폴더에서):
    python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial            # 단계와 DRL 출력만, 연결 없음
    python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial --check    # 실물 상태 조회만, 이동 없음
    python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial --execute  # 실물 실행, GO 한 번 뒤 끝까지 연속
    ros2 run step1_brush_oil brush_oil --execute --yes                      # GO 없이 실행 (시나리오 launch 용)
기대 결과: 붓을 집어 2판 구멍을 --count 개만큼 칠하고, 거치대 10 mm 위에서 놓은 뒤 홈에서 끝난다.
주의: 이 파일을 불러오는 것만으로는 로봇이 움직이지 않는다. 오류가 나면 재전송하지 않고 그 자리에서 멈춘다.
"""
import argparse

from step1_brush_oil.brush_oil import cycle, robot_link


def main():
    """옵션이 없으면 출력만, --check는 실물 상태 조회만, --execute는 실물 실행(GO 한 번 뒤 연속)이다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="실물 상태 조회만, 이동 없음")
    mode.add_argument("--execute", action="store_true", help="실물 실행, 시작 전 GO 한 번 뒤 연속 실행")
    # 시나리오 launch 처럼 키보드 입력이 없는 연속 실행용. --execute 와 함께만 쓴다.
    parser.add_argument("--yes", action="store_true", help="--execute 에서 GO 입력을 묻지 않음 (연속 실행용)")
    # 주문 개수만큼 step2 순서(A→B→C→D)로 칠함. 시나리오 launch 가 count 를 넘긴다
    parser.add_argument("--count", type=int, choices=range(1, 5), default=4, metavar="1~4", help="칠할 칸 수 (기본 4)")
    args = parser.parse_args()
    if args.yes and not args.execute:
        parser.error("--yes 는 --execute 와 함께만 씁니다.")
    from step1_brush_oil.brush_oil import config
    config.BALLS = args.count
    cycle.check_settings()
    cycle.print_plan()
    if not args.check and not args.execute:
        return
    from robot_common.connection import run_safely
    # 팔 이동 명령을 보내기 전 실패(통신 등)면 종료 코드 3 → 연속 실행이 기다렸다가 다시 실행
    run_safely(lambda: run(args))


def run(args):
    node, robot = robot_link.connect("brush_oil_real")
    try:
        if args.check:
            cycle.check_robot(robot)
            print("실물 조회 완료 · 이동 없음")
        else:
            if not cycle.run_brush_oil(robot, confirm=not args.yes):
                raise SystemExit(4)  # GO 를 입력하지 않음 (로봇은 움직이지 않음). 자동으로 다시 하지 않게 3 이 아닌 4
    finally:
        robot_link.disconnect(node)  # PC 쪽 통신 정리. 로봇 정지 명령이 아니다


if __name__ == "__main__":
    main()
