"""고무 소스통용 통합 시험. RG2는 파지 감지와 폭을 판정에 쓰지 않고 정지 여부만 확인한다.

목적: 고무통은 RG2 파지 감지가 켜지지 않고(실측 34.4 mm, 감지 False), 눌리며 버텨서
      조임 목표 30 mm에 닿지 못한다(실측 31.5 mm). 이 두 검사 때문에 시험이 멈추므로
      공정 순서(execution.cycle)는 그대로 두고 그리퍼 판정만 grip_hands.NoGripHand로 바꾼다.
      시작 자세가 홈이 아니면 이동 전에 예상 홈에서 전체 경로를 한 번만 검사하고,
      홈 도착 뒤에는 관절각·좌표만 확인한다(전체 경로 재계산 생략).
실행 환경: 강의실 teamreal(도메인 31), 빈 RG2, RG2 제어·상태 서비스 각각 하나.
실행 방법:
    python3 -m step5_apply_sauce.manual_tests.no_grip_trial          # 오프라인 경로 출력
    python3 -m step5_apply_sauce.manual_tests.no_grip_trial --check  # 상태와 경로 조회
    python3 -m step5_apply_sauce.manual_tests.no_grip_trial --run    # 실물 1회 실행
유지하는 검사: RG2 제어 서비스 존재, RG2 동작 중 여부(명령 뒤 연속 2회 정지 확인),
              잡기·열기 명령 순서, 팔 위치·TCP·도착 관절각 검사.
생략하는 검사: RG2 파지 감지 신호, 모든 폭(mm) 범위 검사. 실측 폭은 화면에 출력만 한다.
주의: 그리퍼가 열리지 않거나 통이 빠져도 멈추지 않는다. 작업자가 지켜보고 비상정지를 준비한다.
기대 결과: 소스 도포·반납, 가쓰오부시 도포·반납 후 홈 도착.
"""
from ..grip_hands import NoGripHand
from ..runner import main as run_main


def main():
    """NoGripHand 판정과 홈 복귀 뒤 재계산 생략(2026-12-16 실물 성공 설정)으로 실행한다."""
    from robot_common.connection import run_safely
    # 2026-12-18 cha: 팔 이동 명령을 보내기 전 실패(통신 등)면 종료 코드 3 → 연속 실행이 기다렸다가 다시 실행
    run_safely(lambda: run_main(NoGripHand, __doc__, replan_after_home=False))


if __name__ == "__main__":
    main()
