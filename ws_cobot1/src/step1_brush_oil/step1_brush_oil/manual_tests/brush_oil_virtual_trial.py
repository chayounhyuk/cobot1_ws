"""붓 공정 정리본(brush_oil) 가상 시험: 붓 집기 → 2판 붓칠 → 붓 반납 → 홈 복귀를 가상 M0609에서 검사·재생한다.

목적: 정리한 brush_oil의 경로가 가상 로봇에서 끝까지 도달하는지(관절 급변, 관절 한계, 특이점 없음) 확인한다.
실행 환경: 도메인 30. 터미널 1은 teamsodvir(빈 가상 장면), 터미널 2는 teamsod.
준비 조건: 가상 로봇이 자동 모드, 기본 플랜지 TCP(""), 대기 상태.
실행 방법 (터미널 2, ws_cobot1 폴더에서):
    python3 -m step1_brush_oil.manual_tests.brush_oil_virtual_trial --check   # 전체 가상 경로 검사, 이동 없음
    python3 -m step1_brush_oil.manual_tests.brush_oil_virtual_trial --run     # 전체 가상 재생 1회 (약 3~4분)
기대 결과: 모든 구간이 "검사 통과"이고, 붓을 놓은 뒤 홈에서 끝난다.
실물과 다른 점:
  - 가상 로봇에는 Brush TCP가 없어서 붓 끝 좌표를 그리퍼 좌표로 바꿔 움직인다. TCP·툴 무게·힘 단계는 건너뛴다.
  - 첫 이동은 실물의 관절 이동(movejx) 대신 가상 홈에서 접근점까지 직선 이동으로 검사한다.
  - 가상 장면에는 붓, 불판, 거치대가 없다. 충돌과 붓 삽입은 확인하지 않는다.
주의: 실물 전송은 하지 않는다. 이 파일을 불러오는 것만으로는 로봇이 움직이지 않는다.
"""
import argparse

from robot_common import virtual_motion
from step1_brush_oil.brush_oil import config, cycle, frames, stages


def virtual_moves():
    """공정 전체 단계를 가상 재생 형식 (종류, 설명, 그리퍼 TCP 목표, 속도) 목록으로 바꾼다.

    "tcp" 단계를 따라가며 붓 끝(Brush) 좌표는 그리퍼 좌표로 바꾼다. "joint"(관절 이동)와 "j6"(J6 회전)은
    그리퍼 좌표의 직선 목표("move")로 바꾼다. 관절 이동은 자세가 바뀌는 긴 이동이라 이동 속도 쌍을 쓴다.
    """
    moves = []
    tcp = config.GRIP_TCP
    for kind, label, value, speed, _ in stages.all_steps():
        if kind == "tcp":
            tcp = value
        if kind == "joint":
            moves.append(("move", label, list(value), [config.TRAVEL_V, config.TRAVEL_ROT_V]))
        elif kind == "move" or kind == "j6":
            goal = list(value)
            if tcp == config.BRUSH_TCP:
                goal = frames.brush_to_grip(value)
            moves.append(("move", label, goal, speed))
        else:
            moves.append((kind, label, value, None))
    return moves


def main():
    """--check는 전체 가상 경로 검사, --run은 전체 가상 재생 1회다. 옵션이 없으면 실행 단계만 출력한다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="전체 가상 경로 검사만, 이동 없음")
    mode.add_argument("--run", action="store_true", help="전체 가상 재생 1회")
    args = parser.parse_args()
    cycle.check_settings()
    if not args.check and not args.run:
        cycle.print_plan()
        return
    virtual_motion.run_trial("brush_oil_virtual", virtual_moves(), args.run)
    if args.run:
        print("가상 붓 집기·2판 붓칠·반납·홈 복귀 완료 · 거치대 삽입과 충돌은 미검증")


if __name__ == "__main__":
    main()
