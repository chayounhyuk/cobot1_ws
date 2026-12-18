"""실물 도포용 DRL 생성과 직선 구간의 이론 시간 비교. 로봇에 연결하지 않는다."""

from . import box_140_path as path, box_140_short as box, cycle_config as cfg
from . import progressive_width


def program(number, before, phase, tuned):
    """교시 좌표와 손목 회전은 보존하고 선택한 직선만 가속도를 변경한다."""
    name, turn, goals = phase
    if turn:
        return path.drl(before, turn, goals)
    if name == "squeeze":   # 2026-12-18 cha: 사인파 도포는 movesx 한 줄 (예전엔 꼭짓점마다 movel)
        return path.spline_drl(before, goals)
    lines = []
    for index, goal in enumerate(goals):
        accel = cfg.acceleration(number, index, tuned)
        lines.append(path.drl(before, 0, [goal], zigzag=name == "squeeze", acceleration=accel))
        before = goal
    return "\n".join(lines)


def validate(start, phases, tuned):
    """출발 전에 구간 순서와 조임 경로, 전송할 DRL 전체를 검증한다."""
    expected = ["open", "hold", None, None, "squeeze", "hold", None, None, "release"]
    if [p[0] for p in phases] != expected or [len(p[2]) for p in phases] != [2, 3, 1, 1, box.SEGMENTS, 1, 1, 3, 1]:
        raise SystemExit("도포 순서 또는 경유점 변경. 구간별 가속도 설정 확인 필요")
    progressive_width.Stroke(phases[3][2][-1], phases[4][2])
    before = start
    for number, phase in enumerate(phases, 1):
        program(number, before, phase, tuned)
        before = phase[2][-1]
