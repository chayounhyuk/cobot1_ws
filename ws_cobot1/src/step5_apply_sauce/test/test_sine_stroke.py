"""사인파 도포 (2026-12-18 cha). 로봇 연결 없음."""
import math

import pytest

from step5_apply_sauce.sauce import box_140_short as box, cycle_motion, new_box_preview, progressive_width as pw


def plan():
    start, phases = new_box_preview.active_plan()
    return start, phases, phases[3][2][-1], phases[4][2]


def curve(begin, t):
    """경유점을 만든 것과 같은 식의 연속 사인파 위 점."""
    return [begin[0] + 20 * math.sin(6 * math.pi * t), begin[1] - 70 * t, begin[2]]


def test_squeeze_is_one_movesx_through_old_corners():
    start, phases, begin, goals = plan()
    assert len(goals) == box.SEGMENTS == 48
    code = cycle_motion.program(5, begin, phases[4], False)
    assert code.startswith("movesx([") and code.count("posx(") == 48 and "\n" not in code
    assert code.endswith("vel=100, acc=100, ref=DR_BASE)")
    for k in range(6):                                   # 예전 지그재그 꼭짓점 ±20 mm 를 지난다
        corner = goals[8 * k + 3]
        assert corner[0] - begin[0] == pytest.approx(20 if k % 2 == 0 else -20)
    assert goals[-1][0] == begin[0] and begin[1] - goals[-1][1] == pytest.approx(70)


def test_progress_follows_y_and_tolerates_the_curve():
    _, _, begin, goals = plan()
    stroke = pw.Stroke(begin, goals)
    assert stroke.length == pytest.approx(70)
    widths = []
    for i in range(201):                                  # 연속 곡선 위 (경유점 사이 포함)
        t = i / 200
        distance = stroke.distance(curve(begin, t))
        assert distance == pytest.approx(70 * t, abs=1e-6)
        widths.append(stroke.width(distance))
    assert widths[0] == stroke.hold and widths[-1] == stroke.squeeze
    assert widths == sorted(widths, reverse=True)         # 폭은 줄어들기만
    off = curve(begin, 0.3)
    off[2] += pw.TRACK_TOL_MM + 0.5                       # 경로에서 3.5 mm 벗어나면 중단
    with pytest.raises(SystemExit):
        stroke.distance(off)
