"""teamsod 후 python3 -m pytest -q test/test_katsuobushi.py 실행.
실물 없이 소스 종료점 연결, 파지 각도 분리와 이동 중 수직 왕복을 확인한다.
"""
import pytest
from step5_apply_sauce.katsuobushi import points as k
from step5_apply_sauce.sauce import box_140_short


def test_approach():
    """실측 원본은 유지하고 수평 진입에만 파지점 높이와 자세를 사용한다."""
    start, front, grip = k.approach_points()
    assert start == pytest.approx([595.70, 142.01, 129.25, 92.09, 90, 95.15])
    assert k.AFTER_TILT_TCP == (685.13, 141.64, 122.64, 77.87, 92.33, 92.62)
    assert front == [685.13, 141.64, 123.02, 77.80, 93.55, 91.17]
    assert grip == [709.09, 238.35, 123.02, 77.80, 93.55, 91.17]
    assert k.approach_points((1, 2, 3))[1][3:] == [1, 2, 3]
    with pytest.raises(ValueError):
        k.approach_points((0, float("nan"), 0))


def test_box_turn():
    """소스 박스 위치는 유지하고 가쓰오부시 회전 시작점만 -X 50 mm 보정한다."""
    xy, turn = k.box_sequence(None)
    assert xy == pytest.approx((704.81, 14.65))
    assert k.new_box_preview.EDGE[0] + k.new_box_preview.BOX_DX_MM == pytest.approx(754.81)
    assert turn is None
    assert k.box_sequence(k.J6_DIRECTION)[1] == 140
    assert box_140_short.DISPENSE_TURN_DEG < 0
    assert k.box_sequence(1)[1] == 140
    assert k.box_sequence(-1)[1] == -140
    with pytest.raises(ValueError):
        k.box_sequence(0)


@pytest.mark.parametrize("cycles", [1, 3, 5])
def test_spread(cycles):
    """같은 도포 구간에서 고정각과 점진 회전을 비교하며 제자리 흔들기를 배제한다."""
    fixed = k.spread_samples(cycles, False)
    changing = k.spread_samples(cycles)
    assert changing[0] == pytest.approx((0, -0.35, 0, 140))
    assert changing[-1] == pytest.approx((1, -56.35, 0, 150))
    assert changing[0][1] - changing[-1][1] == pytest.approx(56.0)
    assert all(a[1] > b[1] for a, b in zip(changing, changing[1:]))
    assert sum(p[2] == 10 for p in changing) == cycles
    assert sum(p[2] == -10 for p in changing) == cycles
    for base, point in zip(fixed, changing, strict=True):
        assert base[:3] == point[:3] and base[3] == 140
        assert point[3] == pytest.approx(140 + 10 * point[0])
    with pytest.raises(ValueError):
        k.spread_samples(0)
