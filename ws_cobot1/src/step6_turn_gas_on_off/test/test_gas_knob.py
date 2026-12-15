"""오프라인 검사 (로봇 연결 없음): python3 -m pytest -q test"""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

from step6_turn_gas_on_off import gas_knob as g


def rot(pose):
    return R.from_euler("ZYZ", pose[3:], degrees=True)


def test_vertical_keeps_finger_direction():
    """수직 정렬 자세: 툴 Z 가 정확히 아래, 손가락 방향은 교시 자세와 같고 위치도 같다."""
    r = rot(g.KNOB_OFF)
    assert r.apply([0, 0, 1]) == pytest.approx([0, 0, -1], abs=1e-9)
    taught = rot(g.TAUGHT_OFF)
    yaw = lambda q: np.degrees(np.arctan2(*q.apply([1, 0, 0])[[1, 0]]))
    assert yaw(r) == pytest.approx(yaw(taught), abs=0.05)
    assert g.KNOB_OFF[:3] == g.TAUGHT_OFF[:3]
    assert np.degrees((taught.inv() * r).magnitude()) == pytest.approx(3.97, abs=0.05)


@pytest.mark.parametrize("action", ["on", "off"])
def test_plan_is_pure_tool_z_turn(action):
    """잡기 → 돌린 후는 위치 그대로, 툴 Z 로만 ±90도."""
    start, end, deg = g.plan(action)
    assert start[:3] == end[:3]
    rel = (rot(start).inv() * rot(end)).as_rotvec(degrees=True)
    assert rel == pytest.approx([0, 0, deg], abs=1e-6)


def test_on_end_matches_taught_on():
    """켜기 후 자세는 교시한 '돌린 후' 와 기울기(4도) 정도만 다르다. 끄기는 켜기의 반대."""
    _, end, _ = g.plan("on")
    diff = np.degrees((rot(g.TAUGHT_ON).inv() * rot(end)).magnitude())
    assert diff < 4.5
    off_start, off_end, _ = g.plan("off")
    assert off_start == end and off_end == pytest.approx(g.KNOB_OFF)


def test_parse():
    assert g.parse(["on"]) == ("on", g.OP_SPEED)
    assert g.parse(["off", "50"]) == ("off", 50)
    for bad in ([], ["start"], ["on", "0"], ["on", "fast"], ["on", "101"]):
        assert g.parse(bad) == (None, None)
