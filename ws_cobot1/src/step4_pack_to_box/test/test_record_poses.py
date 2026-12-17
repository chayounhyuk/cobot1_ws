import math

from step4_pack_to_box.record_poses import awl_axis, box_names, describe


def test_box_names():
    assert box_names(1) == ["BOX"]
    assert box_names(4) == ["BOX-0", "BOX-1", "BOX-2", "BOX-3"]


def test_awl_axis_vertical_down():
    ax = awl_axis([0, 0, 0, 0, 180, 0])
    assert math.isclose(ax[2], -1.0, abs_tol=1e-9)


def test_describe_step3_cell():
    # step3 T1-0: B≈90 → 송곳이 거의 수평
    text = "\n".join(describe([367.49, -91.59, 149.15, 34.70, 90.90, 90.43]))
    assert "+0.9도 아래" in text
    assert "379 mm" in text
