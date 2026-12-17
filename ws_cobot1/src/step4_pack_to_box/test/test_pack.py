"""step4 경로·DRL 오프라인 검사. 실물·ROS 연결 없음. ws_dsr source 후 패키지 루트에서 python3 -m pytest -q test
모델 로봇(URDF 정·역기구학, step3 test/robot_model.py)으로 MID_J 에서 4칸 + 반납 전체 사전 검사가 통과하는지 본다.
"""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "step3_flip_with_awl", "test"))
from robot_model import model  # noqa: E402
from step3_flip_with_awl.common.geometry import rotation  # noqa: E402
from step3_flip_with_awl.pick.config import P_GRIP  # noqa: E402
from step3_flip_with_awl.roll.config import MID_J  # noqa: E402
from step4_pack_to_box import config as c, drl, run  # noqa: E402

FRAMES = model()
POSES = c.load_poses()


def fk(joints, tcp=c.SKEWER_Z):
    xyz = np.zeros(3)
    rot = Rotation.identity()
    for (origin, fixed), angle in zip(FRAMES, joints):
        xyz += rot.apply(origin)
        rot = rot * fixed * Rotation.from_euler("z", angle, degrees=True)
    tip = xyz + rot.apply([0, 0, tcp])
    return tip.tolist() + rot.as_euler("ZYZ", degrees=True).tolist()


class ModelRobot:
    """제어기 motion/ikin, fkin 흉내. 해 번호 2 하나만 (기록 자세들의 팔 자세)."""

    def __init__(self):
        self.srv = SimpleNamespace(Ikin="Ikin", Fkin="Fkin")
        self.seed = list(POSES["T1-0"][1])

    def call(self, service, path, **fields):
        if path == "motion/fkin":
            return SimpleNamespace(conv_posx=fk(fields["pos"]))
        if fields["sol_space"] != 2:
            raise SystemExit("motion/ikin 요청 실패")
        goal = fields["pos"]
        goal_rot = rotation(goal)

        def residual(joints):
            pose = fk(joints)
            return np.r_[np.array(pose[:3]) - goal[:3], (rotation(pose).inv() * goal_rot).as_rotvec() * 200]

        result = least_squares(residual, self.seed)
        if np.linalg.norm(result.fun) > 0.01:
            raise SystemExit("motion/ikin 요청 실패")
        self.seed = [math.remainder(a, 360) for a in result.x]
        return SimpleNamespace(conv_posj=self.seed)


def test_cell_geometry():
    for name in c.ORDER:
        p = c.cell_plan(name, POSES)
        local = rotation(p.pick).inv().apply(np.subtract(p.insert[:3], p.pick[:3]))
        assert local == pytest.approx([0, 0, c.INSERT_MM], abs=1e-8)
        assert p.carry_z == pytest.approx(p.insert[2] + c.LIFT)
        assert p.lift[:2] == p.insert[:2] and p.box_above[2] == p.carry_z
        assert p.drop[2] == pytest.approx(p.box[2] - c.DROP_MM)
        back = rotation(p.drop).inv().apply(np.subtract(p.out[:3], p.drop[:3]))
        assert back == pytest.approx([0, 0, -c.RELEASE_MM], abs=1e-8)
        assert p.clear[:2] == p.out[:2] and p.clear[2] >= c.SAFE_Z


def test_travel_only_moves_flat_at_height():
    a, b = (0, 0, 100, 0, 180, 0), (300, 0, 50, 0, 140, 0)
    stages = c.travel(a, b, 270)
    assert [s[0] for s in stages] == ["상승", "수평 이동", "하강"]
    assert stages[1][1][2] == stages[1][2][2] == 270


def test_holder_matches_step3_grip():
    """Skewer 로 바꾼 거치대 자세를 다시 GripperDA_v1 로 바꾸면 P_GRIP 과 같은 위치."""
    h = c.holder_plan()
    assert c.skewer_to_grip(h.tip)[:3] == pytest.approx(P_GRIP[:3], abs=1e-6)
    assert h.above[2] == c.SAFE_Z
    assert h.tip[2] == pytest.approx(P_GRIP[2] - (c.SKEWER_Z - c.GRIP_Z), abs=0.2)


def test_drl_has_guards():
    p = c.cell_plan("T1-0", POSES)
    code = drl.carry(p, c.travel(p.above, p.pick, c.SAFE_Z))
    assert f"if d2 >= {c.INSERT_FORCE ** 2:.1f}:" in code and "stop(DR_SSTOP)" in code
    rel = drl.release(p)
    assert "stop(DR_SSTOP)" not in rel            # 후퇴는 힘 정지 없음 (기록만)
    assert f"v={c.RELEASE_V}" in rel and "pull force peak" in rel
    hd = drl.holder_down(c.holder_plan(), [("수평 이동", p.clear, c.holder_plan().above)])
    assert f"if d2 >= {c.HOLDER_FORCE ** 2:.1f}:" in hd


@pytest.fixture
def tmp_cache(tmp_path, monkeypatch):
    """모델 로봇 결과가 실제 저장 파일(config/preflight_cache.json)에 들어가면 안 된다."""
    monkeypatch.setattr(run, "CACHE_FILE", str(tmp_path / "cache.json"))


class CountingRobot(ModelRobot):
    def __init__(self):
        super().__init__()
        self.calls = 0

    def call(self, service, path, **fields):
        self.calls += 1
        return super().call(service, path, **fields)


def test_full_preflight_from_mid_j(tmp_cache):
    robot = CountingRobot()
    joints = list(MID_J)
    jobs = run.preflight(robot, joints, fk(joints), list(c.ORDER), POSES, True)
    assert [k for k, _, _ in jobs] == ["cell"] * 4 + ["return"]
    first = robot.calls
    assert first > 1000
    # 같은 경로를 MID_J 에서 다시: 조회 없이 바로
    again = CountingRobot()
    assert len(run.preflight(again, joints, fk(joints), list(c.ORDER), POSES, True)) == 5
    assert again.calls == 0
    # 공 1개 (count:=1): MID_J → T1-0, T1-0 안, 포장대 → 반납 은 4개 때 이미 검사한 구간 → 조회 없음
    one = CountingRobot()
    run.preflight(one, joints, fk(joints), ["T1-0"], POSES, True)
    assert one.calls == 0
    # 다른 자세에서 시작: 첫 칸까지 가는 구간만 새로 검사
    other = list(MID_J)
    other[0] += 8
    third = CountingRobot()
    run.preflight(third, other, fk(other), list(c.ORDER), POSES, True)
    assert 0 < third.calls < 300
    # 칸 순서가 바뀌면 처음 가는 구간(MID_J → T1-1, 포장대 → T1-0)만 새로 검사
    fourth = CountingRobot()
    run.preflight(fourth, joints, fk(joints), ["T1-1", "T1-0"], POSES, True)
    assert 0 < fourth.calls < first / 2


def test_release_report_sign(capsys):
    p = c.cell_plan("T1-0", POSES)
    ax = c.axis(p.drop)
    log = SimpleNamespace(rows=[])
    for i in range(31):
        pos = [p.drop[k] - ax[k] * i for k in range(3)] + list(p.drop[3:])
        pull = 3.0 if 4 <= i < 12 else 0.0        # 4 mm 부터 공이 벽에 걸려 송곳 끝 방향 3 N → 12 mm 에서 빠짐
        log.rows.append({"phase": "T1-0 포장", "pos": pos, "f": [ax[k] * pull for k in range(3)]})
    run.report_release(log, p)
    out = capsys.readouterr().out
    assert " 0~ 2 mm  축   +0.0" in out and " 6~ 8 mm  축   +3.0" in out and "14~16 mm  축   +0.0" in out


def test_in_holder_resume():
    """2026-12-16 실물: 거치대 바닥 16.7 mm 위에서 힘 정지 → --return-only 로 그 자리에서 열기."""
    h = c.holder_plan()
    assert run.in_holder(c.with_z(h.tip, h.tip[2] + 16.7), h)
    assert not run.in_holder(h.above, h)
    assert not run.in_holder((h.tip[0] + 5, *h.tip[1:]), h)


def test_holder_stop_opens_gripper():
    assert "open gripper here" in drl.holder_down(c.holder_plan(), [("수평 이동", c.holder_plan().above, c.holder_plan().above)])
