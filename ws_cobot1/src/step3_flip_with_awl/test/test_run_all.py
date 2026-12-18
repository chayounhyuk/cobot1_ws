"""step3 전체 실행 순서 (모의, ROS 없음)."""
import sys
from unittest.mock import Mock

import pytest

from step3_flip_with_awl import run_all
from step3_flip_with_awl.pick import runner as pick_runner
from step3_flip_with_awl.roll import runner as roll_runner
from step3_flip_with_awl.manual_tests import roll_trial
from step3_flip_with_awl.common import checks
from step3_flip_with_awl.skewer_pick import build_steps


@pytest.mark.parametrize("argv,step,cells,pick_ok", [
    ([], True, ["T1-0", "T1-1", "T1-2", "T1-3"], True),
    (["--no-step", "--cells", "T1-2"], False, ["T1-2"], True),
    ([], True, None, False),
])
def test_run_all(monkeypatch, argv, step, cells, pick_ok):
    """송곳 집기 → 뒤집기 순서. 집기가 실패하면 뒤집기 연결도 하지 않는다."""
    order = []
    monkeypatch.setattr(sys, "argv", ["step3_run", *argv])
    monkeypatch.setattr(checks, "check_environment", lambda: order.append("env"))

    def submit(steps, tcp):
        assert steps == build_steps() and tcp == "GripperDA_v1"
        order.append("pick")
        if not pick_ok:
            raise SystemExit("집기 실패")
    monkeypatch.setattr(pick_runner, "submit", submit)
    robot = Mock()
    monkeypatch.setattr(roll_runner, "connect", lambda action: (order.append("connect"), action(robot)))
    monkeypatch.setattr(roll_trial, "trial", lambda rb, cs, step, use_cache, grip_check=False: order.append(("trial", list(cs), step, use_cache)))
    if pick_ok:
        run_all.main()
        assert order == ["env", "pick", "connect", ("trial", cells, step, True)]
    else:
        with pytest.raises(SystemExit):
            run_all.main()
        assert order == ["env", "pick"]


def test_cached_preflight(monkeypatch, tmp_path):
    """한 번 검사한 칸은 저장값을 쓰고, 처음 보는 시작 자세면 경유 자세까지 이동만 다시 검사한다."""
    from step3_flip_with_awl.roll import config as c
    monkeypatch.setattr(roll_trial, "CACHE_FILE", str(tmp_path / "cache.json"))
    full = Mock(return_value=roll_runner.Checked(c.plan("T1-0"), 2, [1, 2, 3, 4, 5, 6], [0, 0, 300, 0, 180, 0]))
    transit = Mock()
    monkeypatch.setattr(roll_runner, "preflight", full)
    monkeypatch.setattr(roll_runner, "check_transit", transit)
    start = list(c.MID_J)
    roll_trial.cached_preflight(None, start, "T1-0")
    assert full.call_count == 1
    again = roll_trial.cached_preflight(None, start, "T1-0")
    assert full.call_count == 1 and transit.call_count == 0
    assert again.approach_j == [1, 2, 3, 4, 5, 6] and again.plan == c.plan("T1-0")
    other = list(c.MID_J)
    other[0] += 5
    roll_trial.cached_preflight(None, other, "T1-0")
    assert full.call_count == 1 and transit.call_count == 1


def test_failure_before_motion_exits_3(monkeypatch):
    """step3 도 DRL 을 보내기 전 실패면 종료 코드 3 (2026-12-18 cha). run_all 은 run_safely 로 감싼다."""
    monkeypatch.setattr(pick_runner, "MOTION_SENT", False)
    with pytest.raises(SystemExit) as caught:
        pick_runner.run_safely(lambda: (_ for _ in ()).throw(SystemExit("tcp/get_current_tcp 응답 없음")))
    assert caught.value.code == 3
    robot = pick_runner.PickRobot.__new__(pick_runner.PickRobot)
    robot.call = lambda *a, **k: None
    robot.srv = Mock()
    robot.start("movej(...)")
    assert pick_runner.MOTION_SENT is True
    with pytest.raises(SystemExit) as caught:
        pick_runner.run_safely(lambda: (_ for _ in ()).throw(SystemExit("도착 불일치")))
    assert caught.value.code == "도착 불일치"
