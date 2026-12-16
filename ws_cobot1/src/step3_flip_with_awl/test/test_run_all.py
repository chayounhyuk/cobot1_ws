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
    monkeypatch.setattr(roll_trial, "trial", lambda rb, cs, step: order.append(("trial", list(cs), step)))
    if pick_ok:
        run_all.main()
        assert order == ["env", "pick", "connect", ("trial", cells, step)]
    else:
        with pytest.raises(SystemExit):
            run_all.main()
        assert order == ["env", "pick"]
