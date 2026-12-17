"""teamsod 후 pytest로 실행한다. 모의 서비스와 임시 폴더로 도착 검사 및 기록을 검증한다."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from step5_apply_sauce.katsuobushi import arrival
from step5_apply_sauce.katsuobushi import real as trial

Q = trial.START_JOINTS
TARGET = trial.k.approach_points()[0]


def shifted(dx):
    """X 오차를 가진 측정값을 만든다."""
    pose = TARGET.copy()
    pose[0] += dx
    return Q, pose


@pytest.fixture
def arm(monkeypatch, tmp_path):
    """모의 DRL 실행·정지와 첫 좌표 오차를 재현한다."""
    monkeypatch.setattr(arrival.Path, "home", lambda: tmp_path)
    monkeypatch.setattr(arrival.time, "sleep", Mock())
    monkeypatch.setattr(arrival.checks, "read_pose", Mock(return_value=shifted(5)))
    monkeypatch.setattr(arrival.checks, "snapshot", Mock())
    robot = Mock()
    robot.call.side_effect = [SimpleNamespace(drl_state=0), SimpleNamespace(drl_state=1)]
    return robot


def test_record(arm):
    """첫 측정 뒤 안정된 두 값과 목표 오차가 파일에 모두 기록된다."""
    log = arrival.RunLog()
    arrival.checks.snapshot.side_effect = [shifted(.01), shifted(.03)]
    arrival.confirm(arm, log, "도포", TARGET, Q)
    rows = [json.loads(line) for line in log.path.read_text().splitlines()]
    assert [r["distance_mm"] for r in rows] == pytest.approx([5, .01, .03])
    assert rows[0]["expected"] == Q
    assert rows[0]["target"] == TARGET
    arm.start.assert_not_called()


@pytest.mark.parametrize("a,b", [(1.1, 1.1), (0, 1.1), (0, .4)])
def test_bad_arrival(arm, a, b):
    """목표 불일치 또는 측정값 변동 시 후속 이동을 막는다."""
    arrival.checks.snapshot.side_effect = [shifted(a), shifted(b)]
    with pytest.raises(SystemExit):
        arrival.confirm(arm, arrival.RunLog(), "도포", TARGET, Q)
    arm.start.assert_not_called()


def test_timeout(arm):
    """상태 조회 시간 초과 후 재조회하거나 동작을 보내지 않는다."""
    arrival.checks.snapshot.side_effect = SystemExit("통신 시간 초과")
    with pytest.raises(SystemExit, match="통신 시간 초과"):
        arrival.confirm(arm, arrival.RunLog(), "도포", TARGET, Q)
    arrival.checks.snapshot.assert_called_once()
    arm.start.assert_not_called()


def test_fast_shake():
    """빠른 시험 옵션은 도포 왕복 외의 명령을 변경하지 않는다."""
    for kind in ("line", "joint", "entry", "spline", "approach"):
        args = kind, TARGET, Q, [Q, Q]
        normal = trial.drl(*args)
        fast = trial.drl(*args, fast=True)
        if kind == "spline":
            assert "vel=60, acc=30" in normal
            assert "vel=65, acc=35" in fast
        else:
            assert normal == fast
