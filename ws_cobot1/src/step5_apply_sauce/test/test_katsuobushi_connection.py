"""실물 시작 조건이 쓰는 RG2 서비스 탐색(discover)의 지연, 중복, 미준비를 오프라인에서 검증한다.

ws_dsr·ws_cobot1 의 setup.bash 를 source 한 뒤 실행한다.
cd ws_cobot1/src/step5_apply_sauce
python3 -m pytest -q test/test_katsuobushi_connection.py
모의 시계와 모의 서비스만 사용한다. 탐색 중에는 제어와 상태 요청을 보내지 않아야 한다.
"""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy

from step5_apply_sauce import rg2_connection as trial
from step5_apply_sauce.katsuobushi import real as katsuobushi_real
from step5_apply_sauce.sauce import config


STATUS = trial.real_config.STATUS_SERVICE
COMMAND = trial.progressive_width.SERVICE


@pytest.fixture
def rig(monkeypatch):
    """실제 ROS 노드 대신 서비스 두 개와 모의 초 단위 시계를 준비한다."""
    node = Mock()
    command = Mock(srv_name=COMMAND)
    status = Mock(srv_name=STATUS)
    clients = {COMMAND: command, STATUS: status}
    node.create_client.side_effect = lambda kind, path: clients[path]
    node.count_services.return_value = 1
    for client in clients.values():
        client.service_is_ready.return_value = True
    data = dict(type="rg2/v1", unit=trial.real_config.UNIT, flags=0, width_mm=65)
    future = status.call_async.return_value
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(success=True, message=json.dumps(data))
    robot = katsuobushi_real.Robot(node, config.GRIP_TCP)
    clock = SimpleNamespace(seconds=0.0)

    def advance(seconds):
        """모의 시간만 지정된 초만큼 진행한다."""
        clock.seconds = round(clock.seconds + seconds, 8)

    monkeypatch.setattr(trial, "monotonic", lambda: clock.seconds)
    monkeypatch.setattr(trial, "sleep", advance)
    monkeypatch.setattr(rclpy, "spin_until_future_complete", Mock())
    yield SimpleNamespace(robot=robot, node=node, clock=clock, status=status, future=future)
    command.call_async.assert_not_called()
    assert status.call_async.call_count <= 1
    assert set(robot.clients) == {COMMAND, STATUS}


@pytest.mark.parametrize("delay", [0, 8])
def test_ready(rig, delay, capsys):
    """즉시 연결과 8초 지연 모두 준비 직후 반환하고 상태는 읽지 않는다."""
    def count(path):
        """상태 서비스만 늦게 나타나도록 한다."""
        if path == STATUS and rig.clock.seconds < delay:
            return 0
        return 1

    rig.node.count_services.side_effect = count
    trial.discover(rig.robot)
    assert rig.clock.seconds == delay
    rig.status.call_async.assert_not_called()
    assert "[확인]" in capsys.readouterr().out


@pytest.mark.parametrize("path", [COMMAND, STATUS])
@pytest.mark.parametrize("count,reason,elapsed", [(0, "미발견", 15), (2, "중복", 0)])
def test_provider_count(rig, path, count, reason, elapsed):
    """미발견은 15초 후, 중복은 즉시 원인을 구분하고 조회 전에 중단한다."""
    rig.node.count_services.side_effect = lambda name: count if name == path else 1
    with pytest.raises(SystemExit, match=path + ".*" + reason):
        trial.discover(rig.robot)
    assert rig.clock.seconds == elapsed
    rig.status.call_async.assert_not_called()


def test_unready(rig):
    """제공자가 있어도 클라이언트가 연결되지 않으면 미발견과 구분한다."""
    rig.status.service_is_ready.return_value = False
    with pytest.raises(SystemExit, match="연결 미준비"):
        trial.discover(rig.robot)
    assert rig.clock.seconds == 15
    rig.status.call_async.assert_not_called()
