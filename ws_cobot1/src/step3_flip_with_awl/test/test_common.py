"""팀 환경에서 python3 -m pytest test/test_common.py 실행.
ROS 연결 없이 잘못된 환경과 관절 한계 위반을 거부하는지 확인한다.
"""
import math

import pytest

from step3_flip_with_awl.common import checks

START = [0., 0., 90., 0., 90., 0.]  # 모의 관절각 J1~J6(도)


@pytest.mark.parametrize("domain,server,scope,client,allowed", [
    ("30", "", "LOCALHOST", "", True),
    ("30", "172.24.3.240:11811", "LOCALHOST", "TRUE", False),
    ("30", "172.24.3.240:11811", "", "TRUE", True),  # 팀 Discovery Server 설정 (~/.bashrc)
    ("30", "172.24.3.240:11811", "", "", False),
    ("30", "172.24.3.240:11811", "SUBNET", "TRUE", True),  # jazzy setup.bash 기본값
    ("31", "172.24.3.240:11811", "SUBNET", "TRUE", True),
    ("31", "172.24.3.240:11811", "", "TRUE", True),
    ("31", "172.24.3.240:11811", "LOCALHOST", "TRUE", False),
    ("31", "172.24.3.240:11811", "", "", False),
    ("31", "127.0.0.1:11811", "", "TRUE", False),
    ("31", "", "", "TRUE", False),
    ("32", "172.24.3.240:11811", "", "TRUE", False),
])
def test_environment(monkeypatch, domain, server, scope, client, allowed):
    """네트워크 연결 없이 로컬과 강의실 설정을 검사하고 혼합 설정을 거부한다."""
    monkeypatch.setenv("ROS_DOMAIN_ID", domain)
    monkeypatch.setenv("ROS_DISCOVERY_SERVER", server)
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", scope)
    monkeypatch.setenv("ROS_SUPER_CLIENT", client)
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    monkeypatch.delenv("ROS_LOCALHOST_ONLY", raising=False)
    if allowed:
        checks.check_environment()
    else:
        with pytest.raises(SystemExit):
            checks.check_environment()


@pytest.mark.parametrize("index,value", [(5, 356), (2, 150), (4, 1), (3, math.nan)])
def test_bad_joints(index, value):
    """관절 한계, 손목 특이점 근처와 잘못된 수치를 거부한다."""
    joints = START.copy()
    joints[index] = value
    with pytest.raises(SystemExit):
        checks.limits(joints)
