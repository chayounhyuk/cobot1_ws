"""팀 M0609 관절 모델(URDF)을 읽는 오프라인 검사용 도구. ROS 노드 연결은 필요 없다.

2026-12-16 step3 test/robot_model.py에서 옮겼다. 원본은 저장소 경로로 URDF를 찾았지만, 여기서는 설치된
dsr_description2 패키지의 share 폴더에서 같은 m0609.urdf를 찾는다(teamsod로 ws_dsr 환경을 불러와야 한다).
"""
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def urdf_path():
    """설치된 dsr_description2의 m0609.urdf 경로를 반환한다. 없으면 중단한다."""
    from ament_index_python.packages import get_package_share_directory

    path = os.path.join(get_package_share_directory("dsr_description2"), "urdf", "m0609.urdf")
    if not os.path.exists(path):
        raise SystemExit(f"M0609 URDF를 찾지 못했습니다: {path}")
    return path


def model():
    """M0609의 회전 관절 6개 (원점 위치 mm, 고정 회전) 목록을 반환한다. 모든 관절은 자기 Z축으로 돈다."""
    frames = []
    for joint in ET.parse(urdf_path()).findall("joint[@type='revolute']"):
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ") * 1000
        rpy = np.fromstring(origin.get("rpy"), sep=" ")
        assert joint.find("axis").get("xyz") == "0 0 1"
        frames.append((xyz, Rotation.from_euler("xyz", rpy)))
    assert len(frames) == 6
    return frames
