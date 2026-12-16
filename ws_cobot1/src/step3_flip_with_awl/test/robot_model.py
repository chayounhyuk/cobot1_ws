"""팀 M0609의 오프라인 경로 검사용 모델을 읽는다. ROS 연결은 필요 없다."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def model():
    """팀 M0609의 관절 원점과 회전축을 읽어 mm 단위 변환을 준비한다."""
    root = Path(__file__).resolve().parents[4]
    path = root / "ws_dsr/src/doosan-robot2/dsr_description2/urdf/m0609.urdf"
    frames = []
    for joint in ET.parse(path).findall("joint[@type='revolute']"):
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ") * 1000
        rpy = np.fromstring(origin.get("rpy"), sep=" ")
        assert joint.find("axis").get("xyz") == "0 0 1"
        frames.append((xyz, Rotation.from_euler("xyz", rpy)))
    assert len(frames) == 6
    return frames
