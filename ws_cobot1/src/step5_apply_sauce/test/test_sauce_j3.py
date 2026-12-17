"""teamsod 후 pytest -qs test/test_sauce_j3.py. 사용자 출발 자세와 팀 URDF로 도달 범위 비교.
로봇 연결과 명령 전송 없이 현재 도포 경로와 가상 박스 이동을 비교한다.
"""
import math
import numpy as np
import pytest
from robot_common.geometry import rotation
from robot_common.poses import HOME, P_HOME
from scipy.spatial.transform import Rotation
from step5_apply_sauce.sauce import real_path

# 사용자 출발점 관절 J1~J6(도), GripperDA_v1 Base TCP(mm, 도)
JOINTS = [-14.15, 45.42, 74.38, 86.17, 96.92, -30.05]
TCP = [629.96, 183.87, 241.7, 83.72, 90.0, 90.0]


def wrist_geometry(frames, joints, tcp):
    """출발 자세에서 손목 중심을 구하고 도구 좌표계로 환산한 오프셋과 거리 상한을 반환한다."""
    xyz = np.zeros(3)
    rot = Rotation.identity()
    for (origin, fixed), angle in zip(frames[:5], joints):
        xyz += rot.apply(origin)
        rot = rot * fixed * Rotation.from_euler("z", angle, degrees=True)
    offset = rotation(tcp).inv().apply(xyz - tcp[:3])
    # J2의 회전 반경까지 모두 더한 보수적인 기하학적 최대 거리다.
    bound = sum(np.linalg.norm(frame[0]) for frame in frames[1:5])
    return offset, bound


@pytest.mark.parametrize("joints,tcp", [(JOINTS, TCP), (HOME, P_HOME)])
def test_stroke_reach(monkeypatch, joints, tcp):
    """박스가 Base X 음의 방향으로 옮겨질 때 손목 거리 변화를 출력한다."""
    from robot_common.m0609_model import model
    frames = model()
    offset, bound = wrist_geometry(frames, joints, tcp)
    print("기준 관절각", joints)
    print("손목 오프셋", offset, "거리 상한", bound)
    start, phases = real_path.plan()
    assert math.dist(start[:3], TCP[:3]) < 1
    points = phases[3][2] + phases[4][2]
    maxima = []
    for shift in [0, 20, 40, 50, 60, 70]:
        distances = []
        for pose in points:
            wrist = pose[:3] + rotation(pose).apply(offset)
            wrist[0] -= shift
            distances.append(math.dist(wrist, frames[0][0]))
        maxima.append(max(distances))
        outside = [i for i, d in enumerate(distances) if d > bound]
        print("X 이동", -shift, "최대", round(max(distances), 2), "최대 지점", np.argmax(distances),
              "상한 초과", len(outside), "점 번호", outside)
        assert len(distances) == 49 and all(map(math.isfinite, distances))
    assert all(b < a for a, b in zip(maxima, maxima[1:]))
