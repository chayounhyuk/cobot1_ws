"""홈 출발 시험에서만 쓰는 GripperDA_v1 기준 박스 이동량과 경로."""

from . import real_path

BOX_DX_MM = -50.0  # 박스와 도포 영역을 Base X 음의 방향으로 옮길 거리(mm)


def plan():
    """새로 계산한 경로에서 박스 도착부터 역회전까지의 X만 옮긴다."""
    start, phases = real_path.plan()
    # 이송의 첫 점은 소스통 상공이고 두 번째 점이 박스 위다.
    box = phases[1][2][1]
    box[0] += BOX_DX_MM
    for _, _, goals in phases[2:7]:
        for pose in goals:
            pose[0] += BOX_DX_MM
    return start, phases
