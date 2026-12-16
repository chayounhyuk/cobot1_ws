"""굴리기 경로와 명령의 오프라인 비교. 팀 환경과 SciPy가 필요하다.
python3 - < test/compare_roll.py 를 두 사본에서 각각 실행해 칸별 해시를 비교한다.
ROS 없이 칸별 고정 좌표, 후퇴 경로, DRL 의 해시가 일치해야 한다.
"""
import hashlib
import json

from step3_flip_with_awl.roll import config as c
from step3_flip_with_awl.roll.drl import build
from step3_flip_with_awl.roll.path import exit_stages, stop_heights


def compare():
    """칸마다 좌표, 정지 높이별 후퇴 구간, DRL 을 빠짐없이 기록한다."""
    for name in c.ORDER:
        p = c.plan(name)
        exits = [exit_stages(p, z) for z in stop_heights(p)]
        output = [list(p), exits, build(p, list(p.ref_j))]
        digest = hashlib.sha256(json.dumps(output).encode()).hexdigest()
        print(name, digest)


if __name__ == "__main__":
    compare()
