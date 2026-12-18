"""가쓰오부시 실물 시험의 도착 검사와 실행 기록. 서비스 조회만 하며 이동을 요청하지 않는다."""
from datetime import datetime
import json
import math
from pathlib import Path
import time

from robot_common import checks
from robot_common.geometry import rotation, verify
from robot_common.poses import HOME

# 연속 두 측정의 변화량 비교용 시험 기준. 목표 오차는 기존 1 mm, 1도를 유지한다.
INTERVAL = 0.3  # 2026-12-18 cha: 0.2 → 0.3 (드라이버 조회 줄이기)
STABLE_MM = 0.2
STABLE_DEG = 0.2


class RunLog:
    """실행마다 새 파일에 한 줄씩 기록한다."""

    def __init__(self):
        """첫 동작 전에 파일 생성과 쓰기 권한을 확인한다."""
        folder = Path.home() / "team_project" / "logs" / "katsuobushi"
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / (datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".jsonl")
        self.path.touch(exist_ok=False)
        print("실행 기록", self.path, flush=True)

    def write(self, event, **values):
        """상태마다 시각과 측정값을 즉시 저장한다."""
        row = dict(time=datetime.now().astimezone().isoformat(), event=event, **values)
        with self.path.open("a", encoding="utf-8") as stream:
            print(json.dumps(row, ensure_ascii=False), file=stream)


def wait_stop(robot):
    """DRL 실행을 관측한 뒤 정지 상태가 될 때까지 기다린다."""
    start = time.monotonic()
    playing = False
    while time.monotonic() - start < 180:
        state = robot.call(robot.srv.GetDrlState, "drl/get_drl_state").drl_state
        if state == 0:
            if not playing:
                print("DRL 상태 실행")
            playing = True
        elif state in (1, 3):
            if playing:
                print("DRL 상태 정지")
                return
            if time.monotonic() - start > 5:
                raise SystemExit("DRL 실행 상태 미확인")
        else:
            raise SystemExit(f"DRL 상태 {state} · 다음 명령 취소")
        time.sleep(INTERVAL)
    raise SystemExit("DRL 종료 시간 초과 · 동작이 계속될 수 있습니다.")


def measure(log, label, index, joints, pose, target, expected):
    """목표 대비 실측 차이를 Base mm와 관절 각도로 남긴다."""
    delta = [pose[i] - target[i] for i in range(3)]
    distance = math.dist(target[:3], pose[:3])
    angle = math.degrees((rotation(target).inv() * rotation(pose)).magnitude())
    joint_error = math.dist(joints, expected)
    log.write("측정", label=label, sample=index, target=target, expected=expected,
              pose=pose, joints=joints, delta_xyz=delta, distance_mm=distance,
              angle_deg=angle, joint_error_deg=joint_error)
    print(f"{label} · 측정 {index} · XYZ 오차 {distance:.2f} mm · 회전 {angle:.2f}° · 관절 {joint_error:.2f}°")


def confirm(robot, log, label, target, expected):
    """정지 직후와 이후 두 번을 기록하고 안정된 두 측정이 모두 목표에 맞아야 통과한다."""
    wait_stop(robot)
    first = checks.read_pose(robot.call)
    checks.limits(first[0])
    checks.check_values(first[1])
    measure(log, label, 0, *first, target, expected)
    readings = []
    for index in (1, 2):
        time.sleep(INTERVAL)
        joints, pose = checks.snapshot(robot)
        measure(log, label, index, joints, pose, target, expected)
        readings.append((joints, pose))
    for joints, pose in readings:
        verify(pose, target)
        if math.dist(joints, expected) > 1 or math.dist(joints, HOME) <= 0.2:
            raise SystemExit(f"{label} 도착 관절 자세 불일치")
    (q1, p1), (q2, p2) = readings
    angle = math.degrees((rotation(p1).inv() * rotation(p2)).magnitude())
    if (math.dist(q1, q2) > STABLE_DEG or math.dist(p1[:3], p2[:3]) > STABLE_MM
            or angle > STABLE_DEG):
        raise SystemExit(f"{label} 정지 후 관절 또는 TCP 변화 · 후속 명령 취소")
