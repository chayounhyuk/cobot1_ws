"""지그재그의 역기구학·정기구학 검사에서 오류가 발생한 위치를 기록한다."""
import math
from robot_common import motion_settings as settings
from . import real_path


def sample_labels(before, goals):
    """기존 직선 검사와 같은 간격으로 경유점과 구간 내 표본 번호를 준비한다."""
    labels = []
    for number, goal in enumerate(goals, 1):
        distance = math.dist(before[:3], goal[:3])
        count = max(1, math.ceil(distance / settings.STEP))
        for step in range(1, count + 1):
            labels.append(f"경유점 {number}/{len(goals)} · 표본 {step}/{count}")
        before = goal
    return labels


def predict(before, phase, current, inverse, forward):
    """실제 검사 함수를 한 번 실행하고 실패한 경우에만 그때의 계산값을 표시한다."""
    labels = sample_labels(before, phase[2])
    index = -1
    target = before
    angles = current
    restored = None

    def solve(pose):
        """마지막으로 요청한 목표와 관절각을 보관한다."""
        nonlocal index, target, angles, restored
        index += 1
        target = pose
        restored = None
        angles = None
        angles = inverse(pose)
        return angles

    def restore(joints):
        """요청한 관절각과 제어기가 복원한 TCP를 보관한다."""
        nonlocal angles, restored
        angles = list(joints)
        restored = forward(joints)
        return restored

    try:
        return real_path.predict(before, [phase], current, solve, restore)[0]
    except SystemExit as error:
        label = labels[index] if 0 <= index < len(labels) else "지그재그 진입점"
        lines = [label, str(error).removeprefix("1구간 "), f"목표 TCP {target}"]
        if angles is not None:
            lines.append(f"계산 관절각 {angles}")
        if restored is not None:
            lines.append(f"복원 TCP {restored}")
        raise SystemExit("\n".join(lines)) from error
