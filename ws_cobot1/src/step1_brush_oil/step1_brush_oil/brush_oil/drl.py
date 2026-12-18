"""두산 로봇 언어(DRL) 문장을 만드는 함수 모음. 로봇과 통신하지 않는다.

Python은 문자열만 만들고 실제 이동은 로봇 제어기가 실행한다. 컨트롤러 호환을 위해 DRL 안에는 한글을 넣지 않는다.
단계(step) 한 줄은 (종류, 설명, 값, 속도, 가속도) 다섯 칸이다. 종류별 DRL:
  "joint" → movejx (현재 자세에서 목표 자세로 관절 이동, 속도 도/s)
  "move"  → movel  (Base 기준 직선 이동, 속도 mm/s 또는 [직선 mm/s, 회전 도/s])
  "j6"    → movej  (J6만 상대 회전, 속도 도/s)
  "tcp"   → set_tcp("이름"),  "tool" → set_tool("이름")
그리퍼 명령("gripper", "force")은 DRL이 아니라 RG2 서비스로 보내므로 여기서 다루지 않는다.
"""
from . import config, frames


def numbers(pose):
    """자세 값들을 소수 6자리 글자로 바꿔 쉼표로 잇는다. 예: [1, 2] → "1.000000, 2.000000"."""
    texts = []
    for value in pose:
        texts.append(f"{value:.6f}")
    return ", ".join(texts)


def movel(goal, speed, accel):
    """Base 기준 절대 좌표로 직선 이동하는 movel 한 줄을 만든다."""
    return f"movel(posx({numbers(goal)}), v={speed}, a={accel}, ref=DR_BASE)"


def movejx(goal, speed, accel):
    """현재 자세(어디든)에서 목표 자세까지 관절 이동하는 movejx 한 줄을 만든다. 관절 해 번호는 APPROACH_SOL."""
    return f"movejx(posx({numbers(goal)}), v={speed}, a={accel}, ref=DR_BASE, sol={config.APPROACH_SOL})"


def movej_j6(degree, speed, accel):
    """J6만 degree(도) 상대 회전하는 movej 한 줄을 만든다."""
    return f"movej(posj(0.0, 0.0, 0.0, 0.0, 0.0, {degree:.6f}), v={speed}, a={accel}, mod=DR_MV_MOD_REL)"


def setting(kind, name):
    """TCP("tcp") 또는 툴 무게("tool")를 펜던트 등록 이름으로 바꾸는 DRL 한 줄을 만든다."""
    if kind == "tool":
        return f'set_tool("{name}")'
    return f'set_tcp("{name}")'


def j6_degree(before, goal):
    """붓 끝 자세 before → goal 사이에 J6가 도는 각도(도, 소수 3자리)를 반환한다.

    그리퍼 좌표로 바꾸면 J6 회전은 C 값 차이로만 나타난다. -180~180도 경계를 넘으면 360도를 더하거나 뺀다.
    """
    change = frames.brush_to_grip(goal)[5] - frames.brush_to_grip(before)[5]
    while change > 180.0:
        change -= 360.0
    while change < -180.0:
        change += 360.0
    return round(change, 3)


def step_line(step, before):
    """단계 한 줄을 DRL 한 줄로 바꾼다. before는 직전 이동 목표 자세다("j6" 회전 각도 계산에만 쓴다)."""
    kind, _, value, speed, accel = step  # _ : 쓰지 않는 칸(설명)
    if kind == "joint":
        return movejx(value, speed, accel)
    if kind == "j6":
        return movej_j6(j6_degree(before, value), speed, accel)
    if kind == "tcp" or kind == "tool":
        return setting(kind, value)
    return movel(value, speed, accel)


def header():
    """모든 DRL 프로그램 첫 줄들: 전체 속도 비율, 그리퍼 툴 무게, 그리퍼 TCP(프로그램마다 같은 상태에서 시작)."""
    return [
        f"change_operation_speed({config.SPEED_PERCENT})",
        setting("tool", config.GRIP_TOOL_WEIGHT),
        setting("tcp", config.GRIP_TCP),
    ]


def program(lines):
    """DRL 줄 목록 앞에 header()를 붙여 로봇 제어기에 보낼 프로그램 문자열 하나로 만든다."""
    return "\n".join(header() + lines) + "\n"
