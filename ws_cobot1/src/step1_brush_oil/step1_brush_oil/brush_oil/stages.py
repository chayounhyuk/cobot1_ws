"""붓 공정 전체를 실행 단계로 묶고, 각 단계를 로봇 제어기에 보낼 동작 목록으로 바꾼다. 로봇과 통신하지 않는다.

그리퍼(RG2)는 DRL이 아니라 서비스로 움직이므로, 그리퍼 명령이 나오는 곳에서 DRL 프로그램을 끊는다.
실행 단계(대괄호 하나가 DRL 프로그램 하나):
  1. 붓 집기: [현재 자세 → 접근점 (관절 이동)] → 30 mm 열기 → 힘 30 N → [50 mm 진입] → 12 mm 잡기
  2. 빼내기·붓칠: [Z+10 → X+20 → Z-5 → -Y100 → TCP·툴 무게를 붓으로 → 2판 네 구멍 칠하기]
  3. 반납·홈: [TCP·툴 무게를 그리퍼로 → 빼낸 자리 위 → +Y100 → Z+5 → X-20 → Z-10] → 30 mm 열기 → [50 mm 이탈 → 홈]

동작 하나의 모양:
  ("drl", 설명, 프로그램 문자열, 끝 목표 자세, 끝 목표의 TCP 이름)
  ("gripper", 설명, RG2 목표 폭 mm)
  ("force", 설명, RG2 파지 힘 N)
"""
from . import config, drl, paint, pick, put_back


def drl_action(label, steps, tcp):
    """DRL로 보낼 단계 목록을 ("drl", 설명, 프로그램, 끝 목표 자세, 끝 목표 TCP) 동작 하나로 만든다.

    tcp는 프로그램 시작 TCP다. 단계 안의 "tcp" 단계를 따라가며 끝났을 때의 TCP를 정한다.
    끝 목표 자세는 마지막 이동("joint"/"move"/"j6") 단계의 목표다.
    """
    lines = []
    goal = None
    for step in steps:
        lines.append(drl.step_line(step, goal))
        if step[0] == "tcp":
            tcp = step[2]
        elif step[0] != "tool":
            goal = step[2]
    return ("drl", label, drl.program(lines), goal, tcp)


def rg2_action(step):
    """그리퍼 단계 하나를 ("gripper" 또는 "force", 설명, 값) 동작으로 만든다."""
    return (step[0], step[1], step[2])


def stages():
    """실물 실행 단계를 [(단계 이름, [동작, ...]), ...]로 반환한다. 순서대로 실행하면 붓 공정 한 번이 끝난다."""
    grip_tcp = config.GRIP_TCP
    opening = pick.open_steps()
    pick_stage = [
        drl_action("현재 자세 → 붓 앞 접근점 (관절 이동)", pick.approach_steps(), grip_tcp),
        rg2_action(opening[0]),
        rg2_action(opening[1]),
        drl_action("붓으로 50 mm 진입", pick.enter_steps(), grip_tcp),
        rg2_action(pick.grip_steps()[0]),
    ]
    paint_stage = [
        drl_action("빼내기 + 2판 붓칠", pick.pull_out_steps() + paint.paint_steps(), grip_tcp),
    ]
    return_stage = [
        drl_action("TCP/툴 무게 그리퍼 · 거치대에 붓 꽂기", put_back.plant_steps(), grip_tcp),
        rg2_action(put_back.release_steps()[0]),
        drl_action("빈 그리퍼 50 mm 이탈 → 홈", put_back.leave_steps(), grip_tcp),
    ]
    pull = f"Z+{config.LIFT_MM:g}, X+{config.SHIFT_MM:g}, Z-{config.LOWER_MM:g}, -Y{config.PULL_OUT_MM:g}"
    return [
        ("1. 붓 집기", pick_stage),
        (f"2. 붓 빼내기({pull}) · TCP/툴 무게 Brush · 2판 붓칠", paint_stage),
        ("3. 붓 반납 · 홈 복귀", return_stage),
    ]


def all_steps():
    """가상 재생용: 공정 전체 단계를 순서대로 한 목록으로 반환한다(그리퍼·TCP 단계 포함, 좌표는 단계별 TCP 기준)."""
    steps = []
    steps.extend(pick.approach_steps())
    steps.extend(pick.open_steps())
    steps.extend(pick.enter_steps())
    steps.extend(pick.grip_steps())
    steps.extend(pick.pull_out_steps())
    steps.extend(paint.paint_steps())
    steps.extend(put_back.plant_steps())
    steps.extend(put_back.release_steps())
    steps.extend(put_back.leave_steps())
    return steps
