"""꼬치 집기용 DRL 조각. Python은 문자열을 만들고 컨트롤러가 순서대로 실행한다."""
from collections import namedtuple

from .config import HOME, P_HOME, P_GRIP, target_pose

# Modbus 그리퍼 실행 단계. kind 는 "drl"(로봇 프로그램) 또는 "grip"(PC 가 그리퍼 서비스 호출).
# drl 의 check: "home" = 끝나면 홈 도착 확인, "grip" = 파지점 도착 확인, None = 마지막 단계(최종 목표 확인).
# grip 의 value: "open" = 45 mm 열고 힘 40 N 으로 맞춤, "close" = 24 mm 로 닫기.
Step = namedtuple("Step", "kind value check")


def go_home(home_speed, clearance_speed):
    """빈 그리퍼를 홈으로 옮기고 관절각(0.2도)과 XYZ(축마다 1 mm)를 검사한다."""
    x, y = P_GRIP[:2]
    # 거치대 하단에서 시작하면 빈 그리퍼를 수직으로 빼고 홈으로 간다.
    j1, j2, j3, j4, j5, j6 = HOME
    return f"""home = {HOME}
home_xyz = {P_HOME[:3]}
joints = get_current_posj()
need_home = False
for i in range(6):
    if abs(joints[i] - home[i]) > 0.2:
        need_home = True
if need_home:
    start_pose, sol = get_current_posx(ref=DR_BASE)
    if abs(start_pose[0] - {x}) <= 1.0 and abs(start_pose[1] - {y}) <= 1.0 and start_pose[2] < {P_HOME[2] - 1}:
        clear_pose = posx(start_pose[0], start_pose[1], {P_HOME[2]}, start_pose[3], start_pose[4], start_pose[5])
        movel(clear_pose, v={clearance_speed:g}, a=20, ref=DR_BASE)
    movej(posj({j1}, {j2}, {j3}, {j4}, {j5}, {j6}), v={home_speed:g}, a=10)
    joints = get_current_posj()

pose, sol = get_current_posx(ref=DR_BASE)
at_home = True
for i in range(6):
    if abs(joints[i] - home[i]) > 0.2:
        at_home = False
for i in range(3):
    if abs(pose[i] - home_xyz[i]) > 1.0:
        at_home = False

"""


def approach(xy_speed, align_speed):
    """홈의 높이와 방향을 유지한 채 XY로 이동하고 꼬치 위에서 방향을 맞춘다."""
    # pose는 go_home에서 읽은 실제 좌표다. pose[2]는 높이, 뒤 세 값은 방향이다.
    # posx는 목표 자세, movel은 직선 이동, v는 속도, a는 가속도를 뜻한다.
    x, y, z, a, b, c = P_GRIP
    return f"""tp_log("XY approach")
across = posx({x}, {y}, pose[2], pose[3], pose[4], pose[5])
movel(across, v={xy_speed}, a=[60, 10], ref=DR_BASE)

tp_log("Align above skewer")
above = posx({x}, {y}, pose[2], {a}, {b}, {c})
movel(above, v={align_speed}, a=[20, 6], ref=DR_BASE)
"""


def descend(speed):
    """정렬한 방향을 유지하고 꼬치를 잡을 높이로 수직 하강한다."""
    x, y, z, a, b, c = P_GRIP
    return f"""tp_log("Vertical descent")
down = posx({x}, {y}, {z}, {a}, {b}, {c})
movel(down, v={speed}, a=[20, 6], ref=DR_BASE)

"""


def read_pose():
    """앞 프로그램이 끝난 뒤 새 프로그램에서 현재 자세를 다시 읽는다 (approach 가 pose 를 쓴다)."""
    return "pose, sol = get_current_posx(ref=DR_BASE)\n"


def home_check_log():
    """홈 도착 검사에 실패하면 기록만 남기고 끝낸다. PC 가 정지 후 다시 확인해 다음 단계를 막는다."""
    return 'if not at_home:\n    tp_log("Skipped: check home joints and TCP position")\n'


def lift_from_grip(speed, lift_mm):
    """파지 후 새 프로그램에서 상승한다. lift_mm None 이면 쓰는 above 를 다시 정의한다."""
    x, y, z, a, b, c = target_pose(None)
    return f"above = posx({x}, {y}, {z}, {a}, {b}, {c})\n" + lift(speed, lift_mm)


def lift(speed, lift_mm):
    """잡은 채 상승한다. 명시적 None은 하강 전 높이로 복귀하고 0이면 그대로 멈춘다."""
    x, y, z, a, b, c = target_pose(lift_mm)
    if lift_mm == 0:
        return ""
    if lift_mm is None:
        return f"""tp_log("Return to approach height")
movel(above, v={speed}, a=[20, 6], ref=DR_BASE)
"""
    return f"""tp_log("Vertical lift")
up = posx({x}, {y}, {z}, {a}, {b}, {c})
movel(up, v={speed}, a=[20, 6], ref=DR_BASE)
"""
