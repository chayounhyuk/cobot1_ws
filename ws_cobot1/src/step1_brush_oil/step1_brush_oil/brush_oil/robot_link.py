"""로봇·그리퍼와 통신하는 함수 모음. step1 안의 다른 파일은 통신이 필요하면 이 파일만 부른다.

통신 기능은 모두 robot_common(공용)에서 가져온다. 다른 step 패키지는 import하지 않는다(2026-12-16 정리).
  - robot_common.connection: 연결·해제, 자세·관절 조회, DRL 실행 대기
  - robot_common.robot_mode: 실물 제어기, 정지·대기와 자동 모드 확인    robot_common.tcp: 현재 TCP 조회
  - robot_common.rg2: RG2 명령 서비스 확인, 명령 보내기, 상태 조회
이 파일에 남은 step1 전용 기능: 붓 TCP 좌표 변환을 쓰는 도착 확인(check_arrival), 접근점 해 번호로 관절 계산(solve_joints).
ROS 관련 import는 함수 안에서 한다. 그래서 이 파일을 불러오는 것만으로는 ROS에 연결하거나 로봇을 움직이지 않는다.
"""
import math

from robot_common import connection, geometry, rg2
from robot_common.config import AUTOMATIC  # 두산 자동 모드 번호(1)
from robot_common.robot_mode import require_idle_mode, require_real
from robot_common.tcp import current_tcp  # noqa: F401  현재 TCP 이름 조회. cycle.py도 robot_link.current_tcp로 쓴다

from . import config, frames


# ── 연결 ────────────────────────────────────────────────────────
def connect(node_name):
    """ROS 환경을 검사하고 노드를 만들어 (노드, 로봇 통신 객체)를 반환한다. 로봇을 움직이지 않는다.

    공정 TCP는 GripperDA_v1(config.GRIP_TCP)이다. 끝나면 반드시 disconnect(노드)를 불러 PC 쪽 통신 자원을 정리한다.
    """
    return connection.connect(node_name, config.GRIP_TCP)


def disconnect(node):
    """노드를 닫고 ROS를 종료한다. PC 쪽 통신 정리일 뿐 로봇 정지 명령이 아니다."""
    connection.disconnect(node)


# ── 로봇 상태 조회 (움직이지 않음) ───────────────────────────────
def check_ready(robot):
    """실물 제어기이고, DRL과 로봇이 정지·대기 상태이며, 자동 모드인지 확인한다. 아니면 중단(SystemExit)한다.

    robot_common 공용 검사를 그대로 쓴다(모든 step과 같은 기준). 로봇을 움직이지 않는다.
      require_real: 실물 제어기가 아니면(가상 에뮬레이터 등) "실물 제어기 미확인"으로 중단
      require_idle_mode: 정지·대기가 아니거나 자동 모드(AUTOMATIC = 1)가 아니면 "운전 모드 불일치"로 중단
    """
    require_real(robot)
    require_idle_mode(robot, AUTOMATIC)


def read_joints(robot):
    """현재 관절각 J1~J6(도)을 리스트로 반환한다(robot_common.connection.current_joints)."""
    return connection.current_joints(robot)


def read_pose(robot):
    """현재 TCP의 Base 기준 자세 [X, Y, Z(mm), A, B, C(도)]를 반환한다(robot_common.connection.current_pose)."""
    return connection.current_pose(robot)


def solve_joints(robot, pose):
    """Base 기준 자세 pose의 관절각(도)을 제어기에게 계산시켜 반환한다(해 번호 APPROACH_SOL, 현재 TCP 기준)."""
    values = []
    for value in pose:
        values.append(float(value))
    reply = robot.call(robot.srv.Ikin, "motion/ikin", pos=values, sol_space=config.APPROACH_SOL, ref=0)
    return list(reply.conv_posj)


# ── DRL 실행 (로봇이 움직임) ─────────────────────────────────────
def wait_program(robot):
    """DRL 프로그램이 실행됐다가 정지할 때까지 기다린다. 시간이 지나면 재전송하지 않고 중단한다.

    robot_common.connection.wait_program을 그대로 쓴다(시작 확인 5초, 전체 600초, robot_common/config.py).
    """
    connection.wait_program(robot)


def angle_between(first, second):
    """두 자세 [A, B, C](도)의 회전 차이(도)를 반환한다. ZYZ 표현이 달라도 같은 회전이면 0이다."""
    return geometry.angle_between(first, second)


def expected_in(tcp, goal, goal_tcp):
    """goal_tcp 기준 목표 자세를 지금 읽은 TCP(tcp) 기준으로 바꿔 반환한다. 모르는 TCP 조합이면 중단한다."""
    if tcp == config.GRIP_TCP and goal_tcp == config.BRUSH_TCP:
        return frames.brush_to_grip(goal)
    if tcp == config.BRUSH_TCP and goal_tcp == config.GRIP_TCP:
        return frames.grip_to_brush(goal)
    raise SystemExit(f"예상하지 못한 TCP {tcp!r}. 중단합니다.")


def check_arrival(robot, goal, goal_tcp):
    """프로그램이 끝난 뒤 현재 위치가 목표와 같은지 확인한다. 다르면 중단한다.

    읽은 TCP가 목표 TCP와 같으면 1 mm·1도로 비교한다. 다르면(DRL의 set_tcp가 끝난 뒤 유지되지 않는 경우 등)
    목표를 읽은 TCP 좌표로 계산해 바꾸고 위치만 3 mm로 비교한다(그리퍼 오프셋이 추정값이라서).
    """
    tcp = current_tcp(robot)
    pose = read_pose(robot)
    print(f"  도착 확인 · TCP {tcp} · 현재 {[round(v, 2) for v in pose]}")
    if tcp == goal_tcp:
        error = math.dist(pose[:3], goal[:3])
        turn = angle_between(pose[3:], goal[3:])
        if error > config.SAME_TCP_TOL_MM or turn > config.ANGLE_TOL_DEG:
            raise SystemExit(f"목표와 다릅니다 · {error:.2f} mm, {turn:.2f}도. 중단합니다.")
        return
    expected = expected_in(tcp, goal, goal_tcp)
    error = math.dist(pose[:3], expected[:3])
    print(f"  (TCP가 달라 계산으로 비교 · 차이 {error:.2f} mm)")
    if error > config.CONVERTED_TOL_MM:
        raise SystemExit(f"목표와 다릅니다 · {error:.2f} mm. 중단합니다.")


def run_drl(robot, label, code, goal, goal_tcp):
    """대기 상태를 확인하고 DRL 프로그램을 한 번 보낸 뒤, 끝날 때까지 기다려 도착 위치를 확인한다. 로봇이 움직인다."""
    print(f"[DRL] {label}")
    check_ready(robot)
    robot.start(code)
    wait_program(robot)
    check_arrival(robot, goal, goal_tcp)


# ── RG2 그리퍼 통신 ─────────────────────────────────────────────
def check_rg2_service(robot):
    """RG2 명령 서비스가 하나 있는지 확인한다. 그리퍼를 움직이지 않는다(robot_common.rg2)."""
    rg2.check_service(robot)


def send_rg2(robot, command):
    """RG2 서버에 명령 글자 하나를 보낸다. 숫자는 목표 폭(0.1 mm 단위), "i"/"d"는 힘 2.5 N 올림/내림이다."""
    rg2.send(robot, command)


def read_rg2(robot):
    """RG2 상태를 한 번 읽어 (동작 중, 파지 감지, 폭 mm)를 반환한다(robot_common.rg2)."""
    return rg2.read_status(robot)
