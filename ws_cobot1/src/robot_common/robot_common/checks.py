"""전송 전에 ROS 환경, 좌표 값과 관절각을 확인한다. 로봇 상태를 변경하지 않는다.

2026-12-16 step3 common/checks.py에서 같은 내용으로 옮겼다.
"""
import math
import os

from . import motion_settings as c
from .geometry import verify

CLASSROOM_SERVER = "172.24.3.240:11811"  # 강의실 Discovery Server 주소


def check_values(values):
    """관절각이나 자세에 누락된 값, 무한대 또는 잘못된 숫자가 있으면 중단한다."""
    if len(values) != 6:
        raise SystemExit("좌표 6개가 필요합니다.")
    for value in values:
        if not math.isfinite(value):
            raise SystemExit("좌표를 확인할 수 없습니다.")


def read_pose(call):
    """관절각과 Base 기준 TCP 좌표를 읽어 터미널에 표시하고 (관절각, 자세)를 반환한다. call은 robot.call이다."""
    from dsr_msgs2.srv import GetCurrentPosj, GetCurrentPosx
    joints = list(call(GetCurrentPosj, "aux_control/get_current_posj").pos)
    pose = list(call(GetCurrentPosx, "aux_control/get_current_posx",
                     ref=0).task_pos_info[0].data[:6])
    print("현재 관절각", [round(x, 2) for x in joints])
    print("현재 TCP", [round(x, 2) for x in pose])
    return joints, pose


def snapshot(robot, expected=None):
    """첫 조회는 현재 자세를 읽고 이후에는 지정한 자세와의 오차(1 mm, 1도)도 확인한다."""
    robot.check_controller()
    system = robot.call(robot.srv.GetRobotSystem, "system/get_robot_system")
    if system.robot_system != 0:
        raise SystemExit("실물 제어기 미확인")
    joints, pose = read_pose(robot.call)
    limits(joints)
    check_values(pose)
    if expected is not None:
        verify(pose, expected)
    return joints, pose


def check_local_environment():
    """팀 도메인 30과 로컬 탐색 설정(teamsod)을 확인한다."""
    if os.getenv("ROS_DOMAIN_ID") != "30" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("새 터미널에서 teamsod를 먼저 실행하세요.")
    for name in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        if os.getenv(name):
            raise SystemExit(f"{name} 설정이 있어 가상 시험을 중단합니다.")


def check_environment():
    """도메인 30 로컬 환경(teamsod), 또는 강의실 서버를 명시한 도메인 30·31만 허용한다.

    2026-12-16 (cha): step3 common/checks.py 와 같은 기준으로 맞춤. 로봇 랜선 PC 의 bringup 이 도메인 30 +
    강의실 Discovery Server 로 떠 있어 이 설정도 허용한다. ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET 은
    /opt/ros/jazzy/setup.bash 가 비어 있을 때 넣는 기본값이라 허용한다 (LOCALHOST 등 다른 값은 거부).
    """
    domain = os.getenv("ROS_DOMAIN_ID")
    if domain == "30" and not os.getenv("ROS_DISCOVERY_SERVER"):
        check_local_environment()
        print("팀 도메인 30 · 이 PC만 탐색 (강의실 서버 미사용)")
        return
    if domain not in ("30", "31") or os.getenv("ROS_DISCOVERY_SERVER") != CLASSROOM_SERVER:
        raise SystemExit(f"강의실은 도메인 30 또는 31과 ROS_DISCOVERY_SERVER={CLASSROOM_SERVER}가 필요합니다.")
    if os.getenv("ROS_SUPER_CLIENT", "").upper() != "TRUE":
        raise SystemExit("강의실 설정에서 ROS_SUPER_CLIENT=TRUE가 필요합니다.")
    if (os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") or "SUBNET") != "SUBNET":
        raise SystemExit("강의실 서버 사용 전 unset ROS_AUTOMATIC_DISCOVERY_RANGE을 실행하세요.")
    for name in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS"):
        if os.getenv(name):
            raise SystemExit(f"강의실 서버 사용 전 unset {name}을 실행하세요.")
    print(f"팀 도메인 {domain} · 강의실 서버 {CLASSROOM_SERVER}")


def limits(joints):
    """J1~J6(도)의 누락, 한계 접근과 손목 특이점 근처를 거부한다."""
    check_values(joints)
    for i, angle in enumerate(joints):
        if abs(angle) >= c.LIMITS[i] - c.MARGIN:
            raise SystemExit(f"J{i+1} 범위 여유 부족: {angle:.2f}도")
    if abs(math.remainder(joints[4], 180)) < c.MARGIN:
        raise SystemExit("J5가 손목 특이점에 가깝습니다.")
