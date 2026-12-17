"""붓 공정의 RG2 그리퍼 동작: 열기·잡기 고르기, 파지 힘 맞추기. 그리퍼가 실제로 움직인다.

실제 동작(명령 보내기, 멈출 때까지 기다리기, 덜 열리면 다시 보내기)은 robot_common.gripper가 맡는다(2026-12-16 정리).
이 파일은 붓 공정의 열기 폭(config.OPEN_WIDTH_MM, 30 mm) 이상이면 "열기", 그보다 좁으면 "잡기"로 고르는 일만 한다.
  - 열기: 덜 열리면 같은 명령을 다시 보낸다(최대 2번, 허용 오차 robot_common.config.OPEN_TOL_MM 2 mm).
  - 잡기: 붓 손잡이 때문에 넓게 멈추는 것이 정상이라 다시 보내지 않는다.
"""
from robot_common import gripper as common_gripper

from . import config


def show_status(robot):
    """RG2 서비스가 있는지 확인하고 현재 상태를 출력한다. 그리퍼를 움직이지 않는다."""
    common_gripper.show_status(robot)


def set_width(robot, label, width_mm):
    """RG2를 목표 폭(mm)으로 움직이고 멈출 때까지 기다린다. OPEN_WIDTH_MM 이상이면 열기, 아니면 잡기다."""
    if width_mm >= config.OPEN_WIDTH_MM:
        common_gripper.open_gripper(robot, label, width_mm)
    else:
        common_gripper.grip(robot, label, width_mm)


def set_force(robot, label, force_n):
    """RG2 파지 힘을 force_n(N)으로 맞춘다. 2.5 N 단위 2.5~40 N만 된다. 그리퍼를 연 직후에만 쓴다."""
    common_gripper.set_force(robot, label, force_n)
