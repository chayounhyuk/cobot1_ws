"""RG2 그리퍼 서비스 통신: 명령 서비스 확인, 명령 한 글자 보내기, 상태 한 번 읽기. 언제 무엇을 보낼지는 gripper.py가 정한다.

2026-12-16 step5 sauce/progressive_width.py(check_service)와 sauce/real_rg2.py(read_status)에서 옮겼다.
ROS 관련 import는 함수 안에서 한다. 이 파일을 불러오는 것만으로는 아무것도 보내지 않는다.
"""
import json

from . import config


def check_service(robot):
    """쓰기 요청 없이 RG2 명령 서비스가 정확히 하나 있는지 확인한다. 없거나 중복이면 중단한다."""
    from onrobot_rg_msgs.srv import SetCommand
    service = config.RG2_COMMAND_SERVICE
    if service not in robot.clients:
        robot.clients[service] = robot.node.create_client(SetCommand, service)
    if not robot.clients[service].wait_for_service(timeout_sec=5) or robot.node.count_services(service) != 1:
        raise SystemExit(f"{service} 서비스 미발견 또는 중복")
    print(service, "발견 · 힘과 실제 폭은 현장 확인 필요")


def send(robot, command):
    """RG2 서버에 명령 글자 하나를 보낸다. 숫자 글자는 목표 폭(0.1 mm 단위), "i"/"d"는 힘 2.5 N 올림/내림이다. 그리퍼가 움직인다."""
    from onrobot_rg_msgs.srv import SetCommand

    robot.call(SetCommand, config.RG2_COMMAND_SERVICE, command=command)


def read_status(robot):
    """실물 RG2 상태를 한 번 읽어 (동작 중, 파지 감지, 보정 폭 mm)를 반환한다. 형식이 다르면 중단한다."""
    from std_srvs.srv import Trigger

    reply = robot.call(Trigger, config.RG2_STATUS_SERVICE)
    if not reply.success:
        raise SystemExit("서버에서 RG2 상태를 읽지 못했습니다.")
    try:
        data = json.loads(reply.message)
        if data["type"] != "rg2/v1" or data["unit"] != config.RG2_UNIT:
            raise SystemExit("RG2 장치 번호 또는 응답 형식 불일치")
        flags = data["flags"]
        width = data["width_mm"]
    except (ValueError, KeyError, TypeError) as error:
        raise SystemExit("RG2 상태 응답 형식 오류") from error
    # 동작 중과 파지 감지 외 비트가 켜져 있으면 다음 동작을 차단한다.
    if type(flags) is not int or flags & ~3:
        raise SystemExit(f"RG2 상태 확인 필요. 상태 {flags}")
    if type(width) not in (float, int) or not 0 <= width <= 110:
        raise SystemExit("RG2 보정 폭 오류")
    return bool(flags & 1), bool(flags & 2), width
