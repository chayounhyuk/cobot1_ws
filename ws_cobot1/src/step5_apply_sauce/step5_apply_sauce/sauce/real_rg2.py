"""제어는 DO로만 수행하고 상태는 로봇 PC의 ROS 2 서비스에서 읽는다."""
import json

from . import real_config as c


def read_status(robot):
    """실물 RG2의 동작 여부, 파지 감지, 보정 폭(mm)을 한 번 조회한다."""
    from std_srvs.srv import Trigger

    reply = robot.call(Trigger, c.STATUS_SERVICE)
    if not reply.success:
        raise SystemExit("서버에서 RG2 상태를 읽지 못했습니다.")
    try:
        data = json.loads(reply.message)
        if data["type"] != "rg2/v1" or data["unit"] != c.UNIT:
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
