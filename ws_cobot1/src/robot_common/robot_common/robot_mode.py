"""모든 step 로봇 객체의 상태 검사와 모드 전환을 공통으로 관리한다. 로봇을 움직이지 않는다."""

from .config import AUTOMATIC, MANUAL


def require_real(robot):
    """실물 제어기 응답을 확인한다. 가상 또는 알 수 없는 시스템에서는 중단한다."""
    result = robot.call(robot.srv.GetRobotSystem, "system/get_robot_system")
    if result.robot_system != 0:
        raise SystemExit("실물 제어기 미확인 · TCP 준비 중단")


def require_idle_mode(robot, expected):
    """DRL 정지, 로봇 대기와 기대 운전 모드가 모두 확인된 경우에만 반환한다."""
    robot.check_idle()
    current = robot.get_mode()
    if current != expected:
        raise SystemExit(f"운전 모드 불일치 · 기대 {expected}, 현재 {current}")


def switch_mode(robot, target):
    """실물 대기 상태에서 반대 모드로 한 번 전환하고 변경 결과를 확인한다.

    기존 set_mode가 요청 후 모드 반영을 기다린다. 실패 시 요청을 반복하지 않는다.
    """
    if target not in (MANUAL, AUTOMATIC):
        raise ValueError("수동과 자동 모드만 지원합니다.")
    require_real(robot)
    previous = AUTOMATIC if target == MANUAL else MANUAL
    require_idle_mode(robot, previous)
    robot.set_mode(target)
    require_idle_mode(robot, target)


def require_ready(robot):
    """실물 제어기이고, DRL과 로봇이 정지·대기 상태이며, 자동 모드인지 확인한다. 아니면 중단(SystemExit)한다.

    그리퍼 명령이나 DRL을 보내기 직전에 쓴다(2026-12-16 step1 robot_link.check_ready에서 옮김).
    """
    require_real(robot)
    require_idle_mode(robot, AUTOMATIC)
