"""등록된 TCP 선택과 확인. 경로 계산, 로봇 이동, 그리퍼 제어는 수행하지 않는다."""

from .config import ALLOWED_TCP, AUTOMATIC, MANUAL
from .robot_mode import require_idle_mode, require_real, switch_mode


def current_tcp(robot):
    """제어기가 보고한 현재 TCP 이름을 한 번 조회해 반환한다."""
    return robot.call(robot.srv.GetCurrentTcp, "tcp/get_current_tcp").info


def require_tcp(robot, target):
    """활성 TCP 이름이 예상과 다르면 이후 모드 변경과 공정 실행을 차단한다."""
    active = current_tcp(robot)
    if active != target:
        raise SystemExit(f"TCP 불일치 · 필요 {target!r}, 현재 {active!r}")


def prepare_tcp(robot, target=None, *, allow_change=False):
    """자동 모드에서 공정 TCP를 확인하고 실제로 변경했으면 True를 반환한다.

    robot.call은 서비스 실패나 시간 초과 시 예외를 발생시켜야 한다.
    target은 로봇 객체에 설정한 공정 TCP와 같아야 한다. 생략하면 robot.tcp를 쓴다.
    기본은 조회 전용이다. 실물 변경 승인을 받은 호출자만 allow_change=True를 사용한다.
    변경 실패 시 자동 복구하지 않는다. 성공 뒤에도 호출자가 새 좌표를 읽어야 한다.
    """
    if target is None:
        target = robot.tcp
    if target not in ALLOWED_TCP or target != robot.tcp:
        raise SystemExit(f"등록 허용 목록 또는 공정 설정과 다른 TCP · {target!r}")
    require_real(robot)
    require_idle_mode(robot, AUTOMATIC)
    active = current_tcp(robot)
    if active == target:
        return False
    if allow_change is not True:
        raise SystemExit(f"조회 전용 · 현재 TCP {active!r}, 필요 {target!r} · 변경 없음")

    try:
        switch_mode(robot, MANUAL)
        require_tcp(robot, active)
        require_idle_mode(robot, MANUAL)
        robot.call(robot.srv.SetCurrentTcp, "tcp/set_current_tcp", name=target)
        require_tcp(robot, target)
        switch_mode(robot, AUTOMATIC)
        require_tcp(robot, target)
    except (SystemExit, Exception) as error:
        raise SystemExit(
            f"TCP 준비 중단 · {error} · 자동 재시도 없음. 펜던트에서 TCP와 운전 모드를 확인하세요."
        ) from error
    return True
