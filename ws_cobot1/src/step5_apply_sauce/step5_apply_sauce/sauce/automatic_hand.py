"""도포 중 작업자 입력 대신 RG2의 새 상태와 팔의 현재 위치를 확인한다."""
import time

from . import controller, real_config as config, real_rg2, progressive_width as width
from .box_140_config import GRIP


class GripTracker(width.Tracker):
    """도포 중 조임 요청이 바뀔 때마다 파지 감지와 폭을 다시 읽는다."""

    def update(self, distance):
        """통을 놓쳤거나 측정 폭이 허용 구간을 벗어나면 추가 조임을 차단한다."""
        if self.stroke.width(distance) >= self.last:
            return
        _, grip, actual = real_rg2.read_status(self.robot)
        low = config.profile("squeeze") - config.WIDTH_TOL
        high = config.profile("hold") + config.WIDTH_TOL
        if not grip or not low <= actual <= high:
            raise SystemExit("도포 중 파지 또는 폭 미확인. 팔은 계속 움직일 수 있습니다.")
        super().update(distance)


class AutomaticHand:
    """파지 여부와 폭을 확인할 수 있는 RG2에서만 한 사이클을 진행한다."""

    def __init__(self, robot):
        """첫 팔 이동 전에 제어 서비스와 읽기 전용 상태 서비스를 확인한다."""
        self.robot = robot
        self.holding = False
        self.target = None
        width.check_service(robot)
        self.check()

    def matches(self, status):
        """동작 종료, 파지 감지와 실제 폭을 단계별 기대값과 비교한다."""
        busy, grip, actual = status
        if busy or grip != self.holding:
            return False
        if self.target is None:
            return abs(actual - config.SERVICE_OPEN_MM) <= config.WIDTH_TOL
        return abs(actual - self.target) <= config.WIDTH_TOL

    def check(self):
        """다음 팔 이동 직전에 제어 서비스와 그리퍼 상태를 재확인한다."""
        if self.robot.node.count_services(width.SERVICE) != 1:
            raise SystemExit("RG2 제어 서비스 미발견 또는 중복")
        status = real_rg2.read_status(self.robot)
        if not self.matches(status):
            raise SystemExit(f"RG2 동작·파지·폭 불일치 {status} · 목표 {self.target or config.SERVICE_OPEN_MM} mm · 다음 이동 취소")

    def wait(self):
        """한 번 보낸 명령에 대해 연속 두 번 일치하는 새 측정값을 기다린다."""
        deadline = time.monotonic() + config.GRIP_TIMEOUT
        count = 0
        while time.monotonic() < deadline:
            time.sleep(config.READBACK_INTERVAL)
            status = real_rg2.read_status(self.robot)
            if time.monotonic() >= deadline:
                break
            count = count + 1 if self.matches(status) else 0
            if count == 2:
                print(f"RG2 실측 {status[2]:.1f} mm · 파지 감지 {status[1]}")
                return
        raise SystemExit(f"RG2 {self.target} mm 동작 완료 미확인 · 추가 전송 중단")

    def prepare(self, name, before, goals, joints):
        """교시 파지점에서만 잡거나 놓고 조임 완료를 확인한 뒤 복원한다."""
        if name == "hold" and self.holding:
            self.target = config.profile("squeeze")
            self.wait()
        self.check()
        if name is None:
            return
        if name == "squeeze":
            if not self.holding:
                raise SystemExit("도포 전 파지 미확인")
            return GripTracker(self.robot, before, goals)
        if name == "release" or (name == "hold" and not self.holding):
            controller.unchanged(self.robot, list(GRIP), joints)
        if name == "hold":
            target = config.profile("hold")
        elif name in ("open", "release") and self.holding == (name == "release"):
            target = config.SERVICE_OPEN_MM
        else:
            raise SystemExit("그리퍼 단계 불일치")
        width.send(self.robot, round(target * 10))
        self.target = target
        self.holding = name == "hold"
        self.wait()
