"""실물 도포와 시험에서 공유하는 RG2 폭 제어와 동작별 현장 확인."""
from . import progressive_width as width, real_config


def validate():
    """검증한 파지·조임 폭과 서버 힘 설정을 확인한다."""
    hold = real_config.profile("hold")
    real_config.profile("squeeze")
    if not real_config.GRIP_TESTED:
        raise SystemExit("고무통 파지·조임·복원 시험 미확인")
    if not hold < real_config.BOTTLE_MM < real_config.SERVICE_OPEN_MM <= 110:
        raise SystemExit("RG2 열림 폭과 통 지름 확인 필요")
    if real_config.PROFILES["hold"][1] != real_config.PROFILES["squeeze"][1]:
        raise SystemExit("폭 제어 중에는 서버 힘을 변경할 수 없습니다.")


class ServiceHand:
    """RG2 서비스 연결을 확인하고 파지와 반납 순서를 관리한다."""

    def __init__(self, robot, confirm, unchanged):
        """서비스 제공자만 확인하고 폭은 전송하지 않는다."""
        self.confirm = confirm
        self.unchanged = unchanged
        self.robot = robot
        self.holding = False
        width.check_service(robot)


    def check(self):
        """연결이 끊기거나 제공자가 중복되면 다음 명령을 보내지 않는다."""
        if self.robot.node.count_services(width.SERVICE) != 1:
            raise SystemExit("RG2 서비스 미발견 또는 중복")

    def prepare(self, name, before, goals, joints):
        """각 이동 전에 열기, 파지, 거리 추적 준비, 복원, 분리를 순서대로 수행한다."""
        self.check()
        if name is None:
            return
        if name == "squeeze":
            if not self.holding:
                raise SystemExit("도포 전 파지 명령 없음")
            self.confirm("통 파지와 도포 공간 확인 후 이동 거리 비례 조임 시작")
            return width.Tracker(self.robot, before, goals)
        if name == "hold":
            target = round(real_config.profile("hold") * 10)
            label = "조임 복원과 상승 가능 여부" if self.holding else "파지 완료와 이송 가능 여부"
            self.holding = True
        elif name in ("open", "release"):
            if (name == "release") != self.holding:
                raise SystemExit("열기 순서 오류")
            target = round(real_config.SERVICE_OPEN_MM * 10)
            if self.holding:
                self.confirm("통이 받침에 지지된 상태인지 확인 후 열기")
                label = "통 분리와 후퇴 공간"
            else:
                self.confirm("통 앞 상공에서 빈 그리퍼 열기")
                label = "개방 완료와 하강 및 수평 진입 공간"
            self.holding = False
        else:
            raise SystemExit("알 수 없는 그리퍼 단계")
        self.unchanged(self.robot, before, joints)
        self.check()
        width.send(self.robot, target)
        self.confirm(label + " 확인")
