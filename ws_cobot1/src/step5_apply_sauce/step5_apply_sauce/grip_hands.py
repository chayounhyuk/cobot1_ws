"""Step 5 통합 실행에서 RG2 응답(동작 중, 파지 감지, 폭 mm)을 판정하는 그리퍼 클래스 모음.

InitialHand: 두 통의 개방 65 mm, 파지·복원 35 mm에 ±3 mm 실측 폭과 파지 감지 신호를 모두 확인한다.
             고무통에서는 파지 감지가 켜지지 않아 멈추므로 실물에서는 쓰지 않는다(테스트와 비교용).
NoGripHand: InitialHand를 물려받아 RG2가 멈췄는지만 판정한다. 2026-12-16 실물 성공에 쓴 판정이다.
execution.cycle()의 hand_class로 넘겨 바꿔 끼운다. 로봇을 직접 움직이지 않는다.
"""
from .sauce import automatic_hand, progressive_width, real_config, real_rg2


# 두 통의 개방 목표 65 mm에 적용하는 사용자 승인 오차(mm).
OPEN_TOL_MM = 3.0
HOLD_TOL_MM = 3.0  # 두 통의 파지와 소스통 복원 목표 35 mm에 적용하는 승인 오차(mm).


class SauceTracker(automatic_hand.GripTracker):
    """첫 조임 전에는 파지 폭을 확인하고 이후에는 기존 조임 검사를 사용한다."""

    def update(self, distance):
        """도포 진행 거리(mm)에 따른 첫 폭 변경 직전까지 파지 상태를 다시 확인한다."""
        if self.last != self.stroke.hold:
            return super().update(distance)
        if self.stroke.width(distance) >= self.last:
            return
        busy, grip, actual = real_rg2.read_status(self.robot)
        if busy or not grip or abs(actual - real_config.profile("hold")) > HOLD_TOL_MM:
            raise SystemExit("첫 조임 전 파지 미확인 · 팔은 계속 움직일 수 있습니다.")
        # 첫 요청에도 기존 1 mm 간격 제한과 전송 절차를 적용한다.
        progressive_width.Tracker.update(self, distance)


class InitialHand(automatic_hand.AutomaticHand):
    """통합 시험의 두 통에 동일한 개방과 파지 폭 기준을 적용한다."""

    def tolerance_mm(self):
        """현재 개방·파지·조임 목표에 적용하는 실측 폭 허용 오차(mm)를 반환한다."""
        if not self.holding and self.target == real_config.SERVICE_OPEN_MM:
            return OPEN_TOL_MM
        if self.holding and self.target == real_config.profile("hold"):
            return HOLD_TOL_MM
        return real_config.WIDTH_TOL

    def matches(self, status):
        """마지막 판정에 사용한 응답을 보관하고 동작, 실제 파지 신호와 폭(mm)을 검사한다."""
        self.last_checked = status
        busy, grip, actual = status
        if self.target is None:
            self.initial_mm = actual
            return not busy and not grip and not self.holding
        return not busy and grip == self.holding and abs(actual - self.target) <= self.tolerance_mm()

    def last_result(self):
        """추가 조회 없이 이번 대기 시간 안에 마지막으로 판정한 상태와 불일치 항목을 설명한다."""
        if self.last_checked is None:
            return "이번 대기 중 판정한 RG2 응답 없음"
        busy, grip, actual = self.last_checked
        tolerance = self.tolerance_mm()
        reasons = []
        if busy:
            reasons.append("동작 중")
        if grip != self.holding:
            reasons.append("파지 신호 불일치")
        if abs(actual - self.target) > tolerance:
            reasons.append("폭 범위 이탈")
        if not reasons:
            reasons.append("마지막 값 일치, 연속 2회 확인 미완료")
        return (f"마지막 판정 · 동작 중 {busy} · 파지 감지 {grip} (기대 {self.holding})"
                f" · 실측 {actual:.1f} mm (허용 {self.target-tolerance:g}~{self.target+tolerance:g} mm)"
                f" · {', '.join(reasons)}")

    def wait(self):
        """기존 연속 두 번 확인을 유지하고 중단 원인에 이번 명령의 마지막 판정만 덧붙인다."""
        self.last_checked = None
        try:
            super().wait()
        except SystemExit as error:
            raise SystemExit(f"{error} · {self.last_result()}") from None

    def prepare(self, name, before, goals, joints):
        """소스 도포 구간만 시험용 조임 검사를 사용하고 나머지는 원래 절차를 따른다."""
        if name == "squeeze":
            self.check()
            if not self.holding or self.target != real_config.profile("hold"):
                raise SystemExit("도포 전 파지 미확인")
            return SauceTracker(self.robot, before, goals)
        return super().prepare(name, before, goals, joints)


class NoGripHand(InitialHand):
    """RG2가 움직임을 멈췄는지만 보고 다음 동작으로 넘어가는 그리퍼 판정이다."""

    def matches(self, status):
        """RG2 응답(동작 중, 파지 감지, 폭 mm)을 받아 동작 중이 아니면 True를 반환한다.

        파지 감지와 폭은 판정에 쓰지 않고 중단 설명과 첫 개방 전 폭 출력에만 보관한다.
        """
        self.last_checked = status
        busy, _, actual = status  # _ : 쓰지 않는 파지 감지 값
        if self.target is None:
            self.initial_mm = actual
        return not busy

    def last_result(self):
        """이번 대기 중 마지막으로 읽은 RG2 응답과 멈춘 이유를 설명한다."""
        if self.last_checked is None:
            return "이번 대기 중 판정한 RG2 응답 없음"
        busy, sensor, actual = self.last_checked
        reason = "마지막 값 정지, 연속 2회 확인 미완료"
        if busy:
            reason = "그리퍼 동작 중"
        return (f"마지막 응답 · 동작 중 {busy} · 실측 {actual:.1f} mm · 센서 파지 감지 {sensor}"
                f" (폭과 파지 감지는 판정에 사용 안 함) · {reason}")

    def prepare(self, name, before, goals, joints):
        """소스 도포 구간은 잡기 명령 이력만 확인하고 폭 검사 없는 조임 추적기를 돌려준다."""
        if name == "squeeze":
            self.check()
            if not self.holding or self.target != real_config.profile("hold"):
                raise SystemExit("도포 전 파지 명령 미확인")
            # 기존 Tracker: 진행 거리에 맞춰 1 mm씩 조임 요청만 보낸다. 상태는 읽지 않는다.
            return progressive_width.Tracker(self.robot, before, goals)
        return super().prepare(name, before, goals, joints)

