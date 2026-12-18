"""실물 전용 설정. 미측정 힘과 폭은 임의로 채우지 않는다."""
from math import isfinite

# 실물 로봇 드라이버가 제공하는 읽기 전용 서비스와 RG2 장치 번호.
STATUS_SERVICE = "/dsr01/rg2/status"
UNIT = 65
BOTTLE_MM = 50.0  # 사용자가 알려준 고무통 지름(mm)
SERVICE_OPEN_MM = 65  # 140×70 박스 도포 시 RG2 서비스 열림 폭(mm)
OPEN_MM = 80.0  # 접근 및 반납 시 목표 열림 폭(mm)
# 아래 수치는 실물에서 확인한 값만 사용한다. 각 상태의 (목표 폭 mm, 힘 N).
FORCE_LIMIT_N = 40.0  # 고무통용 현장 승인 힘 상한(N)
# 사용자가 확인한 장비 목표 폭이다. 실제 파지 폭은 별도로 읽는다.
PROFILES = {
    "open": (OPEN_MM, 40.0),
    "hold": (35.0, 40.0),     # 001 살짝 잡기 및 복원
    "squeeze": (30.0, 40.0),  # 101 도포 중 조임
}
GRIP_TESTED = True  # 사용자 현장 확인 · 실제 통 파지·조임·복원·반납
SIDE_MM = 50.0  # 기존 측면 접근 거리(mm)를 적용한 예비 시작점, 실측 전
LINE_V, LINE_A = 5, 10  # 실기 시험용 가정값(mm/s, mm/s²)
TURN_V, TURN_A = 10, 10  # J6 속도 및 가속도 가정값(도/s, 도/s²)
FLIP_V, FLIP_A = 120, 120  # 2026-12-18 cha: 가쓰오부시 통도 소스통과 같은 120 (예전 60). 아래는 그 전 기록: 2026-12-17 HMI 사용자 지정: 소스통·가쓰오부시 통 뒤집기·되돌리기(J6 회전)만, 실제 30 도/s (전체 속도 50%). 예전 소스 10/10, 가쓰오부시 50/10
SAUCE_FLIP_V, SAUCE_FLIP_A = 120, 120  # 2026-12-18 cha: 소스통 뒤집기·되돌리기 2배. 실제 = 값 × 전체 속도%
GRIP_TIMEOUT = 5.0  # 상태 확인 한도(초), 시간 초과 시 재전송 금지
READBACK_INTERVAL = 0.05  # 조회 사이 대기(초)
WIDTH_TOL = 1.0  # 열림 폭 확인 오차(mm), 시험값


def profile(name):
    """장비에 저장된 폭과 힘의 현장 기록을 검사한다. 이 값은 장비로 전송하지 않는다."""
    width, force = PROFILES[name]
    for value in (width, force, FORCE_LIMIT_N):
        if value is None or not isfinite(value) or value <= 0:
            raise SystemExit(f"{name} 폭·힘 또는 고무통 힘 상한 미설정")
    if not force <= FORCE_LIMIT_N <= 40 or width > 110:
        raise SystemExit("RG2 또는 고무통 한계 초과")
    if round(force, 1) != force or round(width, 1) != width:
        raise SystemExit("힘과 폭은 소수점 한 자리까지 지정하세요.")
    if name == "open" and width != OPEN_MM:
        raise SystemExit("열림 폭 설정 불일치")
    if name != "open" and width >= BOTTLE_MM:
        raise SystemExit("외부 파지의 목표 폭은 통 지름보다 작아야 합니다.")
    if name == "squeeze":
        profile("hold")
        if width >= PROFILES["hold"][0]:
            raise SystemExit("조임 목표 폭이 파지 목표 폭 이상입니다.")
    return width
