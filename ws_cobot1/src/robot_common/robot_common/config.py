"""모든 step이 함께 쓰는 설정: 등록 TCP 이름, 두산 운전 모드 번호, RG2 그리퍼와 DRL 대기 기준."""

GRIPPER_TCP = "GripperDA_v1"
SKEWER_TCP = "Skewer"
ALLOWED_TCP = (GRIPPER_TCP, SKEWER_TCP)

MANUAL = 0  # 두산 수동 모드 번호
AUTOMATIC = 1  # 두산 자동 모드 번호

# ── RG2 그리퍼 (gripper.py, rg2.py) ─────────────────────────────
# 2026-12-16 step1 brush_oil/config.py와 step5 real_config.py에서 옮긴 값. 바꾸면 모든 step에 적용된다.
RG2_COMMAND_SERVICE = "/onrobot/sendCommand"  # RG2 명령 서비스. 숫자 = 목표 폭(0.1 mm 단위), "i"/"d" = 힘 ±2.5 N
RG2_STATUS_SERVICE = "/dsr01/rg2/status"  # RG2 상태 조회 서비스(std_srvs/Trigger, 로봇 PC 패치 필요)
RG2_UNIT = 65  # 상태 응답에 들어 있어야 하는 RG2 장치 번호
RG2_MAX_WIDTH_MM = 110.0  # RG2 최대 열림 폭(mm), 장비 한계
RG2_MAX_FORCE_N = 40.0  # RG2 최대 힘(N). onrobot 서버 max_force 400(0.1 N 단위)
FORCE_STEP_N = 2.5  # 서버 명령 "i"(올림)/"d"(내림) 한 번에 바뀌는 힘(N)
FORCE_DOWN_COUNT = 16  # 0 N으로 내릴 때 "d"를 보내는 횟수(회) = 40 / 2.5
GRIPPER_TIMEOUT_SEC = 10.0  # 명령 뒤 멈추기를 기다리는 최대 시간(초)
GRIPPER_POLL_SEC = 0.2  # 상태 조회 간격(초)
GRIPPER_STABLE_MM = 0.2  # 연속 조회 폭 변화가 이 값(mm) 이하면 멈춘 것으로 본다
GRIPPER_STABLE_COUNT = 3  # "동작 끝 + 폭 멈춤"이 연속 몇 번 확인돼야 완료로 보는지(회)
# 열기 완료로 보는 폭 오차 기본값(mm). 2026-12-16 실물에서 45 mm로 열린 상태에서 30 mm 열기(닫는 방향)가
# 3번 모두 28.8 mm에서 멈춰 1 mm 기준에 걸렸다(사용자 승인으로 2 mm). 다른 값이 필요한 step은 open_gripper(tol_mm=)로 넘긴다.
OPEN_TOL_MM = 2.0
OPEN_RESEND_COUNT = 2  # 덜 열렸을 때 같은 열기 명령을 다시 보내는 최대 횟수(회). 잡기 명령은 다시 보내지 않는다

# ── DRL 실행 대기 (connection.wait_program) ─────────────────────
PROGRAM_TIMEOUT_SEC = 600.0  # DRL 프로그램 하나가 끝나기를 기다리는 최대 시간(초). 넘으면 재전송 없이 멈춘다
START_CHECK_SEC = 5.0  # 이 시간(초) 안에 "실행 중"이 한 번도 안 보이면 DRL 시작 오류로 본다
