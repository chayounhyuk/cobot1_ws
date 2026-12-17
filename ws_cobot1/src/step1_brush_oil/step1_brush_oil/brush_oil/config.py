"""1단계 붓 기름칠 공정의 모든 설정값. 교시점, 거리, 그리퍼 폭·힘, 속도, 시간, 허용 오차를 이 파일 한 곳에 모은다.

좌표 표기: Base 기준 [X, Y, Z(mm), A, B, C(도, 두산 ZYZ)].
  - 붓 집기·반납 좌표는 그리퍼 TCP(GripperDA_v1) 기준이다.
  - 붓칠 구멍 좌표(HOLES)는 붓 끝 TCP(Brush) 기준이다.
값은 2026-12-16 실물에서 성공한 brush_pick·brush_paint·brush_cycle(2026-12-17 삭제) 설정을 그대로 옮겼다
(test_brush_oil.py 가 저장해 둔 값 test/verified_snapshot.json 과 같은지 확인).
이 파일을 불러와도 로봇과 통신하거나 움직이지 않는다.
"""
from robot_common.config import GRIPPER_TCP, RG2_MAX_WIDTH_MM
# 홈의 그리퍼 TCP 자세(실측). 홈 복귀 목표. noqa: F401은 "다른 파일이 config.HOME_POSE로 쓴다"는 검사기용 표시다
from robot_common.poses import P_HOME as HOME_POSE  # noqa: F401

# ── 펜던트 등록 이름 ─────────────────────────────────────────────
GRIP_TCP = GRIPPER_TCP  # "GripperDA_v1". 붓을 집고 반납할 때 쓰는 TCP
BRUSH_TCP = "Brush"  # 붓 끝 TCP. 붓을 빼낸 뒤 붓칠하는 동안 쓴다
GRIP_TOOL_WEIGHT = "Tool Weight"  # 그리퍼만 있을 때의 툴 무게 이름
BRUSH_TOOL_WEIGHT = "Brush_Weight"  # 붓을 든 상태의 툴 무게 이름

# 플랜지 기준 TCP 오프셋 [X, Y, Z(mm), A, B, C(도)]. 두 TCP 좌표를 서로 바꿀 때만 쓴다(frames.py).
BRUSH_TCP_OFFSET = (0.0, -128.0, 208.4, -90.0, 90.0, 0.0)  # Brush: 펜던트 등록값
GRIP_TCP_OFFSET = (0.0, 0.0, 208.55, 0.0, 0.0, 0.0)  # GripperDA_v1: 가상 모델로 추정한 값, 펜던트 값 미확인

# ── 붓 집기 (GripperDA_v1 TCP) ───────────────────────────────────
# 2026-12-16 사용자가 펜던트로 교시한 붓 파지점(세 번째 교시). 붓은 손잡이를 세우고 털이 아래로 향한다.
# 그리퍼 손끝은 Base +Y 쪽(거의 수평)을 향한다. 반납할 때도 이 자리에서 그리퍼를 연다.
BRUSH_GRIP = (300.69, 544.88, 243.17, 93.90, 90.28, 91.07)
APPROACH_MM = 50.0  # 붓 앞 접근점까지 거리(mm). 파지점에서 Base -Y(로봇 쪽)로 떨어진 점에서 진입·이탈한다

# 붓을 잡은 뒤 거치대에서 빼내는 순서: Z +10 → X +20 → Z -5 → -Y 100. 반납은 정확히 거꾸로 한다.
LIFT_MM = 10.0  # 1) Base +Z(위)로 올리는 거리(mm)
SHIFT_MM = 20.0  # 2) Base +X(로봇에서 멀어지는 쪽)로 옮기는 거리(mm)
LOWER_MM = 5.0  # 3) Base -Z(아래)로 다시 내리는 거리(mm)
PULL_OUT_MM = 100.0  # 4) Base -Y(로봇 쪽)로 빼내는 거리(mm)

# ── 그리퍼 RG2 ──────────────────────────────────────────────────
OPEN_WIDTH_MM = 30.0  # 진입 전과 붓을 놓을 때 여는 폭(mm)
GRIP_WIDTH_MM = 12.0  # 붓 손잡이를 잡는 목표 폭(mm). 2026-12-16 사용자 지정(20 → 15 → 12)
GRIP_FORCE_N = 30.0  # 파지 힘(N). 2026-12-16 사용자 지정(40 → 30). 2.5 N의 배수여야 한다
# RG2 최대 폭(RG2_MAX_WIDTH_MM 110 mm), 힘 단계, 멈춤 대기, 열기 허용 오차(2 mm)·재전송 횟수(2번)는
# 모든 step 공통이라 robot_common/config.py에 있다(2026-12-16 정리).

# ── 2판 붓칠 (Brush TCP) ─────────────────────────────────────────
PAN = 2  # 로그에 찍히는 판 이름(붓 코드 번호). 좌표(Y -70~-105)로는 step2가 공을 놓는 판(T1, place 0~3)과 같은 판. 반대쪽 판(T2, Y +69~+103)은 안 칠함
# 2026-12-16 사용자 교시. 붓 끝을 각 구멍 가운데에 둔 자세를 칠하는 순서대로 적는다.
#   ①(5번) 로봇 쪽 Y -70 줄 → ② 바깥쪽 Y -70 줄 → ③ 바깥쪽 Y -105 줄 → ④ 로봇 쪽 Y -105 줄 (대각선 이동 없음)
#   ②, ③의 Y는 +로 전달됐으나 2판 위치에 맞춰 -로 넣었다(사용자 확인). ②~④의 홈 번호는 아직 정하지 않았다.
HOLES = [
    ("①(5번)", (380.60, -70.51, 139.59, 0.05, -175.31, -93.28)),
    ("②", (414.69, -69.39, 139.08, 178.25, 175.20, 85.09)),
    ("③", (412.99, -104.22, 138.73, 0.67, -175.32, -92.48)),
    ("④", (379.98, -105.40, 141.90, 179.58, 175.19, 86.63)),
]
# 2026-12-17 HMI: 주문 개수만큼, step2 가 공을 놓는 순서(A→B→C→D)로 칠한다. 좌표(HOLES)는 그대로.
#   step2 place 0~3 = A(380,-92) B(413,-92) C(380,-59) D(413,-58) → 붓 구멍 이름 ④ ③ ① ②
#   예전 순서는 ① ② ③ ④ (= C D B A, 늘 4개).
CELL_ORDER = ("④", "③", "①(5번)", "②")  # A, B, C, D
BALLS = 4  # 칠할 칸 수 (1~4). 실행 인자 --count 로 바꾼다
SLOW_SWING_HOLE = "④"  # A 칸만 LAST_HOLE_SWING_DEG (예전 '마지막 구멍 ④'와 같은 칸)
RELEASE_ABOVE = True  # 2026-12-17 HMI: 반납 때 마지막 Z -LIFT_MM(꽂기)을 빼고 LIFT_MM 위에서 그리퍼를 열어 놓는다
DIP_MM = 10.0  # 구멍 가운데(교시 높이)에서 구멍 안으로 더 내려가는 깊이(mm)
AIR_GAP_MM = 10.0  # 판 위 이동 높이: 가장 높은 교시점보다 붓 끝을 띄우는 높이(mm)

# 흔들기: 내려간 자리에서 J6(손목 마지막 관절)만 +각도 → -각도 → 0도로 돌린다.
SWING_DEG = 5.0  # ①~③ 구멍의 J6 각도(도)
LAST_HOLE_SWING_DEG = 3.0  # 마지막 구멍(④)의 J6 각도(도). 2026-12-16 사용자 지정(5 → 3)
SWING_COUNT = 1  # 구멍마다 +각도 → -각도 왕복 횟수(회)

# ── 속도와 가속도 ────────────────────────────────────────────────
from robot_common.speed import scenario_speed  # noqa: E402
SPEED_PERCENT = scenario_speed(50)  # 전체 속도 비율(%). 모든 DRL 프로그램 첫 줄에서 change_operation_speed()로 적용한다. (2026-12-17 HMI: launch speed:= 가 있으면 그 값)
#                    2026-12-16 사용자 지정 30 → 50 (30%에서 실물 전체 공정 성공 뒤). 50%는 실물 미검증
TRAVEL_V = 150.0  # 예전 100.  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로) · 자세가 바뀌는 긴 이동의 직선 속도(mm/s)
TRAVEL_ROT_V = 60.0  # 예전 40.  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로) · 자세가 바뀌는 긴 이동의 회전 속도(도/s)
ROT_A = 60.0  # 회전 가속도(도/s²)
LINE_V = 20.0  # 거치대 진입·빼내기·꽂기·이탈 직선 속도(mm/s)
LINE_A = 100.0  # 모든 직선 이동의 가속도(mm/s²)
AIR_V = 45.0  # 예전 30.  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로) · 수직 상승·하강, 구멍 사이 수평 이동 속도(mm/s)
ENTRY_FAST_V = 30.0  # 2026-12-17 HMI: 붓 잡으러 진입·거치대로 넣기는 LINE_V 의 1.5배로 가다가
NEAR_MM = 30.0  # 마지막 이 거리(mm)부터 LINE_V 로 감속해 다가간다. 0 이면 예전처럼 한 번에 LINE_V
DRAW_V = 10.0  # 이동 높이 ↔ 구멍 가운데 속도(mm/s)
LOWER_V = 3.0  # 구멍 안으로 더 내려가는 속도(mm/s), 접촉 구간
SWING_J6_V = 20.0  # J6 흔들기 속도(도/s)
SWING_J6_A = 60.0  # J6 흔들기 가속도(도/s²)

# 시작: 홈 확인 없이 현재 자세에서 붓 앞 접근점까지 관절 이동(movejx)한다. 직선 경로가 아니다.
APPROACH_SOL = 2  # 접근점 관절 해 번호(0~7). 홈과 같은 팔 모양
START_JOINT_V = 45.0  # 예전 30.  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로) · 관절 속도(도/s)
START_JOINT_A = 60.0  # 관절 가속도(도/s²)

# ── 실행 확인 ───────────────────────────────────────────────────
# DRL 종료 대기 시간(600초)과 시작 확인 시간(5초)은 robot_common/config.py에 있다.
SAME_TCP_TOL_MM = 1.0  # 도착 확인: 목표와 같은 TCP로 읽었을 때 위치 오차(mm)
ANGLE_TOL_DEG = 1.0  # 도착 확인: 같은 TCP일 때 자세 오차(도)
CONVERTED_TOL_MM = 3.0  # 도착 확인: 다른 TCP로 읽어 계산으로 바꿔 비교할 때 오차(mm). 그리퍼 오프셋이 추정값이라 넉넉히


def missing_settings():
    """비었거나 잘못된 설정 이름을 리스트로 반환한다. 빈 리스트면 실행 준비 완료다. 로봇과 통신하지 않는다."""
    missing = []
    if len(BRUSH_GRIP) != 6:
        missing.append("BRUSH_GRIP")
    positives = {
        "APPROACH_MM": APPROACH_MM, "LIFT_MM": LIFT_MM, "SHIFT_MM": SHIFT_MM, "LOWER_MM": LOWER_MM,
        "PULL_OUT_MM": PULL_OUT_MM, "GRIP_WIDTH_MM": GRIP_WIDTH_MM, "OPEN_WIDTH_MM": OPEN_WIDTH_MM,
        "GRIP_FORCE_N": GRIP_FORCE_N, "TRAVEL_V": TRAVEL_V, "TRAVEL_ROT_V": TRAVEL_ROT_V, "ROT_A": ROT_A,
        "LINE_V": LINE_V, "LINE_A": LINE_A,
    }
    for name in positives:
        value = positives[name]
        if value is None or value <= 0:
            missing.append(name)
    names = {"BRUSH_TCP": BRUSH_TCP, "BRUSH_TOOL_WEIGHT": BRUSH_TOOL_WEIGHT, "GRIP_TOOL_WEIGHT": GRIP_TOOL_WEIGHT}
    for name in names:
        if not isinstance(names[name], str) or names[name] == "":
            missing.append(name)
    if not GRIP_WIDTH_MM < OPEN_WIDTH_MM <= RG2_MAX_WIDTH_MM:
        missing.append("OPEN_WIDTH_MM")
    return missing
