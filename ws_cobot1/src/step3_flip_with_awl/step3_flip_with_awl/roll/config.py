"""굴리기(뒤집기) 칸별 교시점과 이동 조건. 다른 시험의 속도 변경이 굴리기에 영향을 주지 않는다.

칸 하나의 동작 (TCP Skewer, Base 기준):
  경유 자세(MID_J) → 칸 위 접근 자세(SAFE_Z) 관절 이동 → 접촉점까지 수직 하강 → 송곳 축으로 삽입
  → Base Z 상승 → J6 상대 회전 → 힘 감지 하강(판에 닿으면 정지) → 송곳 축으로 후퇴
  → SAFE_Z 까지 상승 → 경유 자세(MID_J) 로 복귀
"""
import math
from collections import namedtuple

from ..common.geometry import offset_base_z, offset_tool_z
from ..common.settings import (
    TCP, BASE_LINE_V, BASE_ROT_V, BASE_TURN_V, LINE_A, ROT_A, TURN_A,
)

# 사용자 요청으로 굴리기만 속도를 5배로 설정한다. 가속도는 기존 값(mm/s², 도/s²)을 유지한다.
SPEED_SCALE = 5
LINE_V = BASE_LINE_V * SPEED_SCALE  # 직선 이동, 삽입 및 후퇴 속도(mm/s)
ROT_V = BASE_ROT_V * SPEED_SCALE  # 송곳 자세 정렬 속도(도/s)
TURN_V = BASE_TURN_V * SPEED_SCALE  # J6 상대 회전 속도(도/s)
JOINT_V = 20  # 경유 자세와 칸 접근 자세 사이 관절 이동 속도(도/s)
JOINT_A = 20  # 관절 이동 가속도(도/s²)

# 칸별 접촉점: 송곳 끝이 공 표면에 닿아 꽂기 직전 위치·자세. Base / Skewer 의 X,Y,Z(mm), A,B,C(도).
# ref_j 는 그 자세의 관절각(도)이며 팔 자세 종류(solution space)와 J6 표현을 고르는 기준이다.
# 2026-12-15 18:28~18:42 ws_cobot1/tools/record_roll_targets.py 로 4칸 모두 다시 기록 (각도도 이 자세 그대로 사용).
# 2026-12-16 송곳 교체: Skewer TCP Z 354.72 → 337.5 (기울여서 한 점 맞추기 4자세로 측정, 30도 기울여 1~2 mm 확인).
#   (처음엔 예전 target 에 ref_j 만 모델로 다시 계산했으나, 같은 날 4칸을 새로 기록해 아래 값으로 교체)
#   예전 ref_j: T1-0 (-81.82, 41.23, 106.19, 51.93, 112.54, -230.18), T1-1 (-79.84, 35.19, 109.00, 55.82, 107.82, -230.16),
#              T1-2 (76.15, 21.89, 129.87, -54.83, 100.62, -295.56), T1-3 (69.48, 21.16, 126.67, -59.72, 98.79, -295.65)
# 2026-12-16 12:44~12:52 새 송곳(Skewer Z 337.5)으로 4칸 찍기 직전 자세를 다시 기록 (record_roll_targets.py).
#   T1-2·3 은 손목이 예전과 반대로 꺾인 자세(J4 +, J5 −)로 기록됨. 그대로 쓰면 경유 자세(J5 +134)에서 접근할 때
#   J5 가 0(손목 특이점)을 지나간다. 손목만 뒤집은 같은 자세(J4 −180, J5 부호 반대, J6 +180, 송곳 끝 위치·방향 동일)로 바꿔
#   예전에 실물에서 쓰던 손목 방향과 맞춤. 기록값: T1-2 (75.66, 24.41, 133.55, 123.33, -99.43, -111.77),
#   T1-3 (70.00, 25.29, 131.92, 117.71, -98.09, -113.36)
#   2026-12-16 실물: T1-2 에서 J3 가 펜던트 관절 범위 135° 에 걸려 정지 (모델 J3 최대 134.5°, T1-3 도 132.7°).
#   공 중심(기록점 + 송곳 축 15 mm)을 기준으로 송곳의 수평 방향(A)만 돌려 J3 최대를 127° 로 낮춤:
#   T1-2 −7° (기록 target 372.08, -45.17, 147.07, 131.19, -92.89, 86.56), T1-3 −5° (405.07, -43.81, 147.62, 131.24, -92.72, 86.75).
#   ref_j 는 바뀐 target 을 URDF 모델 역기구학으로 다시 계산한 값.
Cell = namedtuple("Cell", "target ref_j")
CELLS = {
    "T1-0": Cell((367.49, -91.59, 149.15, 34.70, 90.90, 90.43),
                 (-92.49, 29.96, 126.22, 54.93, 103.36, -70.33)),
    "T1-1": Cell((401.75, -94.82, 148.03, 42.35, 89.51, 88.28),
                 (-81.97, 35.69, 116.83, 59.02, 105.62, -68.48)),
    "T1-2": Cell((373.53, -44.05, 147.07, 124.19, -92.89, 86.56),
                 (69.86, 27.45, 125.93, -56.19, 102.44, 64.68)),
    "T1-3": Cell((406.09, -42.99, 147.62, 126.24, -92.72, 86.75),
                 (66.48, 27.50, 126.10, -61.33, 100.41, 63.77)),
}
ORDER = tuple(CELLS)  # 기본 실행 순서
REF_J_TOL = 10.0  # 제어기 역기구학 해와 ref_j 의 관절별 허용 차이(도)

# 칸 사이 경유 관절각(도). 송곳이 수직 아래를 향하고 송곳 끝이 Base Z 약 318 mm (송곳 337.5 mm 기준, 예전 354.72 은 300).
# 칸마다 팔 자세 종류가 달라(T1-0·1 과 T1-2·3 은 J1 이 약 140도 차이) 직선 이동으로는 넘어갈 수 없다.
MID_J = (-10.0, 20.0, 26.0, 0.0, 134.0, -10.0)
SAFE_Z = 270.0  # 칸 위 접근·이탈 높이 (송곳 끝 Base Z, mm). 수평 각도에서 250 이면 T1-1·3 접근 이동 중 송곳 끝이 180 아래로 내려감(모델)
TRANSIT_MIN_Z = 180.0  # 관절 이동 중 송곳 끝이 내려가도 되는 최저 Base Z(mm)
TRANSIT_SAMPLES = 40  # 관절 이동 검사 표본 수

# 찌르는 각도. None 이면 기록한 자세 그대로.
# 숫자(도)를 주면 송곳이 수평에서 그만큼 아래를 향하도록 바꾼다(0 = 수평). 송곳 축이 지나는 공 중심
# (기록한 접촉점에서 송곳 방향으로 BALL_R 앞)을 기준으로 돌리므로 조준점은 그대로이고 접촉점만 공 표면을 따라 옮겨진다.
# 기록 자세는 약 15~16도 아래를 향한다. 각도를 줄이면 그리퍼·손목이 그만큼 낮아진다(수평이면 약 100 mm).
ENTRY_TILT_DEG = None  # 2026-12-15: 꽂기 직전 자세를 직접 다시 기록해서 기록 자세 그대로 쓴다
BALL_R = 15.0  # 타코야끼 반지름(mm)
# 접촉점 전체를 Base Z 로 이만큼(mm) 옮긴다. 수평으로 공 정중앙을 찍고 있어 2026-12-15 중앙보다 0.5 mm 위로.
ENTRY_Z_OFFSET = 0.0  # 다시 기록한 좌표를 그대로 쓴다

# 접촉 자세에서 Skewer 의 로컬 +Z 방향으로 더 이동할 거리(mm). TCP 길이는 더하지 않는다.
INSERT_MM = 10.0
BACK_MM = 8.0  # 찌른 뒤 송곳 축으로 되돌아 나오는 거리(mm). 그 다음 상승·회전 (2026-12-16: 2 → 3 → 8, 실물 T1-0 후 사용자 요청)
LIFT = 90.0  # 찌른 뒤 Base Z 상승 거리(mm). 2026-12-15: 20 → 100, 2026-12-16: 100 → 90 (실물 T1-0 후 사용자 요청)
# 회전 후 이 높이(찌른 높이 + FORCE_START_ABOVE)까지는 보통 속도로 내리고, 거기서부터 찌른 높이까지
# 천천히 내리며 힘을 감시한다 (보호 하강).
FORCE_START_ABOVE = 20.0
TURN = 180  # J6 상대 회전각(도). 양의 방향을 유지한다.
TURN_SAMPLES = math.ceil(abs(TURN) / 15)  # J6 검사 간격은 최대 15도

# 회전 후 내리기 (2026-12-16 변경): 힘 감지로 판을 찾지 않고 찌른 높이(hold)까지 좌표로 돌아온다.
# 좌표가 틀려 판·공을 누르는 경우를 막는 안전장치로만 힘을 감시한다:
# Fz 가 기준값보다 CONTACT_FORCE 이상 변하면 그 자리에서 멈추고 후퇴한다.
CONTACT_FORCE = 6.0  # N, 안전 정지 힘 (2026-12-16: 10 → 6, 실물 T1-0 후 사용자 요청)
CONTACT_V = 5  # 보호 하강 속도(mm/s), 마지막 FORCE_START_ABOVE mm 구간
CONTACT_A = 20  # 보호 하강 가속도(mm/s²)
# 찌른 높이보다 이만큼(mm) 아래까지 내려간다. 0 = 찌른 높이에서 정확히 멈춤 (예전 힘 감지 방식은 20).
MAX_DROP = 3.0  # 2026-12-16: 0 → 3 (회전 후 3 mm 더 내려가게, 실물 T1-0 후 사용자 요청)
FORCE_SAMPLES = 10  # 하강 전 기준 Fz 평균에 쓰는 측정 수
FORCE_TIMEOUT_LOOPS = 3000  # 힘 감시 반복 상한 (약 30초 이상)
# 정지한 자리에서 송곳 축(-Z)으로 후퇴할 거리(mm). 삽입 깊이보다 커야 공에서 빠진다.
RETRACT_MM = 25.0

Plan = namedtuple("Plan", "name target recorded ref_j above insert hold lift turn start bottom")


def wrap_deg(angle):
    """같은 방향을 -180~180도 범위로 표현한다."""
    return round((angle + 180) % 360 - 180, 10)


def entry_pose(recorded, tilt=None):
    """찌르는 각도를 바꾼 접촉 자세. tilt 가 None 이면 기록 자세 그대로.

    ZYZ 의 B 만 바꾸면 송곳의 수평 방향(A)과 송곳 축 둘레 회전(C)은 그대로이고 위아래 기울기만 바뀐다.
    """
    if tilt is None:
        return tuple(recorded)
    center = offset_tool_z(recorded, BALL_R)
    b = 90.0 + tilt if recorded[4] >= 0 else -(90.0 + tilt)
    turned = (*center[:3], recorded[3], b, recorded[5])
    return tuple(round(v, 4) for v in offset_tool_z(turned, -BALL_R))


def plan(name, tilt=None):
    """칸 이름으로 고정 좌표(접근, 접촉, 삽입, 되돌아 나옴, 상승, 회전 후, 최대 하강)를 계산한다."""
    if name not in CELLS:
        raise SystemExit(f"알 수 없는 칸 {name!r}. 가능한 칸: {', '.join(CELLS)}")
    recorded, ref_j = CELLS[name]
    target = entry_pose(recorded, ENTRY_TILT_DEG if tilt is None else tilt)
    target = offset_base_z(target, ENTRY_Z_OFFSET)
    above = (*target[:2], SAFE_Z, *target[3:])
    insert = offset_tool_z(target, INSERT_MM)
    hold = offset_tool_z(insert, -BACK_MM)
    lift = offset_base_z(hold, LIFT)
    # 송곳이 J6 과 동축이므로 J6 회전은 C 만 바꾼다. 실제 전송 전에 제어기 계산으로 대조한다.
    turn = (*lift[:5], wrap_deg(lift[5] + TURN))
    start = (*turn[:2], hold[2] + FORCE_START_ABOVE, *turn[3:])  # 힘 감지 하강 시작점
    bottom = (*turn[:2], hold[2] - MAX_DROP, *turn[3:])
    return Plan(name, target, tuple(recorded), tuple(ref_j), above, insert, hold, lift, turn, start, bottom)


def retract_from(pose):
    """힘 감지로 멈춘 자세에서 송곳 축으로 후퇴한 좌표."""
    return offset_tool_z(pose, -RETRACT_MM)


def raise_from(pose):
    """후퇴한 자세에서 SAFE_Z 까지 수직 상승한 좌표 (이미 높으면 그대로)."""
    return (*pose[:2], max(SAFE_Z, pose[2]), *pose[3:])
