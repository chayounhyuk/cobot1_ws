"""step4 설정과 경로 계산 (TCP Skewer, Base 기준, mm / 도). 로봇에 연결하지 않는다.

공 하나 (칸 T1-x):
  칸 위 Z SAFE_Z → 기록한 "찍기 직전" 자세로 수직 하강 → 송곳 축 +INSERT_MM 보호 전진 (|ΔF| ≥ INSERT_FORCE 면 정지,
  공은 그대로 들고 감) → 꽂은 높이 + LIFT 까지 수직 상승 (= 이동 높이) → 그 높이로 포장대 위까지 이동 (송곳 방향도 BOX 로)
  → BOX 자세까지 수직 하강 → Z −DROP_MM → 송곳 축 −RELEASE_MM 후퇴 (벽이 공을 막아 빠짐, 힘 값 기록만)
  → SAFE_Z 이상으로 수직 상승 → 다음 칸 위로
송곳 반납: SAFE_Z 로 거치대 위 → 수직 보호 하강 (|ΔF| ≥ HOLDER_FORCE 면 정지하고 그리퍼를 열지 않음) → 그리퍼 열기
  → 수직 상승 → TCP GripperDA_v1 / Tool Weight 로 전환 → 홈 위 → 홈
"""
import json
import os
from collections import namedtuple

from step3_flip_with_awl.common.geometry import offset_base_z, offset_tool_z, tool_z_axis
from step3_flip_with_awl.pick.config import P_GRIP, P_HOME

POSES_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
                          "config", "pack_poses.json")
ORDER = ("T1-0", "T1-1", "T1-2", "T1-3")

# TCP / Tool (펜던트에 등록된 이름)
TCP = "Skewer"                 # (0, 0, 337.5) 송곳 끝
TOOL = "Skewer_Weight"
GRIP_TCP = "GripperDA_v1"      # (0, 0, 208.4) 손가락 중간
GRIP_TOOL = "Tool Weight"
SKEWER_Z = 337.5
GRIP_Z = 208.4

# 동작 값 (사용자 요청 2026-12-16)
INSERT_MM = 10.0       # 송곳 축 전진 (꽂기)
INSERT_FORCE = 10.0    # 꽂는 중 |ΔF| (N) 이 이 값 이상이면 정지, 공은 그대로 들고 감
LIFT = 90.0            # 꽂은 높이에서 Z 상승 (step3 LIFT 와 같음) = 공을 들고 이동하는 높이
DROP_MM = 10.0         # 포장대 자세에서 Z 하강
RELEASE_MM = 30.0      # 송곳 축 후퇴 (고정 거리, 힘 정지 없음, 힘 값은 기록)
SAFE_Z = 270.0         # 빈 송곳으로 이동하는 높이 (송곳 끝 Base Z, step3 와 같음)
MIN_START_Z = 250.0    # 시작할 때 송곳 끝이 이 높이 이상이어야 함
HOLDER_FORCE = 10.0    # 거치대 하강 중 |ΔF| (N) 정지 기준

# 속도 (mm/s, 도/s) / 가속도
# 2026-12-16 사용자 요청: 위험하지 않은 구간만 2배 (이동·후퇴·홈). 힘 감시 구간(꽂기·거치대 하강)과 공을 누르는 Z 내림은 그대로.
TRAVEL_V = (90, 45)    # 예전 (60, 30)  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
TRAVEL_A = (180, 90)   # 예전 (120, 60)  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
INSERT_V = 5           # 그대로: 빠르면 저항 힘이 커져 10 N 정지가 잘못 걸릴 수 있음
DROP_V = 10            # 그대로: 공을 포장대에 누르는 구간
RELEASE_V = 10         # 예전 5 (힘 기록만 하는 고정 후퇴)
HOLDER_V = 15          # 그대로: 거치대 보호 하강
NEAR_V = (60, 30)      # 2026-12-17 HMI: 공·상자·거치대 바로 앞까지 내려가는 마지막 구간은 예전 이동 속도 그대로
NEAR_A = (120, 60)
HOME_V = 60            # 홈 관절 이동 (도/s, 예전 40)  # 2026-12-17 HMI: 이동만 하는 구간 1.5배 (잡기·놓기·찌르기 구간은 그대로)
GUARD_A = 20
FORCE_SAMPLES = 10     # 기준 힘 평균 표본 수
GUARD_TIMEOUT_LOOPS = 6000   # 보호 이동 최대 대기 (0.01 s 단위, 60 s)

Cell = namedtuple("Cell", "name pick above insert lift carry_z box_above box drop out clear")
Holder = namedtuple("Holder", "above tip grip_above home_above")


def load_poses(path=POSES_FILE):
    """record_pack_poses 로 기록한 좌표. {이름: (posx, posj)}"""
    if not os.path.exists(path):
        raise SystemExit(f"좌표 파일 없음: {path}  (ros2 run step4_pack_to_box record_pack_poses)")
    with open(path, encoding="utf-8") as f:
        poses = json.load(f)["poses"]
    missing = [n for n in ORDER + ("BOX",) if n not in poses]
    if missing:
        raise SystemExit(f"좌표 없음: {', '.join(missing)}  (record_pack_poses --only ...)")
    return {n: (tuple(v["posx"]), tuple(v["posj"])) for n, v in poses.items()}


def with_z(pose, z):
    p = list(pose)
    p[2] = z
    return tuple(p)


def cell_plan(name, poses):
    """칸 하나의 주요 자세들."""
    pick = poses[name][0]
    box = poses["BOX"][0]
    insert = offset_tool_z(pick, INSERT_MM)
    carry_z = insert[2] + LIFT
    if carry_z < box[2] + 20:
        raise SystemExit(f"{name}: 이동 높이 {carry_z:.1f} 가 BOX Z {box[2]:.1f} 보다 충분히 높지 않습니다.")
    drop = offset_base_z(box, -DROP_MM)
    out = offset_tool_z(drop, -RELEASE_MM)
    return Cell(name, pick, with_z(pick, SAFE_Z), insert, with_z(insert, carry_z), carry_z,
                (box[0], box[1], carry_z, *box[3:]), box, drop, out, with_z(out, max(SAFE_Z, out[2])))


def grip_to_skewer(pose):
    """GripperDA_v1 TCP 자세 → 같은 플랜지 자세의 Skewer TCP 자세 (둘 다 툴 Z 로만 떨어져 있음)."""
    return offset_tool_z(pose, SKEWER_Z - GRIP_Z)


def skewer_to_grip(pose):
    return offset_tool_z(pose, GRIP_Z - SKEWER_Z)


def holder_plan():
    """송곳 반납 자세. 거치대 좌표는 step3 의 P_GRIP (GripperDA_v1 기준) 을 Skewer 기준으로 바꿔 쓴다."""
    tip = grip_to_skewer(P_GRIP)
    above = with_z(tip, SAFE_Z)
    grip_above = skewer_to_grip(above)
    home_above = (P_HOME[0], P_HOME[1], grip_above[2], *P_HOME[3:])   # GripperDA_v1 기준
    return Holder(above, tip, grip_above, home_above)


def travel(start, goal, height):
    """start → goal 을 height 높이에서만 수평 이동하는 직선 구간들 [(이름, 시작, 끝)]."""
    stages = []
    here = tuple(start)
    if here[2] < height - 0.5:
        up = with_z(here, height)
        stages.append(("상승", here, up))
        here = up
    across = (goal[0], goal[1], max(height, here[2]), *goal[3:])
    stages.append(("수평 이동", here, across))
    if goal[2] < across[2] - 0.5:
        stages.append(("하강", across, tuple(goal)))
    return stages


def axis(pose):
    return tool_z_axis(pose)


def describe():
    return (f"칸 위 Z {SAFE_Z:g} → 찍기 직전 자세 수직 하강 → 송곳 축 +{INSERT_MM:g} mm ({INSERT_V} mm/s, |ΔF| ≥ {INSERT_FORCE:g} N 정지)"
            f" → Z +{LIFT:g} mm → 그 높이로 포장대 위 → BOX 수직 하강 → Z −{DROP_MM:g} mm"
            f" → 송곳 축 −{RELEASE_MM:g} mm ({RELEASE_V} mm/s, 힘 기록) → Z {SAFE_Z:g} 이상\n"
            f"반납: Z {SAFE_Z:g} 로 거치대 위 → 보호 하강 ({HOLDER_V} mm/s, |ΔF| ≥ {HOLDER_FORCE:g} N 정지) → 열기"
            f" → 상승 → TCP {GRIP_TCP} → 홈")

