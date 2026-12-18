"""공통 TCP 이름과 검사 간격. 각 공정의 교시점과 속도는 공정별 설정에 둔다."""
TCP = "Skewer"
ANGLE_STEP = 2.0  # 자세 검사 간격 상한(도)
# J1~J6 절댓값 상한(도). J3 은 펜던트 안전 설정의 관절 범위 135° (URDF 는 150).
LIMITS = (360, 360, 135, 360, 360, 360)
MARGIN = 5  # 관절 한계까지 남겨 둘 여유(도), 시험 가정
STEP = 5  # 직선 검사 간격 상한(mm)
MAX_CHANGE = 10  # 직선 한 구간에서 관절별 변화 상한(도), 시험 가정

# 두 시험에서 함께 쓰는 기본 속도와 가속도다. 굴리기 배율은 roll/config.py에서 정한다.
BASE_LINE_V = 5  # 직선 속도(mm/s)
BASE_ROT_V = 3  # 정렬 회전 속도(도/s)
BASE_TURN_V = 10  # 손목 회전 속도(도/s)
LINE_A = 10  # 직선 가속도(mm/s²)
ROT_A = 6  # 정렬 회전 가속도(도/s²)
TURN_A = 10  # 손목 회전 가속도(도/s²)

# 로봇 전체 속도 비율(%, 펜던트 속도 슬라이더와 같은 값). 제어기에 남아서 앞에 실행한 프로그램의 값을 따라가므로
# step3·4 는 시작할 때 이 값으로 다시 정한다. 각 단계의 속도(mm/s, 도/s)는 이 비율이 곱해진 값으로 움직인다.
from robot_common.speed import scenario_speed  # noqa: E402
OPERATION_SPEED = scenario_speed(50)  # launch speed:= 가 있으면 그 값 (step4 도 이 값을 씀)
