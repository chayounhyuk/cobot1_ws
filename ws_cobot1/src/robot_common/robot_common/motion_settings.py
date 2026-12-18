"""경로 검사 간격, 관절 한계 여유와 기본 속도 (step3 common/settings.py 와 같은 값).

각 공정의 교시점과 공정별 속도는 각 step의 config.py에 둔다.
"""
ANGLE_STEP = 2.0  # 자세 검사 간격 상한(도)
# M0609 URDF J1~J6 절댓값 상한(도). 현장 제한은 별도로 확인한다.
LIMITS = (360, 360, 150, 360, 360, 360)
MARGIN = 5  # 관절 한계까지 남겨 둘 여유(도), 시험 가정
STEP = 5  # 직선 검사 간격 상한(mm)
MAX_CHANGE = 10  # 직선 한 구간에서 관절별 변화 상한(도), 시험 가정

# 기본 속도와 가속도
BASE_LINE_V = 5  # 직선 속도(mm/s)
BASE_ROT_V = 3  # 정렬 회전 속도(도/s)
BASE_TURN_V = 10  # 손목 회전 속도(도/s)
LINE_A = 10  # 직선 가속도(mm/s²)
ROT_A = 6  # 정렬 회전 가속도(도/s²)
TURN_A = 10  # 손목 회전 가속도(도/s²)
