"""가상 시험과 교시 좌표 미리보기의 지그재그 공통 설정."""

from . import config

ZIGZAG_DOWN_MM = 15.0  # 사용자 지정 Base Z 도포 전 하강 및 종료 후 상승 거리(mm)
ZIGZAG_LENGTH_MM = config.BACK_MM  # 수평 손끝 방향의 반대로 진행하는 거리(mm)
ZIGZAG_AMPLITUDE_MM = 20.0  # 중심선에서 전후로 벗어나는 최대 거리(mm)
ZIGZAG_COUNT = 3  # 한 번은 앞, 뒤, 중심선으로 이어지는 한 주기
POINTS_PER_CYCLE = 16  # 한 주기의 경유점 수, 양쪽 끝을 포함하도록 4의 배수 사용
MAX_POINTS = 100  # 가상 제어기의 관절 스플라인 경유점 상한
