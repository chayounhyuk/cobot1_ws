"""실물 도포 한 사이클의 구간별 가속도. 좌표와 회전 설정은 기존 교시 경로에서 읽는다."""
from . import real_config

# 짧은 직선에서 최고 속도보다 가속 시간이 길어지는 문제를 비교하기 위한 미검증 시험값.
TRANSFER_A = 15  # 통과 박스 사이의 긴 이송 직선만 적용(mm/s²)
STROKE_A = 20  # 지그재그 직선만 적용(mm/s²)
LABELS = ("측면 진입", "파지·이송", "뒤집기", "도포 높이 하강", "지그재그",
          "폭 복원·상승", "회전 복원", "반납", "개방·후퇴")


def acceleration(phase, index, tuned):
    """도포 1~9구간과 구간 안의 직선 번호(0부터)에 따라 가속도를 선택한다."""
    if tuned:
        if phase == 5:
            return STROKE_A
        if (phase, index) in ((2, 2), (8, 0)):
            return TRANSFER_A
    return real_config.LINE_A
