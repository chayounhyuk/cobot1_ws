"""실물 도포와 시험에서 공유하는 RG2 폭 제어와 동작별 현장 확인."""
from . import real_config


def validate():
    """검증한 파지·조임 폭과 서버 힘 설정을 확인한다."""
    hold = real_config.profile("hold")
    real_config.profile("squeeze")
    if not real_config.GRIP_TESTED:
        raise SystemExit("고무통 파지·조임·복원 시험 미확인")
    if not hold < real_config.BOTTLE_MM < real_config.SERVICE_OPEN_MM <= 110:
        raise SystemExit("RG2 열림 폭과 통 지름 확인 필요")
    if real_config.PROFILES["hold"][1] != real_config.PROFILES["squeeze"][1]:
        raise SystemExit("폭 제어 중에는 서버 힘을 변경할 수 없습니다.")
