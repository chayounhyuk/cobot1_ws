"""시나리오 전체 속도 (2026-12-17 HMI 추가).

launch 의 speed:=N 이 모든 단계 프로세스에 환경변수 TAKOYAKI_SPEED=N 으로 넘겨 준다.
값이 있으면 각 단계의 기본 전체 속도(%) 대신 이 값을 쓴다. 없거나 잘못되면 각 단계 기본값 그대로.
"""
import os

ENV = "TAKOYAKI_SPEED"


def scenario_speed(default):
    value = os.environ.get(ENV, "").strip()
    if value.isdigit() and 1 <= int(value) <= 100:
        return int(value)
    return default
