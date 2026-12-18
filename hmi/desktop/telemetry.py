from math import hypot

STATES = {0: '초기화', 1: '대기', 2: '이동 중', 3: '서보 OFF', 4: '직접 교시',
          5: '안전 정지', 6: '비상정지', 7: '홈 복귀', 8: '복구', 9: '안전 정지 2',
          10: '서보 OFF 2', 15: '준비 안 됨'}
MODES = {0: '수동', 1: '자동'}
COLLISIONS = {9011, 7060, 7067}


def describe(mapping, value):
    return '미확인' if value is None else mapping.get(value, f'코드 {value}')


def summary(values):
    return '     |     '.join([
        '실기 상태  ' + describe(STATES, values.get('state')),
        '운전 모드  ' + describe(MODES, values.get('mode')),
        '속도 모드  ' + describe({0: '일반', 1: '감속'}, values.get('speedMode')),
    ])


def vector(values, key):
    data = values.get(key)
    if not data:
        return '—'
    return '     '.join(f'{v:.2f}' for v in data)


def rates(values):
    velocity = values.get('velocity')
    if not velocity:
        return '선속도 —     각속도 —'
    return f'선속도 {hypot(*velocity[:3]):.1f} mm/s     각속도 {hypot(*velocity[3:]):.1f} °/s'


def operating_state(values):
    state, mode = values.get('state'), values.get('mode')
    if state in (3, 5, 6, 9, 10, 15):
        return 'ERROR'
    if state not in STATES or mode not in MODES:
        return '미확인'
    if mode == 0:
        return 'MANUAL'
    return 'IDLE' if state == 1 else 'AUTO'
