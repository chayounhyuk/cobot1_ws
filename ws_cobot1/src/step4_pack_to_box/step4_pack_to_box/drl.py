"""step4 두산 로봇 명령문(DRL) 만들기. 로봇에 전송하지 않는다."""
from step3_flip_with_awl.pick.config import HOME

from . import config as c


def _num(values):
    return ", ".join(f"{float(v):.3f}" for v in values)


def _v(pair):
    return f"[{pair[0]}, {pair[1]}]"


def _line(pose, v=None, a=None):
    v = _v(c.TRAVEL_V) if v is None else v
    a = _v(c.TRAVEL_A) if a is None else a
    return f"movel(posx({_num(pose)}), v={v}, a={a}, ref=DR_BASE)\n"


def _stages(stages):
    """마지막 구간(찍기 직전 / 거치대 위로 다가가기)은 NEAR 속도 (2026-12-17 HMI: 이동 구간만 빠르게)."""
    last = len(stages) - 1
    return "".join(_line(goal, *((_v(c.NEAR_V), _v(c.NEAR_A)) if i == last else ())) for i, (_, _, goal) in enumerate(stages))


def _baseline():
    """정지한 채 힘 기준값(Base X·Y·Z 평균)을 잰다."""
    return f"""wait(0.5)
f0 = [0.0, 0.0, 0.0]
for i in range({c.FORCE_SAMPLES}):
    f = get_tool_force(DR_BASE)
    for k in range(3):
        f0[k] = f0[k] + f[k] / {c.FORCE_SAMPLES}
    wait(0.02)
"""


def _guarded(target, v, force):
    """target 까지 천천히 직선 이동하면서 |ΔF| ≥ force 면 정지한다. 끝나면 contact 변수에 결과."""
    return _baseline() + f"""amovel(posx({_num(target)}), v={v}, a={c.GUARD_A}, ref=DR_BASE)
contact = False
count = 0
while True:
    wait(0.01)
    count = count + 1
    f = get_tool_force(DR_BASE)
    d2 = (f[0] - f0[0]) * (f[0] - f0[0]) + (f[1] - f0[1]) * (f[1] - f0[1]) + (f[2] - f0[2]) * (f[2] - f0[2])
    if d2 >= {force * force:.1f}:
        stop(DR_SSTOP)
        contact = True
        break
    if count > 30 and check_motion() == DR_STATE_IDLE:
        break
    if count > {c.GUARD_TIMEOUT_LOOPS}:
        stop(DR_SSTOP)
        break
while check_motion() != DR_STATE_IDLE:
    wait(0.01)
here, sol = get_current_posx(ref=DR_BASE)
"""


def carry(p, start_stages):
    """현재 위치 → 칸 위 → 찍기 직전 → 보호 전진(꽂기) → 상승 → 포장대 위 (공을 꽂은 채)."""
    tag = f"PACK {p.name}"
    return (f'tp_log("{tag}: to cell")\n' + _stages(start_stages)
            + f'tp_log("{tag}: insert")\n'
            + _guarded(p.insert, c.INSERT_V, c.INSERT_FORCE)
            + f"""if contact:
    tp_log("{tag}: FORCE STOP ({c.INSERT_FORCE:g} N) at z " + str(here[2]) + ", carry on")
else:
    tp_log("{tag}: inserted z " + str(here[2]))
movel(posx(here[0], here[1], {p.carry_z:.3f}, here[3], here[4], here[5]), v={_v(c.TRAVEL_V)}, a={_v(c.TRAVEL_A)}, ref=DR_BASE)
tp_log("{tag}: to box")
""" + _line(p.box_above) + f'tp_log("{tag}: above box")\n')


def release(p):
    """포장대 위 → BOX 하강 → Z −DROP → 송곳 축 후퇴 (힘 기록) → SAFE_Z 이상."""
    tag = f"PACK {p.name}"
    ax = c.axis(p.drop)
    return (f'tp_log("{tag}: down to box")\n' + _line(p.box, _v(c.NEAR_V), _v(c.NEAR_A)) + _line(p.drop, v=c.DROP_V, a=c.GUARD_A)
            + f'tp_log("{tag}: release")\n' + _baseline()
            + f"""ax = [{_num(ax)}]
amovel(posx({_num(p.out)}), v={c.RELEASE_V}, a={c.GUARD_A}, ref=DR_BASE)
peak = 0.0
dmax = 0.0
count = 0
while True:
    wait(0.01)
    count = count + 1
    f = get_tool_force(DR_BASE)
    along = (f[0] - f0[0]) * ax[0] + (f[1] - f0[1]) * ax[1] + (f[2] - f0[2]) * ax[2]
    if abs(along) > abs(peak):
        peak = along
    d2 = (f[0] - f0[0]) * (f[0] - f0[0]) + (f[1] - f0[1]) * (f[1] - f0[1]) + (f[2] - f0[2]) * (f[2] - f0[2])
    if d2 > dmax:
        dmax = d2
    if count > 30 and check_motion() == DR_STATE_IDLE:
        break
    if count > {c.GUARD_TIMEOUT_LOOPS}:
        break
while check_motion() != DR_STATE_IDLE:
    wait(0.01)
tp_log("{tag}: pull force peak along skewer " + str(peak) + " N, max dF^2 " + str(dmax))
""" + _line(p.clear) + f'tp_log("{tag}: done")\n')


def holder_down(h, start_stages):
    """거치대 위로 이동 → 보호 하강. 힘으로 멈추면 거기서 멈추고, PC 가 그 자리에서 그리퍼를 연다 (사용자 결정)."""
    return ('tp_log("RETURN: to holder")\n' + _stages(start_stages)
            + 'tp_log("RETURN: guarded descent")\n'
            + _guarded(h.tip, c.HOLDER_V, c.HOLDER_FORCE)
            + f"""if contact:
    tp_log("RETURN: SAFETY STOP ({c.HOLDER_FORCE:g} N) at z " + str(here[2]) + ", open gripper here")
else:
    tp_log("RETURN: in holder")
""")


def holder_up(h):
    """그리퍼를 연 뒤 수직 상승 (Skewer TCP 기준 좌표)."""
    return 'tp_log("RETURN: lift empty gripper")\n' + _line(h.above)


def go_home(h):
    """TCP GripperDA_v1 로 바꾼 뒤: 같은 높이로 홈 위 → 홈 관절각."""
    return ('tp_log("RETURN: home")\n' + _line(h.home_above)
            + f"movej(posj({_num(HOME)}), v={c.HOME_V}, a={c.HOME_V})\n" + 'tp_log("RETURN: done")\n')
