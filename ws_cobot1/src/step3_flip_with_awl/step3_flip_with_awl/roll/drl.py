"""칸 하나의 굴리기를 두산 로봇 명령문(DRL)으로 변환한다. 로봇에 전송하지 않는다."""
from . import config as c


def _num(values):
    return ", ".join(f"{float(v):.3f}" for v in values)


def build(p, approach_j=None):
    """경유 → 접근 → 하강 → 삽입 → 되돌아 나옴 → 상승 → J6 회전 → 회전 후 하강 → 보호 하강(찌른 높이까지, 힘 초과 시 정지) → 후퇴 → 상승 → 경유.

    approach_j 는 실행 전 검사에서 제어기 역기구학으로 구한 접근 관절각이다.
    None 이면 오프라인 미리보기용으로 자리 표시만 넣는다(전송 불가 문자열).
    """
    if approach_j is None:
        approach = "posj(<접근 관절각: 실행 전 검사에서 계산>)"
    else:
        approach = f"posj({_num(approach_j)})"
    line = f"v={c.LINE_V}, a={c.LINE_A}, ref=DR_BASE"
    free = f"v={c.FREE_LINE_V}, a={c.FREE_LINE_A}, ref=DR_BASE"  # 공을 꽂지 않은 구간
    joint = f"v={c.JOINT_V}, a={c.JOINT_A}"
    tag = f"ROLL {p.name}"
    return f"""tp_log("{tag}: transit")
movej(posj({_num(c.MID_J)}), {joint})
movej({approach}, {joint})
tp_log("{tag}: descend and insert")
movel(posx({_num(p.target)}), {free})
movel(posx({_num(p.insert)}), {line})
movel(posx({_num(p.hold)}), {line})
movel(posx({_num(p.lift)}), {line})
movej(posj(0, 0, 0, 0, 0, {c.TURN}), v={c.TURN_V}, a={c.TURN_A}, mod=DR_MV_MOD_REL)
movel(posx({_num(p.start)}), {line})
tp_log("{tag}: guarded descent")
wait(0.5)
fz0 = 0.0
for i in range({c.FORCE_SAMPLES}):
    fz0 = fz0 + get_tool_force(DR_BASE)[2]
    wait(0.02)
fz0 = fz0 / {c.FORCE_SAMPLES}
here, sol = get_current_posx(ref=DR_BASE)
amovel(posx(here[0], here[1], {p.bottom[2]:.3f}, here[3], here[4], here[5]), v={c.CONTACT_V}, a={c.CONTACT_A}, ref=DR_BASE)
contact = False
count = 0
while True:
    wait(0.01)
    count = count + 1
    if abs(get_tool_force(DR_BASE)[2] - fz0) >= {c.CONTACT_FORCE}:
        stop(DR_SSTOP)
        contact = True
        break
    if count > 30 and check_motion() == DR_STATE_IDLE:
        break
    if count > {c.FORCE_TIMEOUT_LOOPS}:
        stop(DR_SSTOP)
        break
while check_motion() != DR_STATE_IDLE:
    wait(0.01)
here, sol = get_current_posx(ref=DR_BASE)
if contact:
    tp_log("{tag}: SAFETY STOP (force) at z " + str(here[2]))
else:
    tp_log("{tag}: reached z " + str(here[2]))
movel(posx(0, 0, {-c.RETRACT_MM:.3f}, 0, 0, 0), v={c.LINE_V}, a={c.LINE_A}, ref=DR_TOOL, mod=DR_MV_MOD_REL)
here, sol = get_current_posx(ref=DR_BASE)
if here[2] < {c.SAFE_Z:.3f}:
    movel(posx(here[0], here[1], {c.SAFE_Z:.3f}, here[3], here[4], here[5]), {free})
movej(posj({_num(c.MID_J)}), {joint})
tp_log("{tag}: done")
"""
