"""Positions of the takoyaki props (robot base frame, mm, from workcell.yaml) and the planned scene.

build() draws an order from its step progress (planned time). It is the picture only while there are no live
gripper readings; with the real robot cell_tracker.py decides everything from the arm and the RG2.
"""
from dataclasses import dataclass, field

import workcell

CELL, CELL_ERROR = workcell.load_workcell()
TOOL_SET, TOOL_ERROR = workcell.load_tools()
BALLS = CELL['balls']['count']
BALL_D = CELL['balls']['diameter']
HELD_WIDTH = CELL['balls']['held_width']


def ball_in_fingers(width, grip, busy, before=None):
    """Is the RG2 holding a ball? From the Compute Box: the grip-detected bit, or fingers that stopped wider than
    the empty close (step2 closes to 28 mm; a 30 mm ball stops them earlier). While the fingers are still moving
    the answer stays as it was. None = no gripper reading."""
    if width is None:
        return None
    if busy:
        return before
    return bool(grip) or HELD_WIDTH[0] <= width <= HELD_WIDTH[1]
TRAY = tuple(CELL['tray']['holes'][:BALLS])
# Ball centres in the cups: where the skewer finds them (pan.cells). pan.holes is the hand when step2 lets go, higher.
PAN = tuple((CELL['pan'].get('cells') or CELL['pan']['holes'])[:BALLS])
OIL_POINTS = tuple(CELL['pan'].get('oil_points') or PAN)[:BALLS]  # brush tip in each cup, same order as PAN
KNOB = CELL['gas_knob']['at']
FLOOR = CELL['floor_z']  # table surface under the robot base, as the web grid
PLATE = CELL['plate']['at']  # assumed unless workcell.yaml says otherwise; sits on the table
ITEMS = CELL['items']  # extra equipment from workcell.yaml (oil cup, holders...); at None = position not entered
PLATE_SPOTS = tuple((PLATE[0] + dx, PLATE[1] + dy, PLATE[2] + BALL_D / 2 + 2)
                    for dx, dy in ((-16, 16), (-16, -16), (16, 16), (16, -16)))[:BALLS]

GAS, OIL, LOAD, FLIP, PLATING, SAUCE, GAS_OFF = STEPS = (
    '가스레인지 켜기', '기름 바르기', '타코야키 로딩', '타코야키 뒤집기', '플레이팅', '소스 바르기', '가스레인지 끄기')
# step -> tool name shown in the caption, from tools.yaml steps
TOOLS = {step: TOOL_SET['tools'][key]['name'] for step, key in TOOL_SET['steps'].items()}


@dataclass
class Ball:
    where: str          # 'tray' | 'pan' | 'plate'
    centre: tuple
    flip: float = 0.    # 0 raw .. 1 turned over and cooked
    sauce: float = 0.   # 0 none .. 1
    turn: object = None  # QQuaternion, live view only


@dataclass
class Scene:
    order: str = ''
    knob: float = 0.    # 0..1 of the 90 degree turn
    oiled: int = 0
    balls: list = field(default_factory=list)
    step: str = ''
    tool: str = ''
    known: bool = True
    n: int = BALLS      # balls in the order

    @property
    def flame(self):
        return self.knob >= 1


def counted(fraction, n=BALLS):
    return min(n, int(fraction * n + 1e-9))


def build(scene):
    """scene: {'order', 'steps': [{'name', 'used', 'duration'}]} from /api/kitchen/operator, or None."""
    if not scene:
        return Scene(balls=[Ball('tray', p) for p in TRAY])
    done = {s['name']: min(1., s['used'] / s['duration']) if s['duration'] else 1. for s in scene['steps']}
    if not set(STEPS) <= set(done):
        return Scene(scene.get('order', ''), balls=[Ball('tray', p) for p in TRAY], known=False)
    known = True
    p ={name: done.get(name, 0.) for name in STEPS}
    active = next((s for s in scene['steps'] if 0 < s['used'] < s['duration']), None)
    step = active['name'] if active else ''
    n = max(1, min(BALLS, int(scene.get('balls') or BALLS)))  # ordered balls; the rest stay on the tray
    loaded, plated, sauced = counted(p[LOAD], n), counted(p[PLATING], n), counted(p[SAUCE], n)
    balls = []
    for i in range(BALLS):
        if i >= n:
            ball = Ball('tray', TRAY[i])
        elif i < plated:
            ball = Ball('plate', PLATE_SPOTS[i], 1., i < sauced)
        elif i < loaded:
            ball = Ball('pan', PAN[i], max(0., min(1., p[FLIP] * n - i)))
        else:
            ball = Ball('tray', TRAY[i])
        balls.append(ball)
    return Scene(scene.get('order', ''), p[GAS] - p[GAS_OFF], counted(p[OIL], n), balls, step, TOOLS.get(step, ''), known, n)


def _comb_x():
    """Robot-side face of the red comb fingers in front of the box (workcell.yaml strip_finger*)."""
    fingers = [i for i in ITEMS if i['id'].startswith('strip_finger') and i['at'] is not None]
    return max(i['at'][0] + i['size'][0] / 2 for i in fingers) if fingers else PLATE[0] - 60


COMB_X = _comb_x()
PAN2 = tuple((p[0], p[1], PAN[0][2]) for p in CELL['pan2']['holes']) if CELL.get('pan2') else ()


def finished(scene):
    """The order with only its finished steps counted: what those steps left behind, no guessing inside a step."""
    if not scene:
        return None
    return dict(scene, steps=[dict(s, used=s['used'] if s['used'] >= s['duration'] else 0) for s in scene['steps']])


def caption(view):
    if not view.order:
        return '타코야키 · 주문 대기'
    if not view.known:
        return f'{view.order} · 이전 공정표 주문 · 타코야키 표시 생략'
    text = f'{view.order} · {view.step or "단계 대기"}'
    if view.tool:
        text += f' · 도구 {view.tool}'
    return text + ' · 예정 시간 기준'
