"""What really happens in the work cell, for the 3D view: display only, sends nothing to the robot.

Everything is decided from live readings - the flange pose, the RG2 width and grip bit, the controller's
TCP name - so a thing moves on screen only when the robot moves it. Units are mm, robot base frame.

Balls     gripper closes at a ball -> carried -> opens -> falls into the hole under it.
          skewer tip goes into a ball and lifts -> stuck on the needle (turns with J6) -> lowered back into its
          cup, or pulled back through the red comb -> falls into the box.
Tools     brush, skewer, sauce and katsuobushi bottles: drawn at their parking place until the fingers close on
          them there, then rigidly on the flange, so the grip on screen is the taught grip.
Gas knob  turned by the wrist angle while the fingers hold it.   Oil: a cup is oiled when the brush tip reaches it.
"""
from math import atan2, degrees, exp
from time import monotonic

from PyQt5.QtGui import QMatrix4x4, QQuaternion, QVector3D

import kitchen_scene as ks
from workcell import zyz

TOOLS = ks.TOOL_SET['tools']
GRIPS = {key: tool['grip'] for key, tool in TOOLS.items() if tool.get('grip')}
HAND_Z = (TOOLS['gripper']['tcp'] or (0, 0, 208.4))[2]
R = ks.BALL_D / 2

NEAR_TOOL = 30.      # fingers this close to a parked tool when they close = that tool is gripped
NEAR_BALL = 25.
NEAR_KNOB = 25.
BALL_CLOSED = 34.    # RG2 width with a 30 mm ball or less between the fingers (measured 27.8-28.8, open 45)
BALL_EMPTY = 27.     # narrower than this without a grip bit: nothing there
LIFT_PROOF = 8.      # no grip bit, but the fingers close at a ball and rise this far: it came along
POKE = 14.           # needle tip this close to a ball centre = it went in (surface is 15)
POKE_KEEP = 20.
POUR_Z = ks.PLATE[2] + 65.
COMB_TOP = max((i['at'][2] + i['size'][2] for i in ks.ITEMS if i['id'].startswith('strip_finger') and i['at']), default=40.)


def mm(point):
    return QVector3D(*point)


def tup(v):
    return (v.x(), v.y(), v.z())


def pose_matrix(position_mm, orientation):
    m = QMatrix4x4()
    m.translate(position_mm)
    m.rotate(orientation)
    return m


def flange_of(tcp_pose, tool_z=HAND_Z):
    """Flange matrix for a taught TCP pose [x, y, z, A, B, C] whose TCP sits tool_z along the flange Z."""
    r = zyz(*tcp_pose[3:])
    m = QMatrix4x4(*r[0], tcp_pose[0], *r[1], tcp_pose[1], *r[2], tcp_pose[2], 0, 0, 0, 1)
    m.translate(0, 0, -tool_z)
    return m


def rotation(m):
    return QQuaternion.fromRotationMatrix(m.normalMatrix())


PARKED = {key: flange_of(grip['pose']).inverted()[0] for key, grip in GRIPS.items()}
# Nozzle / mouth of the bottles seen from the grip point: straight up while parked, so it turns with the wrist.
NOZZLE = {key: mm((grip['pose'][0], grip['pose'][1], grip['tip_z'])) for key, grip in GRIPS.items() if grip.get('tip_z')}


class Slide:
    """Eases the last bit of a hand-over: an offset that goes to zero, straight down under gravity if fall."""
    def __init__(self, offset, start, seconds, fall=False):
        self.offset, self.start, self.seconds, self.fall = offset, start, seconds, fall

    def at(self, now):
        t = max(0., min(1., (now - self.start) / self.seconds))
        side = 1 - t * t * (3 - 2 * t)
        z = 1 - t * t if self.fall else side
        return QVector3D(self.offset.x() * side, self.offset.y() * side, self.offset.z() * z)

    def over(self, now):
        return now - self.start >= self.seconds


class CellTracker:
    def __init__(self, clock=monotonic):
        self.clock = clock
        self.live = False        # a gripper reading has arrived: from now on the view follows the robot only
        self.order = None
        self.process = ''
        self.tool = ''           # key in GRIPS held by the fingers
        self.tool_slide = {}     # key -> Slide
        self.knob = 0.           # 0 off .. 1 on (90 degrees)
        self.knob_ref = None
        self.width = None
        self.flange = None
        self.alarm = None
        self.reset()

    def reset(self, scene=None):
        """Balls on the tray and clean cups, or what the already finished steps of the order left behind."""
        view = ks.build(ks.finished(scene))
        self.balls = []
        for i, b in enumerate(view.balls):
            self.balls.append(dict(home=ks.TRAY[i], rest=(tuple(b.centre), b.where), centre=tuple(b.centre), where=b.where,
                                   cook=b.flip, turn=QQuaternion(), held='', slide=None, sauce=None))
            if b.sauce:
                self.balls[-1]['sauce'] = -1e9
        self.oil = [-1e9 if i < view.oiled else None for i in range(len(ks.PAN))]
        self.flakes = None
        self.candidate = None    # (ball, hand height) fingers closed at a ball without a grip bit yet
        self.poke = None         # (ball, lowest tip height) needle is inside a ball that is still in its cup
        return view

    def held(self):
        return next((b for b in self.balls if b['held']), None)

    # ---------------------------------------------------------------- live update
    def update(self, flange, width, grip=False, busy=False, tcp_name='', scene=None, process='', alarm=False):
        """flange: QMatrix4x4 in mm; width/grip/busy: RG2; scene: the order's steps; process: live step name."""
        now = self.clock()
        self.follow_order(scene, process or '')
        self.live = True
        self.flange, self.width = flange, width
        new_alarm, self.alarm = alarm and not self.alarm, alarm
        hand = flange.map(QVector3D(0, 0, HAND_Z))
        if new_alarm:
            self.give_back(now)   # the step code says it slipped or was missed: back where it was taken
        self.follow_tool(flange, hand, width, grip, tcp_name, alarm, now)
        self.follow_knob(flange, hand, width, grip)
        ball = self.held()
        if ball and ball['held'] == 'skewer' and self.tool != 'skewer':
            self.send(ball, ball['rest'], now)
        if self.tool == 'skewer':
            self.follow_skewer(flange, now)
        elif self.tool:
            self.follow_pour(flange, hand, now)
        else:
            self.follow_fingers(flange, hand, width, grip, alarm, now)

    def follow_order(self, scene, process):
        name = (scene or {}).get('order')
        step = next((s['name'] for s in (scene or {}).get('steps', []) if 0 < s['used'] < s['duration']), '')
        first = self.order is None and name
        begins = process == ks.GAS != self.process
        other = bool(self.order) and bool(name) and name != self.order and (process or step) in (ks.GAS, ks.OIL, ks.LOAD)
        if first and not begins:
            self.knob = max(0., min(1., self.reset(scene).knob))
        elif begins or other:
            self.reset()
        if first or begins or other:
            self.order = name or self.order
        self.process = process

    def follow_tool(self, flange, hand, width, grip, tcp_name, alarm, now):
        if self.tool:
            if width > GRIPS[self.tool]['closed'] + 2 or (alarm and not grip):
                self.hand_over(self.tool, flange, now, -1)
                self.tool = ''
            return
        if self.held() or alarm:
            return
        for key, spec in GRIPS.items():
            if width > spec['closed']:
                continue
            named = bool(tcp_name) and tcp_name in TOOLS[key]['match']  # its own TCP is active: already in the hand
            near = hand.distanceToPoint(mm(spec['pose'][:3])) <= NEAR_TOOL and (grip or not spec.get('needs_bit'))
            if named or near:
                self.tool, self.candidate = key, None
                if near:
                    self.hand_over(key, flange, now, 1)
                return

    def hand_over(self, key, flange, now, sign):
        grip = mm(GRIPS[key]['pose'][:3])
        gap = (flange * PARKED[key]).map(grip) - grip  # where the hand has it, from where it is parked
        self.tool_slide[key] = Slide(gap * -sign, now, .3 if gap.length() < 40 else .8)

    def follow_knob(self, flange, hand, width, grip):
        if self.tool or not grip or width > 25 or hand.distanceToPoint(mm(ks.KNOB)) > NEAR_KNOB:
            self.knob_ref = None
            return
        y = flange.mapVector(QVector3D(0, 1, 0))
        yaw = degrees(atan2(y.y(), y.x()))
        if self.knob_ref is None:  # the handle lies between the fingers: across the closing direction (flange X)
            self.knob_ref = (yaw, (yaw + 135) % 180 - 135)
        turned = (yaw - self.knob_ref[0] + 180) % 360 - 180
        self.knob = max(-.1, min(1.1, -(self.knob_ref[1] + turned) / 90))

    def follow_fingers(self, flange, hand, width, grip, alarm, now):
        ball = self.held()
        if ball:
            if width > BALL_CLOSED + 2:
                self.put_down(ball, hand, now)
            else:
                ball['centre'] = tup(hand)
            return
        if width > BALL_CLOSED or alarm:
            self.candidate = None
            return
        if self.candidate is None:
            near = min((b for b in self.balls if b['where'] in ('tray', 'pan', 'other')),
                       key=lambda b: mm(b['centre']).distanceToPoint(hand), default=None)
            if near is None or mm(near['centre']).distanceToPoint(hand) > NEAR_BALL:
                return
            self.candidate = (near, hand.z())
        ball, z = self.candidate
        if grip or (BALL_EMPTY <= width and hand.z() > z + LIFT_PROOF):
            self.candidate = None
            ball.update(held='gripper', where='hand', rel=QVector3D(0, 0, HAND_Z), slide=Slide(mm(ball['centre']) - hand, now, .3),
                        centre=tup(hand))

    def put_down(self, ball, at, now):
        spots = [(p, 'pan') for p in ks.PAN + ks.PAN2] + [(b['home'], 'tray') for b in self.balls]
        free = [s for s in spots if not any(b is not ball and not b['held'] and b['where'] != 'plate'
                                            and abs(b['centre'][0] - s[0][0]) < 8 and abs(b['centre'][1] - s[0][1]) < 8
                                            for b in self.balls)]
        gap = lambda s: ((s[0][0] - at.x()) ** 2 + (s[0][1] - at.y()) ** 2) ** .5  # noqa: E731
        best = min(free, key=gap, default=None)
        if best is None or gap(best) > NEAR_BALL or not -20 < at.z() - best[0][2] < 70:
            surface = ks.PLATE[2] if at.x() > 540 else ks.FLOOR + 30  # let go away from any hole: lies below the hand
            best = ((at.x(), at.y(), min(at.z(), surface + R)), 'other')
        self.send(ball, best, now, at)

    def send(self, ball, spot, now, at=None):
        """The ball leaves the hand and falls (or rolls) to spot = (centre, where)."""
        here = at if at is not None else mm(ball['centre'])
        gap = here - mm(spot[0])
        ball.update(centre=tuple(spot[0]), where=spot[1], rest=(tuple(spot[0]), spot[1]), held='',
                    slide=Slide(gap, now, .35 if gap.length() < 60 else .55, fall=gap.z() > 0))

    def give_back(self, now):
        ball = self.held()
        if ball:
            self.send(ball, ball['rest'], now)
        self.candidate = self.poke = None

    def follow_skewer(self, flange, now):
        tip = flange.map(mm(TOOLS['skewer']['tcp'][:3]))
        axis = flange.mapVector(QVector3D(0, 0, 1))
        ball = self.held()
        if not ball:
            if self.poke and mm(self.poke[0]['centre']).distanceToPoint(tip) > POKE_KEEP:
                self.poke = None
            if not self.poke:
                inside = [b for b in self.balls if b['where'] == 'pan' and mm(b['centre']).distanceToPoint(tip) <= POKE]
                if inside:
                    self.poke = (min(inside, key=lambda b: mm(b['centre']).distanceToPoint(tip)), tip.z())
                return
            ball, low = self.poke
            if tip.z() <= low + 3:
                self.poke = (ball, min(low, tip.z()))
                return
            self.poke = None     # the needle goes up with the ball on it
            ball.update(held='skewer', where='hand', rel=flange.inverted()[0].map(mm(ball['centre'])), slide=None,
                        start=rotation(flange), turn0=ball['turn'], cook0=ball['cook'], up=False, deep=None, stopped=None)
        centre = flange.map(ball['rel'])
        rest, reach = mm(ball['rest'][0]), QVector3D.dotProduct(tip, axis)
        spun = rotation(flange) * ball['start'].conjugated()
        ball['turn'] = spun * ball['turn0']
        if abs(axis.z()) < .5:   # flipping: the needle lies flat and the wrist rolls the ball over
            ball['cook'] = max(ball['cook0'], min(1., 2 * degrees(_half_angle(spun)) / 180))
        in_box = tip.x() > ks.COMB_X - 10 and centre.z() < COMB_TOP + 25
        at_cup = ball['up'] and abs(centre.x() - rest.x()) < 20 and abs(centre.y() - rest.y()) < 20 and centre.z() < rest.z() + 40
        ball['up'] = ball['up'] or centre.z() > rest.z() + 60  # both steps lift 90 mm
        if not (in_box or at_cup):
            ball.update(deep=None, stopped=None, centre=tup(centre))
            return
        if ball['deep'] is None or reach >= ball['deep'] - 2:
            ball['deep'] = reach if ball['deep'] is None else max(ball['deep'], reach)
            ball['centre'] = tup(centre)
            if at_cup and centre.z() <= rest.z() + 4:
                self.settle(ball, now)
            return
        # The needle pulls back: the comb (or the cup) holds the ball while the needle slides out of it.
        if ball['stopped'] is None:
            ball['stopped'] = ball['centre']
        if ball['deep'] - reach > 12:
            if in_box:
                boxed = sum(b['where'] == 'plate' for b in self.balls)
                self.send(ball, (ks.PLATE_SPOTS[min(boxed, len(ks.PLATE_SPOTS) - 1)], 'plate'), now, mm(ball['stopped']))
            else:
                self.settle(ball, now)

    def settle(self, ball, now):
        self.send(ball, ball['rest'], now)
        if ball['cook'] > .8:
            ball['cook'] = 1.

    def follow_pour(self, flange, hand, now):
        if self.tool == 'brush':
            tip = flange.map(mm(TOOLS['brush']['tcp'][:3]))
            for i, p in enumerate(ks.OIL_POINTS):
                if self.oil[i] is None and abs(tip.x() - p[0]) < 12 and abs(tip.y() - p[1]) < 12 and tip.z() <= p[2] + 4:
                    self.oil[i] = now
            return
        tip = (flange * PARKED[self.tool]).map(NOZZLE[self.tool])
        if tip.z() > hand.z() - 30 or tip.x() < ks.COMB_X:
            return
        if self.tool == 'katsuo':
            self.flakes = self.flakes if self.flakes is not None else now
            return
        for b in self.balls if tip.z() < POUR_Z else ():  # lowered to the box: the step code squeezes only here
            if b['where'] == 'plate' and b['sauce'] is None and abs(tip.x() - b['centre'][0]) < 18 and abs(tip.y() - b['centre'][1]) < 18:
                b['sauce'] = now

    # ---------------------------------------------------------------- for drawing
    def ramp(self, since, seconds=1.):
        return 0. if since is None else max(0., min(1., (self.clock() - since) / seconds))

    def animating(self):
        now = self.clock()
        return (any(b['slide'] and not b['slide'].over(now) for b in self.balls)
                or any(not s.over(now) for s in self.tool_slide.values())
                or any(0 <= now - t < 1.2 for t in [*self.oil, self.flakes, *(b['sauce'] for b in self.balls)] if t is not None))

    def view(self, flange=None):
        """Balls to draw. flange: the drawn arm's flange (mm), so a held ball stays on the drawn hand."""
        now, out = self.clock(), []
        for b in self.balls:
            centre = mm(b['centre'])
            if b['held'] and flange is not None and not b.get('stopped'):
                centre = flange.map(b['rel'])
            if b['slide']:
                centre = centre + b['slide'].at(now)
            out.append(ks.Ball(b['where'], tup(centre), b['cook'], self.ramp(b['sauce']), b['turn']))
        return out

    def tool_matrix(self, key, flange, held=None):
        """Moves a tool from its parking place to the hand (mm); identity while parked."""
        holding = self.tool == key if held is None else held
        m = QMatrix4x4()
        if key in self.tool_slide:
            m.translate(self.tool_slide[key].at(self.clock()))
        return m * flange * PARKED[key] if holding else m

    def squeeze(self, key, held=None):
        """Free width between the fingers when they are around this bottle, else None."""
        if self.width is None or self.flange is None:
            return None
        hand = self.flange.map(QVector3D(0, 0, HAND_Z))
        near = hand.distanceToPoint(mm(GRIPS[key]['pose'][:3])) <= NEAR_TOOL
        return self.width if self.tool == key or (near and not self.tool) else None


def _half_angle(q):
    from math import acos
    return acos(max(-1., min(1., abs(q.normalized().scalar()))))


def pinch(height, grip_height, radius, width):
    """Bottle radius along the closing direction: pressed in to the fingers at the grip, round away from it."""
    if width is None or width / 2 >= radius:
        return radius
    s = exp(-((height - grip_height) / 24) ** 2)
    return radius * (1 - s) + width / 2 * s
