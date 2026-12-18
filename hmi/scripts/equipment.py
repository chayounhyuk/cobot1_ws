"""Bounded operator commands for the locally verified M0609 bridge."""
from collections import deque
from threading import Event, Lock, Thread
from math import dist, isfinite
from dataclasses import dataclass
from robot_telemetry import decode
from time import monotonic
from uuid import uuid4

from dsr_msgs2 import srv
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'desktop'))
from preview import reachable_lift  # numpy-only M0609 model, no Qt

SERVICES = {
    'mode': ('system/set_robot_mode', srv.SetRobotMode),
    'speed': ('motion/change_operation_speed', srv.ChangeOperationSpeed),
    'pause': ('motion/move_pause', srv.MovePause),
    'resume': ('motion/move_resume', srv.MoveResume),
    'lift': ('motion/move_line', srv.MoveLine),
    'tcp': ('aux_control/get_current_posx', srv.GetCurrentPosx),
    'move': ('motion/move_joint', srv.MoveJoint),
    'jog': ('motion/jog', srv.Jog),
    'control': ('system/set_robot_control', srv.SetRobotControl),
    'line': ('motion/move_line', srv.MoveLine),  # typed TCP target (goto), straight line
}
# Typed targets (goto): auto mode only, slow, and at most this far from where the arm is now.
GOTO_JOINT_MAX = 90.   # degrees per command
GOTO_TCP_MAX = (200., 45.)  # mm for X/Y/Z, degrees for A/B/C
GOTO_JOINT_VEL, GOTO_LINE_VEL = 10., (50., 20.)  # deg/s; mm/s and deg/s (scaled by the operation speed %)
# Teach pendant recovery from the HMI: robot state -> SetRobotControl value.
# 5 SAFE_STOP -> 2 CONTROL_RESET_SAFET_STOP (안전 복구), 3 SAFE_OFF -> 3 CONTROL_RESET_SAFET_OFF (서보 ON).
# SAFE_STOP2 / SAFE_OFF2 (9, 10) need the recovery mode on the pendant and are not offered.
RECOVERY = {5: 2, 3: 3}
HOME = (0., 0., 90., 0., 90., 0.)
LIMITS = (360, 360, 150, 360, 360, 360)


# HOME goes straight to the HOME joints in one MoveJoint (user decision 2026-12-15). The base +Z lift
# stage stays available behind this switch; it was rejected (1206) near the stretched-elbow pose.
HOME_LIFT = False
LIFT_MM = 100.
LIFT_RATE = 20.  # mm/s before the controller speed override
MOTION_IDLE = 0
MOTION_BUSY = 2
RESUME_CHECK_SECONDS = 3.
# The controller drops state/mode for ~0.1 s every few tens of seconds. Do not throw away the
# approved speed or a running HOME for that; still issue no command token during the gap.
STATE_GAP_SECONDS = 1.5
MIN_LIFT_MM = 5.  # below this the lift is skipped and HOME goes straight to the joint return
HOME_SPEED = 50  # HOME always runs at this operation speed: one press, no slider approval
# Manual mode jog (teach pendant style). The controller keeps jogging until it gets speed 0,
# so the HMI must keep refreshing while the key is held; silence or a time cap stops it here.
JOG_SPEED = 10.  # % of the controller jog speed
JOG_KEEPALIVE = .4
JOG_MAX_SECONDS = 15.
JOG_LIMIT_MARGIN = 3.  # deg before the joint range limit
# Jog value: ±1..6 = joint J1..J6, ±7..9 = TCP X, Y, Z and ±10..12 = TCP RX, RY, RZ (turn about the base
# X, Y, Z axes through the TCP), all in the robot base frame (Jog axis 6..11).
JOG_AXES = 12


@dataclass
class Jog:
    axis: int  # 0..5 joints, 6..8 TCP X, Y, Z, 9..11 TCP RX, RY, RZ (base frame)
    sign: int
    start: float
    seen: float
    joints: tuple = ()  # joints when the jog started


def near_limit(jog, joints):
    """Joint jog: that joint reaches its range margin. TCP jog: any joint moves further into its margin."""
    if jog.axis < 6:
        return jog.sign * joints[jog.axis] >= LIMITS[jog.axis] - JOG_LIMIT_MARGIN
    return any(abs(now) >= limit - JOG_LIMIT_MARGIN and abs(now) > abs(was) + .05
               for now, was, limit in zip(joints, jog.joints, LIMITS))


def tcp_gap(a, b):
    """How far a TCP pose is from another: mm for position, plus degrees for orientation (wrapped)."""
    turn = max(abs((x - y + 180) % 360 - 180) for x, y in zip(a[3:6], b[3:6]))
    return dist(a[:3], b[:3]) + turn


def goto_request(value, joints, tcp):
    """Typed target for one jog row: value = [row, target]; rows 1~6 joints (deg), 7~12 TCP X,Y,Z (mm) / A,B,C (deg).
    Returns (key, request, joint goal, posx goal, label) or a refusal string."""
    if (not isinstance(value, list) or len(value) != 2 or type(value[0]) is not int
            or type(value[1]) not in (int, float) or not isfinite(value[1])):
        return 'blocked'
    row, target = value[0], float(value[1])
    if 1 <= row <= 6:
        i = row - 1
        if abs(target) > LIMITS[i] - JOG_LIMIT_MARGIN or abs(target - joints[i]) > GOTO_JOINT_MAX:
            return 'limit'
        goal = list(joints)
        goal[i] = target
        req = srv.MoveJoint.Request(pos=goal, vel=GOTO_JOINT_VEL, acc=GOTO_JOINT_VEL, sync_type=1, mode=0)
        return 'move', req, goal, None, f'J{row} → {target:.1f}°'
    if 7 <= row <= 12:
        if not tcp or len(tcp) < 6:
            return 'unavailable'
        i = row - 7
        change = abs((target - tcp[i] + 180) % 360 - 180) if i >= 3 else abs(target - tcp[i])
        if change > GOTO_TCP_MAX[i >= 3]:
            return 'limit'
        goal = list(tcp[:6])
        goal[i] = target
        req = srv.MoveLine.Request(pos=goal, ref=0, mode=0, vel=list(GOTO_LINE_VEL), acc=[2 * v for v in GOTO_LINE_VEL],
                                   sync_type=1)
        return 'line', req, None, goal, f'TCP {"XYZABC"[i]} → {target:.1f}{"mm" if i < 3 else "°"}'
    return 'blocked'


def home_mode():
    return 'lift' if HOME_LIFT else 'joint'


@dataclass
class Lift:
    xyz: tuple
    deadline: float
    start: tuple = ()
    last: tuple = ()
    mm: float = LIFT_MM
    moving: bool = False
    idle_since: float = 0.


class Equipment:
    def __init__(self, node, prefix):
        self.node = node
        self.paths = {k: prefix + '/' + path for k, (path, _) in SERVICES.items()}
        self.clients = {k: node.create_client(cls, self.paths[k]) for k, (_, cls) in SERVICES.items()}
        self.busy = Lock()
        self.guard = Lock()
        self.tickets = deque(maxlen=24)
        self.stops = 0
        self.uncertain = False
        self.raised = None  # completed HOME lift target; HOME again continues with stage 2
        self.reset()

    def invalidate(self):
        self.tickets.clear()
        self.session = None
        self.paused = False
        self.speed = None
        self.lift = None
        self.last_status = 0.
        self.home_error = None
        self.target = None
        self.line = None  # typed TCP target: (posx goal, start distance)
        self.task = None
        self.gap_since = 0.
        self.jog = None  # the jog watchdog sees this change and sends speed 0
        self.generation = object()

    def reset(self):
        with self.guard:
            self.invalidate()

    def begin_stop(self):
        with self.guard:
            self.stops += 1
            self.invalidate()

    def end_stop(self):
        with self.guard:
            self.stops -= 1
            self.invalidate()

    def status(self, data, session):
        values = data['telemetry']['values']
        joints = data['joints']
        linked = (session and data['ready'] and data['pcAuthority'] is True and joints
                  and not data['disconnected'] and not data['restarted'])
        known = values.get('state') in (1, 2) and values.get('mode') in (0, 1)
        missing = values.get('state') is None or values.get('mode') is None
        now = monotonic()
        with self.guard:
            if linked and missing and self.session == session[0]:
                self.gap_since = self.gap_since or now
                if now - self.gap_since < STATE_GAP_SECONDS:
                    self.last_status = now
                    return dict(speed=self.speed, paused=self.paused, homeLiftMm=LIFT_MM, homeMode=home_mode(), homeError=self.home_error,
                                lifting=self.lift is not None, target=self.target, reason='운전 상태 수신 대기')
            valid = linked and known
            if not valid or session[0] != self.session:
                if session and session[0] != self.session:
                    self.raised = None
                self.invalidate()
                self.session = session[0] if valid else None
            if not valid:
                return {'reason': '실기 연결 · 제어권 · 운전 상태 확인 필요'}
            self.gap_since = 0.
            self.last_status = now
            info = dict(speed=self.speed, paused=self.paused, homeLiftMm=LIFT_MM, homeMode=home_mode(),
                        homeError=self.home_error, lifting=self.lift is not None, homeSpeed=HOME_SPEED,
                        jogSpeed=JOG_SPEED, jog=(self.jog.axis + 1) * self.jog.sign if self.jog else None)
            if self.target:
                remaining = max(abs(a-b) for a, b in zip(joints, self.target))
                if values['state'] == 1 and remaining < 0.1 and not self.paused:
                    self.target = None
                else:
                    info['progress'] = max(0, min(99, int(100 * (1 - remaining/self.distance))))
            if self.lift:
                tcp = values.get('tcp')
                info['progress'] = max(0, min(49, int(50 * (1 - dist(
                    tcp[:3], self.lift.xyz) / self.lift.mm)))) if tcp else 0
            elif self.line:
                tcp = values.get('tcp')
                if tcp:
                    remaining = tcp_gap(tcp, self.line[0])
                    if values['state'] == 1 and remaining < 0.5 and not self.paused:
                        self.line = None
                    else:
                        info['progress'] = max(0, min(99, int(100 * (1 - remaining / self.line[1]))))
            elif HOME_LIFT and self.task == 'HOME 2/2 · 관절 복귀' and self.target:
                info['progress'] = 50 + info['progress'] // 2
            if self.task:
                info['task'] = self.task
                if self.target is None and not self.lift and not self.line:
                    info['progress'] = 100
            info['target'] = self.target
            if self.lift:
                info['task'] = f'HOME 1/2 · TCP 상승 {self.lift.mm:.0f}mm'
            if self.uncertain:
                return dict(info, reason='명령 응답 미확인 · 현장 점검 필요')
            if self.stops or self.busy.locked() or self.node.stop_lock.locked():
                return dict(info, reason='명령 처리 중')
            token = uuid4().hex
            self.tickets.append((token, monotonic(), values['mode'], values['state'], tuple(joints)))
            return dict(info, token=token)

    def execute(self, body):
        action, value = body.get('action'), body.get('value')
        if action == 'jog_keep':
            with self.guard:
                jog = self.jog
                if not jog or value != (jog.axis + 1) * jog.sign:
                    return 'stale'
                jog.seen = monotonic()
                return 'jogging'
        if action == 'jog_stop':
            # Never blocked: no token, no busy lock. The watchdog sends the controller stop.
            with self.guard:
                self.jog = None
            return self.stop_jog()
        if not self.busy.acquire(False):
            return 'busy'
        try:
            if action == 'recover':
                return self.recover(value)
            return self.dispatch(body)
        finally:
            self.busy.release()

    def recover(self, value):
        """안전 복구 / 서보 ON. No command token: those are only issued in STANDBY. The value must match the
        state received now, so a stale press does nothing."""
        node = self.node
        session = node.verified
        if (not session or node.pc_authority(session) is not True or node.disconnected.is_set()
                or node.stop_lock.locked() or self.stops):
            return 'blocked'
        state = node.telemetry.snapshot(session)['values'].get('state')
        if type(value) is not int or value not in RECOVERY.values() or RECOVERY.get(state) != value:
            return 'stale'
        if not self.available('control'):
            return 'unavailable'
        reply = node.call(self.clients['control'], srv.SetRobotControl.Request(robot_control=value), timeout=2.)
        self.reset()  # any old ticket or HOME stage is void after a safety stop
        if reply is None:
            return 'unconfirmed'
        if reply.success:
            # The operator unlocked the arm on purpose: motion from here on is expected, so end the
            # post-stop watch. Otherwise the next legitimate move would latch "재이동 감지" and block
            # STOP/START/speed until another E-STOP (found in the 2026-12-16 emulator run).
            with node.result_lock:
                node.watch = None
                node.restarted = None
        return 'recovered' if reply.success else 'rejected'

    def stop_jog(self):
        """Jog speed 0 on every axis the controller could be jogging (only one runs at a time)."""
        ok = True
        for axis in range(JOG_AXES):
            reply = self.node.call(self.clients['jog'], srv.Jog.Request(jog_axis=axis, move_reference=0, speed=0.))
            ok = ok and bool(reply and reply.success)
        return 'jog_stopped' if ok else 'unconfirmed'

    def watch_jog(self, jog):
        wait = Event()
        while True:
            wait.wait(.05)
            now = monotonic()
            joints = self.node.sample[1] if self.node.sample else None
            with self.guard:
                reason = ('released' if self.jog is not jog else
                          'keepalive' if now - jog.seen > JOG_KEEPALIVE else
                          'time' if now - jog.start > JOG_MAX_SECONDS else
                          'limit' if not joints or near_limit(jog, joints) else None)
                if reason and self.jog is jog:
                    self.jog = None
                    if reason != 'released':
                        self.home_error = {'keepalive': '조그 정지 · HMI 신호 끊김',
                                           'time': f'조그 정지 · 연속 {JOG_MAX_SECONDS:.0f}초 제한',
                                           'limit': '조그 정지 · 관절 범위 근처'}[reason]
            if reason:
                if reason != 'released':
                    self.node.get_logger().warning(f'jog axis {jog.axis + 1} stopped: {reason}')
                self.stop_jog()
                return

    def available(self, key):
        path = self.paths[key]
        providers = dict(self.node.get_service_names_and_types_by_node('dsr_controller2', '/dsr01'))
        return self.clients[key].service_is_ready() and self.node.count_services(path) == 1 and path in providers

    def read_tcp(self):
        reply = self.node.call(self.clients['tcp'], srv.GetCurrentPosx.Request(ref=0))
        return decode('tcp', reply) if reply else None

    def confirm_resume(self, generation):
        node = self.node
        deadline = monotonic() + RESUME_CHECK_SECONDS
        interval = Event()
        while (remaining := deadline - monotonic()) > 0:
            with self.guard:
                if (generation != self.generation or self.stops
                        or node.stop_lock.locked() or node.disconnected.is_set()
                        or node.pc_authority(node.verified) is not True):
                    break
            motion = node.call(node.motion, srv.CheckMotion.Request(), timeout=min(.5, remaining))
            if motion and motion.success and motion.status == MOTION_BUSY:
                with self.guard:
                    if (generation == self.generation and not self.stops
                            and not node.stop_lock.locked() and not node.disconnected.is_set()
                            and node.pc_authority(node.verified) is True):
                        return 'resumed'
                break
            interval.wait(min(.2, max(0., deadline - monotonic())))
        with self.guard:
            if generation == self.generation and self.lift:
                self.lift = None
                self.home_error = 'HOME 2단계 취소 · 재개 후 이동 미확인'
        return 'resume_unconfirmed'

    def watch_lift(self, lift):
        # Never start a movement from status reads. Only this lift's worker may continue.
        wait = Event()
        try:
            while not wait.wait(.2):
                with self.guard:
                    if self.lift is not lift:
                        return
                result = self.advance_lift(lift)
                if result != 'waiting':
                    break
        except Exception as error:
            self.node.get_logger().error(str(error))
            result = 'unconfirmed'
        with self.guard:
            if self.lift is lift:
                self.lift = None
                self.tickets.clear()
                self.home_error = ('HOME 2단계 응답 미확인 · 현장 상태 확인 필요' if result == 'unconfirmed'
                                   else f'HOME 2단계 미진행 · 상승 및 정지 상태 확인 필요 ({result})')
        self.node.get_logger().info(f'HOME second stage: {result}')

    def advance_lift(self, lift):
        if not self.busy.acquire(False):
            return 'waiting'
        try:
            now = monotonic()
            node = self.node
            session, sample = node.verified, node.sample
            values = node.telemetry.snapshot(session)['values']
            tcp = values.get('tcp')
            with self.guard:
                if (self.lift is not lift or now >= lift.deadline or self.uncertain
                        or now - self.last_status > 2
                        or not session or session[0] != self.session or not sample
                        or sample[2] != self.session or now - sample[0] >= .5
                        or node.pc_authority(session) is not True or node.disconnected.is_set()
                        or node.stop_lock.locked() or node.restarted
                        or values.get('mode') not in (1, None) or values.get('state') not in (1, 2, None)):
                    return 'stale'
                if not tcp or values.get('mode') is None or values.get('state') is None:
                    return 'waiting'  # short telemetry gap; the deadline still applies
                if dist(tcp[:2], lift.xyz[:2]) > 1. or not -1. <= lift.xyz[2] - tcp[2] <= LIFT_MM + 1.:
                    return 'off_path'
                if self.paused or not self.speed:
                    lift.idle_since = 0.
                    return 'waiting'
            # Robot state stays STANDBY during ROS motion commands, so watch the motion
            # status and the TCP itself rather than waiting for state 2.
            motion = node.call(node.motion, srv.CheckMotion.Request())
            busy = not motion or not motion.success or motion.status != MOTION_IDLE
            with self.guard:
                if self.lift is not lift:
                    return 'stale'
                travelled = lift.start and dist(tcp[:3], lift.start) > 1.
                if values['state'] == 2 or busy or travelled:
                    lift.moving = True
                if not lift.last or dist(tcp[:3], lift.last) > .2:
                    lift.last = tuple(tcp[:3])
                    lift.idle_since = 0.
                if values['state'] == 2 or busy:
                    lift.idle_since = 0.
                    return 'waiting'
                if lift.moving and dist(tcp[:3], lift.xyz) <= 1.:
                    self.raised = lift.xyz
                    token = uuid4().hex
                    self.tickets.append((token, now, 1, 1, tuple(sample[1])))
                else:
                    if not lift.idle_since:
                        lift.idle_since = now
                    if now - lift.idle_since > 3:
                        return 'incomplete' if lift.moving else 'not_started'
                    return 'waiting'
            return self.dispatch(dict(token=token), continuation=lift)
        finally:
            self.busy.release()

    def dispatch(self, body, continuation=None):
        node = self.node
        action, value = body.get('action'), body.get('value')
        with self.guard:
            ticket = next((t for t in self.tickets if t[0] == body.get('token')), None)
            if not ticket or self.uncertain or self.stops:
                return 'stale'
            self.tickets.clear()
            if continuation is not None and continuation is not self.lift:
                return 'stale'
            if self.lift and not continuation and action not in ('pause', 'resume', 'speed'):
                return 'blocked'
            _, stamp, mode, state, joints = ticket
            generation, paused, speed, target = self.generation, self.paused, self.speed, self.target
            lifting, raised, jogging = self.lift is not None, self.raised, self.jog is not None
            target = target or self.line  # a typed TCP move in progress blocks new moves like a joint target
        goal = None
        line_goal = goto_label = None
        rehome = False
        if continuation:
            if not speed or paused or state != 1 or mode != 1 or target:
                return 'blocked'
            goal = list(HOME)
            key = 'move'
            req = srv.MoveJoint.Request(pos=goal, vel=5., acc=5., sync_type=1, mode=0)
        elif action == 'speed' and type(value) is int and 0 <= value <= 100:
            if value and mode == 0:
                # Manual mode: the controller rejects ChangeOperationSpeed, so the value sets the jog speed.
                key, req = 'jogspeed', None
            elif value:
                key, req = 'speed', srv.ChangeOperationSpeed.Request(speed=value)
            elif not paused and (state == 2 or target or lifting):
                key, req = 'pause', srv.MovePause.Request()
            else:
                key, req = 'hold', None
        elif action == 'pause' and state in (1, 2) and not paused:  # CheckMotion BUSY decides below
            key, req = 'pause', srv.MovePause.Request()
        # RESTART continues the paused motion at its own speed, so no HMI speed approval is needed.
        # Only an explicit 0% (operator hold) blocks it.
        elif action == 'resume' and paused and speed != 0:
            key, req = 'resume', srv.MoveResume.Request()
        elif state == 1 and not paused and not target and not jogging:
            if action == 'grip':
                # RG2 width/force: robot stopped (manual or auto). Modbus to the Compute Box, not ROS.
                rg2 = getattr(node, 'rg2', None)
                if (not isinstance(value, list) or len(value) != 2
                        or not all(type(v) in (int, float) and isfinite(v) for v in value)):
                    return 'blocked'
                if not rg2 or not rg2.snapshot():
                    return 'unavailable'
                if not rg2.valid(float(value[0]), float(value[1])):
                    return 'limit'
                key, req = 'grip', None
            elif action == 'goto' and mode == 1:
                goto = goto_request(value, joints, node.telemetry.snapshot(node.verified)['values'].get('tcp'))
                if isinstance(goto, str):
                    return goto
                key, req, goal, line_goal, goto_label = goto
            elif action in ('auto', 'manual'):
                key, req = 'mode', srv.SetRobotMode.Request(robot_mode=int(action == 'auto'))
            elif mode == 0 and action == 'jog' and type(value) is int and 1 <= abs(value) <= JOG_AXES:
                axis, sign = abs(value) - 1, 1 if value > 0 else -1
                if axis < 6 and sign * joints[axis] >= LIMITS[axis] - JOG_LIMIT_MARGIN:
                    return 'limit'
                key = 'jog'
                req = srv.Jog.Request(jog_axis=axis, move_reference=0, speed=sign * float(speed or JOG_SPEED))
            elif mode == 1 and action == 'home_lift' and (raised or not HOME_LIFT):
                # Direct HOME, or the lift already finished here: run only the joint return.
                key, goal, rehome = 'move', list(HOME), True
                req = srv.MoveJoint.Request(pos=goal, vel=5., acc=5., sync_type=1, mode=0)
            elif mode == 1 and action == 'home_lift':
                # The controller rejects the whole MoveLine if its end pose is unreachable (1206).
                lift_mm = reachable_lift(joints)
                if lift_mm < MIN_LIFT_MM:
                    key, goal, rehome = 'move', list(HOME), True
                    req = srv.MoveJoint.Request(pos=goal, vel=5., acc=5., sync_type=1, mode=0)
                else:
                    key = 'lift'
                    req = srv.MoveLine.Request(pos=[0., 0., lift_mm, 0., 0., 0.], ref=0, mode=1,
                                               vel=[LIFT_RATE, 5.], acc=[20., 5.], sync_type=1)
            elif mode == 1 and speed and action == 'step' and type(value) is int and 1 <= abs(value) <= 6:
                goal = list(joints)
                goal[abs(value)-1] += 1. if value > 0 else -1.
                if any(abs(angle) > limit for angle,limit in zip(goal,LIMITS)):
                    return 'limit'
                key = 'move'
                req = srv.MoveJoint.Request(pos=goal, vel=5., acc=5., sync_type=1, mode=0)
            else:
                return 'blocked'
        else:
            return 'blocked'

        if req is not None and not self.available(key):
            return 'unavailable'
        if key == 'lift' or continuation or rehome:
            if not self.available('tcp') or not self.available('move'):
                return 'unavailable'
            tcp = self.read_tcp()
            if not tcp or (continuation and dist(tcp[:3], continuation.xyz) > 1.):
                return 'blocked'
            if rehome and raised and dist(tcp[:3], raised) > 1.:
                with self.guard:
                    if self.raised == raised:
                        self.raised = None
                        self.home_error = 'HOME 상승 위치에서 벗어남 · 다시 누르면 상승부터 진행'
                return 'blocked'
        if key in ('move', 'mode', 'lift', 'pause', 'jog', 'grip', 'line'):
            motion = node.call(node.motion, srv.CheckMotion.Request())
            if not motion or not motion.success:
                return 'motion_unavailable' if key == 'pause' else 'blocked'
            expected = MOTION_BUSY if key == 'pause' else MOTION_IDLE
            if motion.status != expected:
                return 'motion_not_busy' if key == 'pause' else 'blocked'
        if action == 'home_lift' and speed != HOME_SPEED:
            reply = node.call(self.clients['speed'], srv.ChangeOperationSpeed.Request(speed=HOME_SPEED))
            if not reply or not reply.success:
                return 'rejected'
            with self.guard:
                if generation != self.generation:
                    return 'stale'
                self.speed = speed = HOME_SPEED
        if not node.ready():
            return 'stale'
        with self.guard:
            session, sample = node.verified, node.sample
            if (generation != self.generation or not session or self.session != session[0]
                    or node.pc_authority(session) is not True or node.disconnected.is_set()
                    or not sample or sample[2] != self.session or monotonic()-sample[0] >= .5
                    or monotonic()-stamp > 1.5 or node.stop_lock.locked() or node.restarted):
                return 'stale'
            current = node.telemetry.snapshot(session)['values']
            if current.get('mode') != mode or current.get('state') != state:
                return 'stale'
            if continuation and (self.lift is not continuation or monotonic() >= continuation.deadline
                                 or monotonic() - self.last_status > 2):
                return 'stale'
            if key == 'lift' or continuation or rehome:
                live_tcp = current.get('tcp')
                if not live_tcp or dist(live_tcp[:3], tcp[:3]) > 1. or not all(map(isfinite, sample[1])):
                    return 'stale'
            if key in ('move','mode','lift','jog','grip','line') and any(abs(a-b) > .1 for a,b in zip(joints,sample[1])):
                return 'stale'
            if key == 'jogspeed':
                self.speed = value
                return 'accepted'
            if key == 'hold':
                self.speed = 0
                if self.lift and not paused:
                    self.lift = None
                    self.home_error = 'HOME 2단계 취소 · 속도 0%'
                return 'held'
            if key != 'grip':
                # Only enqueue under the guard. Never wait for a reply in the stop path.
                try:
                    future = self.clients[key].call_async(req)
                except Exception:
                    self.uncertain = True
                    raise
        if key == 'grip':
            try:  # outside the guard so a stop is never held up by the Modbus write
                sent = node.rg2.grip(float(value[0]), float(value[1]))
            except OSError:
                return 'unconfirmed'
            return 'gripping' if sent else 'limit'
        done = Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(1.5):
            self.clients[key].remove_pending_request(future)
        with self.guard:
            if not future.done() or future.cancelled() or future.exception():
                self.uncertain = True
                return 'unconfirmed'
            if not future.result().success:
                return 'rejected'
            if generation != self.generation:
                return 'unconfirmed'
            if action == 'speed':
                self.speed = value
            if key in ('pause', 'resume'):
                self.paused = key == 'pause'
            if key == 'jog':
                self.home_error = None
                self.jog = Jog(axis, sign, monotonic(), monotonic(), tuple(joints))
                Thread(target=self.watch_jog, args=(self.jog,), daemon=True).start()
                return 'jogging'
            if key == 'lift':
                self.home_error = self.task = None
                self.raised = None
                self.lift = Lift((tcp[0], tcp[1], tcp[2] + lift_mm),
                                 monotonic() + 15 + 2 * lift_mm / LIFT_RATE * 100 / speed, tuple(tcp[:3]), mm=lift_mm)
                Thread(target=self.watch_lift, args=(self.lift,), daemon=True).start()
            if goal:
                self.lift = None
                self.target = goal
                self.home_error = None
                self.task = (('HOME 2/2 · 관절 복귀' if HOME_LIFT else 'HOME · 관절 복귀') if continuation or rehome
                             else goto_label or f'J{abs(value)} {"+" if value > 0 else "−"}1°')
                if continuation or rehome:
                    self.raised = None
                self.distance = max(.1, max(abs(a-b) for a,b in zip(joints,goal)))
            if key == 'line':
                tcp_now = current.get('tcp') or line_goal
                self.lift = self.target = None
                self.home_error = None
                self.task = goto_label
                self.line = (line_goal, max(.5, tcp_gap(line_goal[:], tcp_now)))
            if goal or key in ('lift', 'line'):
                # A new, explicitly confirmed HMI move supersedes the old standstill watch.
                # Never clear an already observed restart or a newer stop.
                with node.result_lock:
                    if not node.restarted:
                        node.watch = None
            if key == 'mode':
                self.invalidate()
        if key == 'resume':
            return self.confirm_resume(generation)
        return 'accepted'
