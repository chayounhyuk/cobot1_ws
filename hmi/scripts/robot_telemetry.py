"""Bounded read-only ROS sampling. No motion or safety commands."""
from collections import deque
from datetime import datetime, timezone
from math import isfinite
from threading import Lock
from time import monotonic

from dsr_msgs2 import srv
from dsr_msgs2.msg import RobotError
from std_msgs.msg import String


# All task requests default to ref=0 (base). Responses are stored in driver units.
FIELDS = {
    'state': ('system/get_robot_state', srv.GetRobotState, 'robot_state', 0.5),
    'mode': ('system/get_robot_mode', srv.GetRobotMode, 'robot_mode', 1.0),
    'speedMode': ('system/get_robot_speed_mode', srv.GetRobotSpeedMode, 'speed_mode', 1.0),
    'tcp': ('aux_control/get_current_posx', srv.GetCurrentPosx, 'task_pos_info', 0.25),
    'velocity': ('aux_control/get_current_velx', srv.GetCurrentVelx, 'vel', 0.25),
    'wrench': ('aux_control/get_tool_force', srv.GetToolForce, 'tool_force', 0.25),
    'torque': ('aux_control/get_joint_torque', srv.GetJointTorque, 'jts', 0.5),
    'external': ('aux_control/get_external_torque', srv.GetExternalTorque, 'ext_torque', 0.5),
    # Which TCP / tool the controller uses now: the team's code switches them per tool (brush, skewer),
    # and every TCP coordinate above is in that TCP. '' means none set.
    'tcpName': ('tcp/get_current_tcp', srv.GetCurrentTcp, 'info', 1.0),
    'toolName': ('tool/get_current_tool', srv.GetCurrentTool, 'info', 2.0),
}
STEP_TOPIC = '/kitchen/step'  # std_msgs/String from the integrated process code: the current process step
STEP_FRESH = 600.  # s; an old step message is not shown as the current one


def decode(name, reply):
    if not reply.success:
        return None
    value = getattr(reply, FIELDS[name][2])
    if name in ('state', 'mode', 'speedMode'):
        return int(value)
    if name in ('tcpName', 'toolName'):
        return str(value).strip()[:64]
    if name == 'tcp':
        if not value:
            return None
        value = value[0].data[:6]
    return list(value) if len(value) == 6 and all(map(isfinite, value)) else None


class Telemetry:
    def __init__(self, node, prefix):
        self.node = node
        self.clients = {key: node.create_client(service, prefix + '/' + path)
                        for key, (path, service, _, _) in FIELDS.items()}
        self.pending = {}
        self.next_query = {}
        self.values = {}
        self.errors = deque(maxlen=20)
        self.lock = Lock()
        self.identity = None
        node.create_subscription(RobotError, '/dsr01/error', self.error, 20)
        self.step = None
        node.create_subscription(String, STEP_TOPIC, self.on_step, 10)
        node.create_timer(0.05, self.tick)

    def error(self, msg):
        if not self.node.verified or self.node.disconnected.is_set():
            return
        entry = dict(time=datetime.now(timezone.utc).isoformat(), level=msg.level,
                     group=msg.group, code=msg.code,
                     text=' '.join(filter(None, [msg.msg1, msg.msg2, msg.msg3]))[:512])
        with self.lock:
            self.errors.append(entry)
        self.node.get_logger().info(f'RobotError {entry}')

    def on_step(self, msg):
        with self.lock:
            self.step = (monotonic(), msg.data.strip()[:80])

    def tick(self):
        now = monotonic()
        session = self.node.verified
        current = session[0] if session and now - session[1] < 2 and not self.node.disconnected.is_set() else None
        if current != self.identity:
            for name, (future, _) in self.pending.items():
                self.clients[name].remove_pending_request(future)
            self.pending.clear()
            with self.lock:
                self.values.clear()
                self.identity = current
        if not current:
            return
        for name, client in self.clients.items():
            _, service, _, period = FIELDS[name]
            if name in self.pending:
                future, sent = self.pending[name]
                if not future.done() and now - sent < 0.6:
                    continue
                del self.pending[name]
                value = None
                if not future.done():
                    client.remove_pending_request(future)
                elif now - sent < 0.6 and not future.cancelled() and not future.exception():
                    value = decode(name, future.result())
                if value is not None:
                    # A late or failed reply keeps the last good value until snapshot() ages it out
                    # (period + 0.65 s), instead of blanking state/mode for one slow answer.
                    with self.lock:
                        self.values[name] = (sent, value)
            if now >= self.next_query.get(name, 0) and client.service_is_ready():
                self.next_query[name] = now + period
                try:
                    self.pending[name] = (client.call_async(service.Request()), now)
                except RuntimeError as exc:
                    with self.lock:
                        self.values.pop(name, None)
                    self.node.get_logger().warning(f'{name} query failed: {exc}', throttle_duration_sec=5)

    def snapshot(self, session):
        now = monotonic()
        with self.lock:
            data = {}
            if session and self.identity == session[0] and now - session[1] < 2:
                for name, (sent, value) in self.values.items():
                    if value is not None and now - sent < FIELDS[name][3] + 0.65:
                        data[name] = value
            if self.step and now - self.step[0] < STEP_FRESH:
                data['processStep'] = self.step[1]  # not tied to the robot session: it comes from the process code
            return dict(values=data, errors=list(self.errors))
