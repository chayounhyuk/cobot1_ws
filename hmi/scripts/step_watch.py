"""Which team process step is running, seen from this PC on the ROS graph only (read-only, no robot commands).

Each step of the team's scenario (cobot1_ws main fa31459) is a separate program with its own ROS node, so a
node appearing means that step started and disappearing means it ended. Reports go to the order server
(POST /api/kitchen {action: robot, event: {order: '', step, event}}): the cooking kiosk order takes them,
else the server opens a manual run row (M-001) so a run started by hand still shows in the Gantt chart.
Works without any change on the robot PC. It cannot see why a step stopped: a step that ends with no next
step within NEXT_WAIT is reported as failed with that reason.
"""
import json
import os
import urllib.error
import urllib.request
from time import monotonic

API = os.environ.get('KITCHEN_API', 'http://127.0.0.1:5189/api/kitchen')  # override only for tests
# node name (any namespace) -> scenario step; gas_knob is gas_on before the cooking steps, gas_off after
STEP_NODES = {
    'gas_knob': 'gas', 'brush_oil_real': 'brush', 'takoyaki_pick_and_place': 'step2',
    'skewer_pick': 'step3', 'roll_horizontal': 'step3', 'step4_pack_to_box': 'step4', 'step5_real_trial': 'sauce',
}
COOKING = ('brush', 'step2', 'step3', 'step4', 'sauce')
GONE_POLLS = 2      # missing this many polls in a row = really gone (discovery can drop a node for a moment)
NEXT_WAIT = 60.     # s after a step ends with no next step: the run stopped (failure or stopped by hand)
RUN_GAP = 600.      # s of nothing: the next gas_knob starts a new run (gas_on)


def post_event(event, url=API):
    body = json.dumps({'action': 'robot', 'event': event}).encode()
    request = urllib.request.Request(url, body, {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(request, timeout=2) as reply:
            reply.read()
    except urllib.error.HTTPError as error:
        raise RuntimeError(json.load(error).get('error', error.reason)) from None


class StepWatch:
    def __init__(self, names, post=post_event, clock=monotonic, log=print):
        """names() -> iterable of node names now on the graph."""
        self.names, self.post, self.clock, self.log = names, post, clock, log
        self.current = None      # scenario step running now
        self.missing = 0
        self.ended = None        # (step, time) that ended and waits for the next one
        self.seen = []           # steps of this run
        self.last = None         # time anything was seen
        self.outbox = []         # reports not delivered yet (server restarting)

    def poll(self):
        now = self.clock()
        present = [STEP_NODES[n] for n in self.names() if n in STEP_NODES]
        step = present[0] if present else None
        if step == 'gas':
            step = self.current if self.current in ('gas_on', 'gas_off') else self.gas_step(now)
        if step:
            self.last, self.missing = now, 0
            if step != self.current:
                self.begin(step, now)
        elif self.current:
            self.missing += 1
            if self.missing >= GONE_POLLS:
                self.end(now)
        elif self.ended and now - self.ended[1] > NEXT_WAIT:
            step, _ = self.ended
            self.ended, self.seen = None, []
            self.send(step, 'fail', f'다음 단계가 {NEXT_WAIT:.0f}초 안에 시작 안 됨 (실패 또는 직접 종료 추정)')
        self.flush()

    def gas_step(self, now):
        fresh = self.last is not None and now - self.last < RUN_GAP
        return 'gas_off' if fresh and any(s in COOKING for s in self.seen) else 'gas_on'

    def begin(self, step, now):
        if not self.current and self.ended and self.ended[0] == step:  # step3: skewer_pick then roll_horizontal
            self.current, self.ended = step, None
            return
        if self.current:  # one step straight into the next (no gap seen)
            self.send(self.current, 'done')
        elif self.ended:
            self.send(self.ended[0], 'done')
        if step == 'gas_on':
            self.seen = []
        self.current, self.ended = step, None
        self.seen.append(step)
        self.send(step, 'start')

    def end(self, now):
        step, self.current, self.missing = self.current, None, 0
        if step == 'gas_off':  # last step of the scenario
            self.seen = []
            self.send(step, 'done')
        else:
            self.ended = (step, now)

    def send(self, step, event, reason=''):
        data = {'order': '', 'step': step, 'event': event}
        if reason:
            data['reason'] = reason
        self.log(f'공정 감지 · {step} {event}' + (f' · {reason}' if reason else ''))
        self.outbox.append(data)

    def flush(self):
        while self.outbox:
            try:
                self.post(self.outbox[0])
            except RuntimeError as error:  # the server answered and refused it: drop
                self.log(f'공정 감지 보고 거절 · {error}')
            except Exception as error:  # server down / restarting: keep and retry next poll
                self.log(f'공정 감지 보고 실패 · 다음에 다시 · {error}')
                return
            self.outbox.pop(0)


def attach(node, period=1.0):
    """Start watching from a ROS node (the stop bridge). Returns the StepWatch."""
    watch = StepWatch(lambda: [name for name, _ in node.get_node_names_and_namespaces()],
                      log=node.get_logger().info)
    node.create_timer(period, watch.poll)
    return watch
