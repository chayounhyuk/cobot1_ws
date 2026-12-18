"""Grip-failure popups between the team step code and the PyQt HMI (2026-12-17).

The step code (robot_common/grip_guard.py) publishes /kitchen/grip_alarm (std_msgs/String JSON:
id, step, what, text) every second while it waits, and polls /kitchen/grip_answer (std_srvs/Trigger).
The bridge keeps the alarm, shows it in GET /status as `gripAlarm`, takes the operator's answer from
POST /grip-answer {id, answer: retry|abort} and hands it to the step code on its next poll.
"""
import json
import threading
from time import monotonic

STALE_S = 5.0    # the step code re-sends every second; silence means it died or got its answer
ANSWER_KEEP_S = 60.0


class GripAlarms:
    def __init__(self, clock=monotonic, report=None):
        self.clock = clock
        self.report = report      # report(alarm) once per new alarm, e.g. a Gantt log line
        self.lock = threading.Lock()
        self.alarm = None         # dict + 'seen' (last publish time)
        self.answered = None      # (id, answer, time): repeated to every poll for ANSWER_KEEP_S (a reply can get lost)

    def receive(self, text):
        try:
            data = json.loads(text)
        except ValueError:
            return
        if not isinstance(data, dict) or not isinstance(data.get('id'), str):
            return
        alarm = {key: str(data.get(key, ''))[:200] for key in ('id', 'step', 'what', 'text')}
        with self.lock:
            if self.answered and self.answered[0] == data['id']:   # answered; the step code has not read it yet
                return
            new = not self.alarm or self.alarm['id'] != alarm['id']
            self.alarm = dict(alarm, seen=self.clock())
        if new and self.report:
            self.report(alarm)

    def current(self):
        with self.lock:
            if self.alarm and self.clock() - self.alarm['seen'] > STALE_S:
                self.alarm = None
            return {key: value for key, value in self.alarm.items() if key != 'seen'} if self.alarm else None

    def answer(self, alarm_id, answer):
        if answer not in ('retry', 'abort'):
            return 'invalid'
        with self.lock:
            if not self.alarm or self.alarm['id'] != alarm_id:
                return 'gone'
            self.answered = (alarm_id, answer, self.clock())
            self.alarm = None
        return 'sent'

    def poll(self):
        """For the step code: the last answer (it checks the id)."""
        with self.lock:
            if not self.answered or self.clock() - self.answered[2] > ANSWER_KEEP_S:
                return json.dumps({'id': '', 'answer': ''})
            return json.dumps({'id': self.answered[0], 'answer': self.answered[1]})


def attach(node, report=None):
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    alarms = GripAlarms(report=report)
    node.create_subscription(String, '/kitchen/grip_alarm', lambda msg: alarms.receive(msg.data), 10)

    def answer(request, response):
        response.success = True
        response.message = alarms.poll()
        return response

    node.create_service(Trigger, '/kitchen/grip_answer', answer)
    return alarms
