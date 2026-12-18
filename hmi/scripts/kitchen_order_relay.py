#!/usr/bin/env python3
"""Runs on the HMI PC. Reads new kiosk orders from the local order API (127.0.0.1:5189, never exposed)
and publishes them on ROS /kitchen/order for kitchen_order_runner.py on the robot PC.

Message (std_msgs/String, JSON): {"id": "A-012", "balls": 3}
Only orders accepted after this program starts are sent; each id once.
Status from the runner arrives on /kitchen/order_status and is printed.

Process progress from the robot program goes back into the order DB, so the kiosk and the Gantt chart
follow the robot (server started with KITCHEN_PROGRESS=robot; otherwise the reports are only logged):
  /kitchen/progress (std_msgs/String): {"order": "A-012", "step": "step2", "event": "start|done|fail", "reason": "..."}
                                        or plain text "A-012 step2 start"
  /kitchen/order_status from kitchen_order_runner: 로딩 시작 / 로딩 완료 / 실패 → step2 start / done / fail
Step names are mapped to the screen's steps by mock/robot-steps.json.
"""
import json
import os
import sys
import urllib.error
import urllib.request

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

API = os.environ.get('KITCHEN_API', 'http://127.0.0.1:5189/api/kitchen')  # override only for tests
MAX_BALLS = 4
# Late joiners still get recent orders; the runner drops ids it already handled.
QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def balls(order):
    """Takoyaki balls in an order, or None when it is not a plain 1~4 ball order."""
    total = sum(line.get('qty', 0) for line in order.get('lines', []) if line.get('menu') == 'tako')
    return total if 1 <= total <= MAX_BALLS else None


def fetch_orders(url=API):
    with urllib.request.urlopen(url, timeout=2) as reply:
        return json.load(reply)['snapshot']['orders']


PROGRESS_TOPIC = '/kitchen/progress'
EVENTS = ('start', 'done', 'fail')
RUNNER_STATUS = {'로딩 시작': 'start', '로딩 완료': 'done'}


def parse_progress(text):
    """JSON {"order","step","event","reason"} or text "A-012 step2 start [reason]" → dict, or None."""
    try:
        data = json.loads(text)
    except ValueError:
        parts = text.split(maxsplit=3)
        data = dict(zip(('order', 'step', 'event', 'reason'), parts)) if len(parts) >= 3 else None
    if not isinstance(data, dict) or data.get('event') not in EVENTS or not data.get('order') or not data.get('step'):
        return None
    event = {key: str(data[key]) for key in ('order', 'step', 'event')}
    if data.get('reason'):
        event['reason'] = str(data['reason'])[:200]
    return event


def from_runner_status(text):
    """kitchen_order_runner: "A-012 · 3알 · 로딩 시작" / "… · 로딩 완료" / "… · 실패 · 이유" → step2 event."""
    parts = [part.strip() for part in text.split('·')]
    if len(parts) < 3:
        return None
    if parts[2] in RUNNER_STATUS:
        return {'order': parts[0], 'step': 'step2', 'event': RUNNER_STATUS[parts[2]]}
    if parts[2] == '실패':
        return {'order': parts[0], 'step': 'step2', 'event': 'fail', 'reason': ' · '.join(parts[3:])[:200]}
    return None


def post_event(event, url=API):
    body = json.dumps({'action': 'robot', 'event': event}).encode()
    request = urllib.request.Request(url, body, {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(request, timeout=2) as reply:
            reply.read()
    except urllib.error.HTTPError as error:
        raise RuntimeError(json.load(error).get('error', error.reason)) from None


class Relay:
    def __init__(self, node, fetch=fetch_orders, post=post_event):
        self.node, self.fetch, self.post = node, fetch, post
        self.reported = set()  # (order, step, event) already posted: TRANSIENT_LOCAL replays them
        self.pub = node.create_publisher(String, '/kitchen/order', QOS)
        node.create_subscription(String, '/kitchen/order_status', self.status, QOS)
        node.create_subscription(String, PROGRESS_TOPIC, self.progress, QOS)
        self.seen = None  # order ids present at start: not sent
        self.failing = False
        node.create_timer(1.0, self.poll)

    def poll(self):
        try:
            orders = self.fetch()
        except Exception as error:  # server restarting etc.; keep trying
            if not self.failing:
                self.node.get_logger().warn(f'주문 서버 읽기 실패 · {error}')
            self.failing = True
            return
        self.failing = False
        if self.seen is None:
            self.seen = {o['id'] for o in orders}
            self.node.get_logger().info(f'기존 주문 {len(self.seen)}건은 보내지 않음 · 새 주문 대기')
            return
        for order in orders:
            if order['id'] in self.seen:
                continue
            self.seen.add(order['id'])
            n = balls(order)
            if n is None:
                self.node.get_logger().warn(f"{order['id']} · 타코야키 1~{MAX_BALLS}알 주문이 아니라 보내지 않음")
                continue
            self.pub.publish(String(data=json.dumps({'id': order['id'], 'balls': n})))
            self.node.get_logger().info(f"{order['id']} · {n}알 → /kitchen/order 전송")

    def status(self, msg):
        self.node.get_logger().info('로봇 PC · ' + msg.data)
        event = from_runner_status(msg.data)
        if event:
            self.forward(event)

    def progress(self, msg):
        event = parse_progress(msg.data)
        if event is None:
            self.node.get_logger().warn(f'공정 보고 형식 오류 · {msg.data[:120]}')
            return
        self.forward(event)

    def forward(self, event):
        key = (event['order'], event['step'], event['event'])
        if key in self.reported:
            return
        self.reported.add(key)
        try:
            self.post(event)
            self.node.get_logger().info(f"공정 보고 → 주문 DB · {event['order']} {event['step']} {event['event']}")
        except Exception as error:  # server down or the report refused (unknown order / step)
            self.reported.discard(key)
            self.node.get_logger().warn(f"공정 보고 저장 실패 · {event['order']} {event['step']} {event['event']} · {error}")


def main():
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('kitchen_order_relay')
    Relay(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
