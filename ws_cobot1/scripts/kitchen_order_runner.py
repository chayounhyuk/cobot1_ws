#!/usr/bin/env python3
"""Runs on the robot PC (the one that runs the team's motion code).
Takes orders from ROS /kitchen/order and, one at a time, runs the team's whole scenario for each
(2026-12-17 main: gas on → brush → step2 → step3 → step4 → sauce → gas off):

    ros2 launch takoyaki_scenario takoyaki.launch.py count:=<balls> speed:=<speed> step2_speed:=<speed>
    (speed:= sets every step's overall speed %, 2026-12-17; step2_speed:= is kept for a launch without speed:=)

    python3 kitchen_order_runner.py                    # dry run: prints what it would run, robot does not move
    python3 kitchen_order_runner.py --run 50           # real scenario, every step at 50 %
    python3 kitchen_order_runner.py --run 30 --step2   # old way: step2 only, ball count typed into its prompt

While the scenario runs, each step's start / done / fail is read from the launch log and published:
  /kitchen/progress (JSON {"order", "step", "event", "reason"}) → HMI relay → order DB (kiosk, Gantt)
  /kitchen/step     (recipe step name, '' when finished)       → HMI 3D tool in hand
Status lines on /kitchen/order_status: "A-012 · 3알 · 접수 / 조리 시작 / 조리 완료 / 중단 · step3 · 이유"
(--step2: 로딩 시작 / 로딩 완료 / 실패 · 이유). The team code is not changed.
"""
import json
import re
import shlex
import subprocess
import sys
import threading
import time
from collections import deque

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

MAX_BALLS = 4
QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def scenario_command(balls, speed):
    return ['ros2', 'launch', 'takoyaki_scenario', 'takoyaki.launch.py', f'count:={balls}', f'speed:={speed}', f'step2_speed:={speed}']


# Launch process names (takoyaki.launch.py) → recipe step names shown in the kiosk / Gantt (mock/demo.json)
SCENARIO_STEPS = {
    'gas_on': '가스레인지 켜기', 'brush': '기름 바르기', 'step2': '타코야키 로딩', 'step3': '타코야키 뒤집기',
    'step4': '플레이팅', 'sauce': '소스 바르기', 'gas_off': '가스레인지 끄기',
}
STARTED = re.compile(r'\[INFO\] \[(\w+)-\d+\]: process started')
DIED = re.compile(r'\[ERROR\] \[(\w+)-\d+\]: process has died.*?exit code (-?\d+)')
DONE = re.compile(r'=== (\w+) 완료')
FAILED = re.compile(r'=== (\w+) 실패 \(종료 코드 (-?\d+)\)')
CHILD_ERROR = re.compile(r'^\[(\w+)-\d+\] .*\[ERROR\][^:]*\]: (.*)$')


class ScenarioWatch:
    """Reads the launch log line by line and calls emit(step, event, reason) once per step event."""

    def __init__(self, emit):
        self.emit, self.seen, self.errors = emit, set(), {}
        self.finished = False  # the chain logged its last step 완료 (전체 끝)

    def __call__(self, line):
        line = ANSI.sub('', line).replace('\r', '').strip()
        child = CHILD_ERROR.match(line)
        if child:
            self.errors[child.group(1)] = child.group(2)
        for pattern, event in ((STARTED, 'start'), (DONE, 'done'), (FAILED, 'fail'), (DIED, 'fail')):
            match = pattern.search(line)
            # 2026-12-18 cha: 종료 코드 3 = 팔을 움직이기 전 통신 문제. launch 가 드라이버를 기다렸다가 그 단계를
            # 다시 실행하므로 실패가 아니다 (정말 포기하면 launch 가 "=== 단계 실패 (종료 코드 3) ===" 를 남긴다).
            if match and pattern is DIED and match.group(2) == '3':
                self.errors.pop(match.group(1), None)
                continue
            if match and match.group(1) in SCENARIO_STEPS:
                step = match.group(1)
                reason = ''
                if event == 'fail':
                    reason = self.errors.get(step) or f'종료 코드 {match.group(2)}'
                self.once(step, event, reason)
                if event == 'done' and '전체 끝' in line:
                    self.finished = True

    def once(self, step, event, reason=''):
        if event == 'fail' and (step, 'fail') in self.seen:
            return
        if (step, event) not in self.seen:
            self.seen.add((step, event))
            self.emit(step, event, reason)

    def failed(self):
        return next((step for step, event in self.seen if event == 'fail'), None)


def step2_command(speed):
    return ['ros2', 'run', 'step2_place_on_griddle', 'takoyaki_pick_and_place', str(speed)]


def in_pty(cmd):
    """Run cmd inside a pseudo-terminal (util-linux `script`); -e passes cmd's exit code back.
    step2 hangs after set_robot_mode when its stdin is a pipe (confirmed on the real robot 2026-12-16,
    cause inside the driver unknown); in a pty it runs normally."""
    return ['script', '-qec', shlex.join(cmd), '/dev/null']


ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
STALL_SECONDS = 120  # no step2 output this long: warn (step2's robot calls have no timeout)
DONE_MARK = '완료 - '  # step2 logs "완료 - 이동 높이로 home 위까지 ..." after the last place


def run_live(cmd, input, on_stall=None, stall=STALL_SECONDS, on_line=None):
    """Run cmd, feed input, echo its output as it comes. Returns (exit code, output lines).
    on_stall(seconds) is called each time `stall` seconds pass with no new output; nothing is killed.
    on_line(line) sees every output line as it arrives."""
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, errors='replace')
    proc.stdin.write(input)
    proc.stdin.close()
    lines = []
    last = [time.monotonic()]
    finished = threading.Event()

    def watch():
        warned = 0
        while not finished.wait(1):
            quiet = time.monotonic() - last[0]
            if on_stall and quiet >= stall * (warned + 1):
                warned += 1
                on_stall(int(quiet))
            elif quiet < stall:
                warned = 0
    threading.Thread(target=watch, daemon=True).start()
    try:
        with proc.stdout:
            for line in proc.stdout:
                last[0] = time.monotonic()
                sys.stdout.write(line)
                sys.stdout.flush()
                lines.append(line)
                if on_line:
                    on_line(line)
        return proc.wait(), lines
    finally:
        finished.set()


def judge(code, lines):
    """(ok, reason) from step2's exit code and log. step2 exits 0 even when it stops on an error,
    so success needs its 완료 log and no ERROR line."""
    clean = [ANSI.sub('', line).replace('\r', '').strip() for line in lines]
    errors = [line.split(']: ', 1)[-1] for line in clean if '[ERROR]' in line]
    if code != 0:
        return False, f'종료 코드 {code}' + (' · ' + errors[-1] if errors else '')
    if errors:
        return False, errors[-1]
    if any(line.endswith(': 중단됨') for line in clean):
        return False, '중단됨'
    if not any(DONE_MARK in line for line in clean):
        return False, '완료 로그 없음'
    return True, ''


def parse(data):
    """(id, balls) from a /kitchen/order message, or None if it is not a valid order."""
    try:
        order = json.loads(data)
        oid, n = str(order['id']), order['balls']
    except (ValueError, KeyError, TypeError):
        return None
    return (oid, n) if isinstance(n, int) and 1 <= n <= MAX_BALLS else None


class Runner:
    def __init__(self, node, speed=None, run=None, step2_only=False):
        self.node, self.speed, self.step2_only = node, speed, step2_only  # speed None = dry run
        self.run = run or (lambda cmd, input, on_line=None: run_live(cmd, input, self.stalled, on_line=on_line))
        self.current = ''
        self.pub = node.create_publisher(String, '/kitchen/order_status', QOS)
        self.progress = node.create_publisher(String, '/kitchen/progress', QOS)
        self.step_pub = node.create_publisher(String, '/kitchen/step', 10)
        node.create_subscription(String, '/kitchen/order', self.receive, QOS)
        self.queue, self.done = deque(), set()
        self.wake = threading.Event()
        # Orders that were waiting before this runner started (transient_local replay) are skipped once.
        self.ready = False
        node.create_timer(2.0, self.arm)

    def arm(self):
        if not self.ready:
            self.ready = True
            what = 'step2 만' if self.step2_only else '전체 시나리오'
            self.node.get_logger().info(f'새 주문 대기 · {what} · ' + ('실행 모드 속도 %d%%' % self.speed if self.speed else '시험 모드(로봇 안 움직임)'))

    def report(self, text):
        self.node.get_logger().info(text)
        self.pub.publish(String(data=text))

    def stalled(self, seconds):
        minutes = f'{seconds // 60}분' if seconds >= 60 else f'{seconds}초'
        what = 'step2' if self.step2_only else '시나리오'
        self.report(f'{self.current} · 경고 · {what} {minutes}째 응답 없음 · 현장 확인 (다음 주문 {len(self.queue)}건 대기)')

    def receive(self, msg):
        order = parse(msg.data)
        if order is None:
            self.node.get_logger().warn('잘못된 주문 무시 · ' + msg.data[:80])
            return
        oid, n = order
        if oid in self.done:
            return
        self.done.add(oid)
        if not self.ready:
            self.node.get_logger().info(f'{oid} · 시작 전 주문이라 건너뜀')
            return
        self.queue.append(order)
        self.report(f'{oid} · {n}알 · 접수 (대기 {len(self.queue)})')
        self.wake.set()

    def work(self):
        while rclpy.ok():
            self.wake.wait(0.5)
            self.wake.clear()
            while self.queue:
                self.cook(*self.queue.popleft())

    def cook(self, oid, n):
        if not self.step2_only:
            return self.cook_scenario(oid, n)
        if self.speed is None:
            self.report(f'{oid} · {n}알 · 시험 모드: ' + shlex.join(in_pty(step2_command(30))) + f' 에 {n} 입력 예정')
            return
        self.current = f'{oid} · {n}알'
        self.report(f'{oid} · {n}알 · 로딩 시작')
        # "n" answers the count prompt; "q" ends it if step2 asks again.
        try:
            ok, reason = judge(*self.run(in_pty(step2_command(self.speed)), f'{n}\nq\n'))
        except OSError as error:  # `script` or ros2 missing
            ok, reason = False, f'실행 불가 · {error}'
        self.report(f'{oid} · {n}알 · ' + ('로딩 완료' if ok else f'실패 · {reason[:120]}'))


    def cook_scenario(self, oid, n):
        cmd = in_pty(scenario_command(n, self.speed or 50))
        if self.speed is None:
            self.report(f'{oid} · {n}알 · 시험 모드: ' + shlex.join(cmd) + ' 실행 예정')
            return
        self.current = f'{oid} · {n}알'
        self.report(f'{oid} · {n}알 · 조리 시작')

        def emit(step, event, reason=''):
            data = {'order': oid, 'step': step, 'event': event}
            if reason:
                data['reason'] = reason[:200]
            self.progress.publish(String(data=json.dumps(data, ensure_ascii=False)))
            self.step_pub.publish(String(data=SCENARIO_STEPS[step] if event == 'start' else ''))
            self.node.get_logger().info(f'{oid} · {step} {event}' + (f' · {reason}' if reason else ''))
        watch = ScenarioWatch(emit)
        try:
            code, _ = self.run(cmd, '', on_line=watch)
        except OSError as error:  # `script` or ros2 missing
            code = None
            watch.errors['launch'] = f'실행 불가 · {error}'
        failed = watch.failed()
        if failed is None and not (code == 0 and watch.finished):
            # Ended without a step failure line (Ctrl+C, launch error): fail the step that was running.
            running = [step for step in SCENARIO_STEPS if (step, 'start') in watch.seen and (step, 'done') not in watch.seen]
            failed = running[-1] if running else next(iter(SCENARIO_STEPS))
            watch.once(failed, 'fail', watch.errors.get('launch') or f'시나리오 종료 코드 {code} · 끝 로그 없음')
        if failed is None:
            self.report(f'{oid} · {n}알 · 조리 완료')
        else:
            reason = watch.errors.get(failed) or watch.errors.get('launch') or ''
            self.report(f'{oid} · {n}알 · 중단 · {failed}' + (f' · {reason[:120]}' if reason else ''))
        self.step_pub.publish(String(data=''))


def main():
    args = sys.argv[1:]
    speed = None
    if args[:1] == ['--run']:
        speed = int(args[1]) if len(args) > 1 and args[1].isdigit() else 50
        if not 1 <= speed <= 100:
            sys.exit('속도는 1~100 (%)')
    rclpy.init()
    node = rclpy.create_node('kitchen_order_runner')
    runner = Runner(node, speed, step2_only='--step2' in args)
    threading.Thread(target=runner.work, daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
