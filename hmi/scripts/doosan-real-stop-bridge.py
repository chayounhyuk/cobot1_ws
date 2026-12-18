#!/usr/bin/env python3
import json
import logging
import os
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import re
from datetime import datetime, timezone
from logging.handlers import RotatingFileHandler
from pathlib import Path
from uuid import uuid4
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from math import degrees, isfinite
from dsr_msgs2.msg import RobotDisconnection
from control_msgs.msg import DynamicJointState
from rclpy.qos import qos_profile_sensor_data
from threading import Event, Lock, Thread
from time import monotonic, sleep

import rclpy
from dsr_msgs2.srv import CheckMotion, GetCurrentPosj, GetRobotState, GetRobotSystem, MoveStop, ServoOff
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node, NodeNameNonExistentError
from std_srvs.srv import Trigger
from std_msgs.msg import Int8


CONTROLLER = '/dsr01/dsr_controller2'
AUTHORITY_TOPIC = CONTROLLER + '/pc_authority'
WEB_ORIGINS = {'http://127.0.0.1:5189', 'http://localhost:5189'}
AUDIT = logging.getLogger('stop.audit')
AUDIT.propagate = False
ROBOT_SYSTEM_REAL = 0
# Only the real controller, unless an offline emulator test sets BRIDGE_ACCEPT_VIRTUAL=1 (never on the robot PC's bridge).
ACCEPTED_SYSTEMS = {ROBOT_SYSTEM_REAL} | ({1} if os.environ.get('BRIDGE_ACCEPT_VIRTUAL') == '1' else set())
QUICK_STOP = 1
SERVO_OFF_QUICK = 1  # ServoOff.STOP_TYPE_QUICK: decelerate, then servo off (brakes hold the arm)
# Controller states where motion commands are refused: SAFE_OFF, SAFE_STOP, EMERGENCY_STOP, SAFE_STOP2, SAFE_OFF2.
LOCKED_STATES = {3, 5, 6, 9, 10}
# The driver answers servo off with success even when the controller ignored it (seen 18:32 on the real
# robot: 2 of 3 presses kept moving). Re-send stop + servo off until the state really says locked.
LOCK_DEADLINE = 3.0
LOCK_RECHECK = 0.4
GRIPPER_STOP = '/onrobot/stop_motion'
GRIPPER_NODE = 'OnRobotRGControllerServer'


class RealRobotStop(Node):
    def __init__(self):
        from robot_telemetry import Telemetry
        super().__init__('robot_kitchen_real_stop')
        self.system = self.create_client(GetRobotSystem, CONTROLLER + '/system/get_robot_system')
        self.motion = self.create_client(CheckMotion, CONTROLLER + '/motion/check_motion')
        self.position = self.create_client(GetCurrentPosj, CONTROLLER + '/aux_control/get_current_posj')
        self.stop_service = self.create_client(MoveStop, CONTROLLER + '/motion/move_stop')
        # E-STOP latch: after the stop, servo off so no client (any PC) can start a new motion
        # until someone does 서보 ON (HMI recovery or pendant). 2026-12-16: a bare MoveStop let another
        # PC's program move the arm again 6 s later.
        self.servo_off_service = self.create_client(ServoOff, CONTROLLER + '/system/servo_off')
        self.state_service = self.create_client(GetRobotState, CONTROLLER + '/system/get_robot_state')
        self.lock_result = None
        self.gripper_stop_service = self.create_client(Trigger, GRIPPER_STOP)
        self.gripper_stop_lock = Lock()
        self.stop_lock = Lock()
        self.result_lock = Lock()
        self.latest_stop = None
        self.verified = None
        self.disconnected = Event()
        self.sample = None
        self.authority = None
        self.history = deque(maxlen=300)
        self.watch = None
        self.restarted = None
        self.rtt = None  # last GetRobotSystem round trip, ms
        from equipment import Equipment
        from rg2 import RG2
        self.rg2 = RG2().start()  # Compute Box Modbus: width/grip read, width/force set via Equipment
        self.telemetry = Telemetry(self, CONTROLLER)
        # Team process steps seen on the ROS graph → order server (Gantt), no change needed on the robot PC
        from step_watch import attach
        self.step_watch = attach(self)
        # Grip-failure popups: team step code ↔ PyQt HMI (grip_alarm.py)
        import grip_alarm
        from step_watch import post_event
        def report(alarm):  # from the subscription callback: do not block the executor
            Thread(target=send, args=(alarm,), daemon=True).start()
        def send(alarm):
            try:
                post_event({'order': '', 'step': alarm['step'], 'event': 'wait', 'reason': alarm['text'][:120]})
            except Exception as error:
                self.get_logger().warn(f'잡기 실패 보고 실패 · {error}')
        self.grip_alarms = grip_alarm.attach(self, report)
        self.equipment = Equipment(self, CONTROLLER)
        self.create_subscription(Int8, AUTHORITY_TOPIC, self.on_authority, qos_profile_sensor_data)
        self.create_subscription(RobotDisconnection, '/dsr01/robot_disconnection',
                                 lambda _: self.disconnected.set(), 10)
        self.create_subscription(DynamicJointState, '/dsr01/dynamic_joint_states', self.on_joints, qos_profile_sensor_data)


    def on_authority(self, msg):
        session = self.verified
        self.authority = None
        if msg.data != 1:
            self.equipment.reset()
        if not session or self.disconnected.is_set() or msg.data not in (0, 1):
            return
        publishers = self.get_publishers_info_by_topic(AUTHORITY_TOPIC)
        if len(publishers) != 1:
            return
        source = publishers[0]
        # Match the DDS participant of this session's controller transition publisher.
        if (source.node_name == 'dsr_controller2' and source.node_namespace == '/dsr01'
                and bytes(source.endpoint_gid)[:12] == session[0][0][:12]):
            self.authority = (monotonic(), session[0], bool(msg.data))

    def pc_authority(self, session):
        sample = self.authority
        if (sample and session and sample[1] == session[0] and not self.disconnected.is_set()
                and monotonic() - sample[0] < 1 and monotonic() - session[1] < 2):
            return sample[2]
        return None

    def on_joints(self, msg):
        # Unlike joint_states, dynamic_joint_states should have only the
        # hardware broadcaster in the controller's DDS participant.
        session = self.verified
        if not session or not session[0][1]:
            return
        values = {}
        for name, data in zip(msg.joint_names, msg.interface_values):
            values[name] = dict(zip(data.interface_names, data.values)).get('position', float('nan'))
        joints = tuple(degrees(values.get(f'joint_{i}', float('nan'))) for i in range(1, 7))
        if not all(map(isfinite, joints)):
            return
        self.sample = (monotonic(), joints, session[0])
        if not self.history or self.sample[0] - self.history[-1][0] >= 0.02:
            self.history.append(self.sample)
        watch = self.watch
        if watch and watch[2] == session[0] and any(abs(a-b) > 0.1 for a,b in zip(joints, watch[1])):
            self.watch = None
            self.restarted = watch[0]
            AUDIT.warning(json.dumps(dict(time=datetime.now(timezone.utc).isoformat(),
                                          request=watch[0], stage='motion_after_standstill', joints=joints)))

    def identity(self):
        if self.disconnected.is_set() or not self.stop_service.service_is_ready():
            return None
        if self.get_node_names_and_namespaces().count(('dsr_controller2', '/dsr01')) != 1:
            return None
        if self.count_services(CONTROLLER + '/motion/move_stop') != 1:
            return None
        ids = []
        for topic, name in [(CONTROLLER + '/transition_event', 'dsr_controller2'),
                            ('/dsr01/dynamic_joint_states', 'joint_state_broadcaster')]:
            publishers = self.get_publishers_info_by_topic(topic)
            matches = [bytes(e.endpoint_gid) for e in publishers
                       if e.node_name == name and e.node_namespace == '/dsr01']
            if len(publishers) != 1 or len(matches) != 1:
                return (ids[0], None) if ids else None
            ids.append(matches[0])
        return tuple(ids) if ids[0][:12] == ids[1][:12] else (ids[0], None)

    def probe(self):
        # Only the background thread waits for the synchronous driver's default callback group.
        identity = self.identity()
        if not identity or (self.verified and identity != self.verified[0]):
            self.verified = None
            return
        started = monotonic()
        reply = self.call(self.system, GetRobotSystem.Request())
        # Service round trip to the controller through the driver: the HMI's robot response time.
        self.rtt = None if reply is None else round((monotonic() - started) * 1000, 1)
        if reply is None:
            return
        if reply.success and reply.robot_system in ACCEPTED_SYSTEMS and self.identity() == identity:
            self.verified = (identity, monotonic())
        else:
            self.verified = None

    def status(self):
        session, sample = self.verified, self.sample
        age = monotonic() - session[1] if session else None
        live = bool(session and sample and sample[2] == session[0] and
                    monotonic() - sample[0] < 0.5 and not self.disconnected.is_set())
        ready = self.ready()
        data = dict(telemetry=self.telemetry.snapshot(session if ready else None),
                    pcAuthority=self.pc_authority(session) if ready else None,
                    ready=ready, modeAge=age, joints=sample[1] if live and ready else None,
                    restarted=self.restarted, disconnected=self.disconnected.is_set(),
                    gripperStopReady=self.gripper_stop_ready(), gripper=self.rg2.snapshot(), rosRtt=self.rtt,
                    gripAlarm=self.grip_alarms.current())

        data["equipment"] = self.equipment.status(data, session)
        return data

    def gripper_stop_ready(self):
        if not self.gripper_stop_service.service_is_ready() or self.count_services(GRIPPER_STOP) != 1:
            return False
        if self.get_node_names_and_namespaces().count((GRIPPER_NODE, '/dsr01')) != 1:
            return False
        try:
            services = dict(self.get_service_names_and_types_by_node(GRIPPER_NODE, '/dsr01'))
        except NodeNameNonExistentError:
            return False
        return services.get(GRIPPER_STOP) == ['std_srvs/srv/Trigger']

    def stop_gripper(self, record):
        if not self.gripper_stop_lock.acquire(blocking=False):
            return 'busy'
        try:
            # Direct to the Compute Box first: works whether or not the team's gripper driver is running.
            record('gripper_dispatch')
            try:
                self.rg2.stop()
                return 'acknowledged'
            except Exception as error:
                self.get_logger().warn(f'RG2 Modbus stop failed: {error}')
            if not self.gripper_stop_ready():
                return 'unavailable'
            reply = self.call(self.gripper_stop_service, Trigger.Request(), timeout=1.5)
            if reply is None:
                return 'unconfirmed'
            return 'acknowledged' if reply.success else 'rejected'
        finally:
            self.gripper_stop_lock.release()

    def servo_off(self, record):
        """'locked' only when the controller state reads servo off / safety stop. Re-sends until then. Never raises."""
        deadline = monotonic() + LOCK_DEADLINE
        attempt = 0
        answered = False
        while True:
            attempt += 1
            try:
                if attempt > 1:  # another program may have started a new move in between
                    self.call(self.stop_service, MoveStop.Request(stop_mode=QUICK_STOP), timeout=0.5)
                reply = self.call(self.servo_off_service, ServoOff.Request(stop_type=SERVO_OFF_QUICK), timeout=1.0)
            except Exception as error:
                self.get_logger().error(f'servo off failed: {error}')
                reply = None
            answered = answered or reply is not None
            record(f'servo_off_sent_{attempt}')
            check = min(deadline, monotonic() + LOCK_RECHECK)
            while monotonic() < check:
                try:
                    state = self.call(self.state_service, GetRobotState.Request(), timeout=0.2)
                except Exception:
                    state = None
                if state is not None and state.success and state.robot_state in LOCKED_STATES:
                    record('servo_off_locked')
                    return 'locked'
                sleep(0.05)
            if monotonic() >= deadline:
                break
        record('servo_off_unconfirmed' if answered else 'servo_off_no_reply')
        return 'unconfirmed'

    def call(self, client, request, timeout=0.5):
        if not client.service_is_ready():
            return None
        finished = Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: finished.set())
        if not finished.wait(timeout):
            client.remove_pending_request(future)
            return None
        return future.result()

    def ready(self):
        session = self.verified
        return bool(session and monotonic() - session[1] < 10 and self.identity() == session[0])

    def confirm_standstill(self, ticket, identity):
        deadline = monotonic() + 3
        baseline = None
        samples = 0
        while monotonic() < deadline:
            if self.latest_stop is not ticket or self.disconnected.is_set():
                return False
            motion = self.call(self.motion, CheckMotion.Request(), timeout=0.25)
            position = None
            if motion is not None and motion.success and motion.status == 0:
                pose = self.call(self.position, GetCurrentPosj.Request(), timeout=0.25)
                if pose is not None and pose.success and len(pose.pos) == 6 and all(isfinite(value) for value in pose.pos):
                    # A cached getter alone cannot confirm a stop. Require agreement
                    # with the same controller's live broadcaster, in degrees.
                    sample = self.sample
                    if (sample and sample[2] == identity and monotonic() - sample[0] < 0.25
                            and all(abs(a-b) <= 0.1 for a, b in zip(pose.pos, sample[1]))):
                        position = tuple(pose.pos)
            if position is None:
                baseline = None
            elif baseline is None or any(abs(now - initial) > 0.05 for now, initial in zip(position, baseline)):
                baseline = position
                since = monotonic()
                samples = 1
            else:
                samples += 1
                if samples >= 3 and monotonic() - since >= 0.25:
                    return True
            sleep(0.08)
        return False

    def stop(self, record, key):
        if not self.stop_lock.acquire(blocking=False):
            return 'busy'
        try:
            session = self.verified
            if not session or not self.ready() or not self.verified or self.verified[0] != session[0]:
                record('target_unverified')
                return 'unavailable'
            ticket = object()
            with self.result_lock:
                self.latest_stop = ticket
            record('dispatch')
            reply = self.call(self.stop_service, MoveStop.Request(stop_mode=QUICK_STOP), timeout=1.25)
            # Latch even when MoveStop timed out or was rejected: servo off stops the arm by itself.
            self.lock_result = self.servo_off(record)
        finally:
            # Status queries can block behind a synchronous MoveJoint. Never
            # hold the dispatch lock while waiting for that queue to drain.
            self.stop_lock.release()

        if reply is None:
            record('service_timeout')
            return 'unconfirmed'
        if not reply.success:
            return 'rejected'
        record('service_success')
        if not self.confirm_standstill(ticket, session[0]):
            record('superseded' if self.latest_stop is not ticket else 'standstill_unverified')
            return 'unconfirmed'
        sample = self.sample
        if not sample or monotonic() - sample[0] >= 0.25 or sample[2] != session[0] or self.identity() != session[0]:
            return 'unconfirmed'
        with self.result_lock:
            if self.latest_stop is not ticket:
                return 'unconfirmed'
            self.restarted = None
            self.watch = (key, sample[1], session[0])
        return 'stopped'


def save_trace(robot, key, received, identity):
    # A trace is evidence of joint changes, never a safety or braking verdict.
    sleep(max(0, received + 3 - monotonic()))
    samples = [[round(t - received, 4), *[round(j, 5) for j in joints]]
               for t, joints, source in robot.history.copy()
               if source == identity and -2 <= t - received <= 3]
    AUDIT.warning(json.dumps(dict(time=datetime.now(timezone.utc).isoformat(),
                                  request=key, stage='joint_trace', samples=samples)))


def make_handler(robot):
    class Handler(BaseHTTPRequestHandler):
        def respond(self, status, result):
            body = json.dumps(result).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if self.path != '/status':
                self.respond(404, {})
                return
            try:
                self.respond(200, robot.status())
            except Exception as error:
                robot.get_logger().error(str(error))
                self.respond(503, {'ready': False})

        def do_POST(self):
            if self.path == '/equipment':
                if (self.headers.get('Origin') not in WEB_ORIGINS or
                        self.headers.get_content_type() != 'application/json'):
                    return self.respond(403, {})
                try:
                    size = int(self.headers.get('Content-Length', 0))
                    if not 0 < size <= 512:
                        return self.respond(400, {})
                    self.connection.settimeout(2)
                    body = json.loads(self.rfile.read(size))
                    if not isinstance(body, dict):
                        return self.respond(400, {})
                except (ValueError, OSError):
                    return self.respond(400, {})
                try:
                    result = robot.equipment.execute(body)
                    if body.get('action') != 'jog_keep' or result != 'jogging':  # 10 Hz while a jog key is held
                        robot.get_logger().info(f"Equipment {str(body.get('action'))[:12]!r}: {result}")
                except Exception as error:
                    robot.get_logger().error(str(error))
                    result = 'unconfirmed'
                return self.respond(200, {'result': result})
            if self.path == '/restart-ack':   # operator checked the site after "motion after stop": unlock
                if (self.headers.get('Origin') not in WEB_ORIGINS or
                        self.headers.get_content_type() != 'application/json'):
                    return self.respond(403, {})
                try:
                    size = int(self.headers.get('Content-Length', 0))
                    if not 0 < size <= 256:
                        return self.respond(400, {})
                    self.connection.settimeout(2)
                    key = str(json.loads(self.rfile.read(size)).get('id'))
                except (ValueError, OSError, AttributeError):
                    return self.respond(400, {})
                with robot.result_lock:
                    result = 'cleared' if robot.restarted and robot.restarted == key else 'gone'
                    if result == 'cleared':
                        robot.restarted = None
                AUDIT.warning(json.dumps(dict(time=datetime.now(timezone.utc).isoformat(), request=key,
                                              stage='operator_ack_' + result)))
                robot.get_logger().info(f'재이동 잠금 해제 요청 → {result}')
                return self.respond(200, {'result': result})
            if self.path == '/grip-answer':
                if (self.headers.get('Origin') not in WEB_ORIGINS or
                        self.headers.get_content_type() != 'application/json'):
                    return self.respond(403, {})
                try:
                    size = int(self.headers.get('Content-Length', 0))
                    if not 0 < size <= 256:
                        return self.respond(400, {})
                    self.connection.settimeout(2)
                    body = json.loads(self.rfile.read(size))
                    result = robot.grip_alarms.answer(str(body.get('id')), body.get('answer'))
                except (ValueError, OSError, AttributeError):
                    return self.respond(400, {})
                robot.get_logger().info(f"잡기 실패 팝업 답: {body.get('answer')!r} → {result}")
                return self.respond(200, {'result': result})
            if self.path not in ('/stop', '/stop-all'):
                self.respond(404, {})
                return
            key = self.headers.get('X-Request-ID', '')
            if not re.fullmatch('[0-9a-f-]{36}', key):
                key = str(uuid4())
            origin = self.headers.get('Origin')
            def record(stage):
                AUDIT.warning(json.dumps(dict(time=datetime.now(timezone.utc).isoformat(),
                                              request=key, stage=stage,
                                              origin=origin if origin in WEB_ORIGINS else 'other')))
            received = monotonic()
            record('received')
            if origin not in WEB_ORIGINS or self.headers.get_content_type() != 'application/json':
                record('forbidden')
                self.respond(403, {'result': 'unavailable'})
                return
            robot.equipment.begin_stop()
            try:
                self.handle_stop(record, key, received)
            finally:
                robot.equipment.end_stop()

        def handle_stop(self, record, key, received):
            session = robot.verified
            def attempt(stop):
                try:
                    return stop()
                except Exception as error:
                    robot.get_logger().error(str(error))
                    return 'unconfirmed'

            arm_stop = lambda: robot.stop(record, key)
            gripper = None
            if self.path == '/stop-all':
                def gripper_stop():
                    result = attempt(lambda: robot.stop_gripper(record))
                    record('gripper_' + result)
                    return result

                with ThreadPoolExecutor(max_workers=1) as runner:
                    gripper_future = runner.submit(gripper_stop)
                    result = attempt(arm_stop)
                    gripper = gripper_future.result()
            else:
                result = attempt(arm_stop)
            record(result)
            if session and result not in ('busy', 'unavailable'):
                Thread(target=save_trace, args=(robot, key, received, session[0]), daemon=True).start()
            robot.get_logger().info(f'HMI Quick Stop {key}: {result}')
            response = {'result': result, 'lock': robot.lock_result if result not in ('busy', 'unavailable') else None}
            if gripper is not None:
                response['gripper'] = gripper
            self.respond(200, response)

        def log_message(self, *args):
            pass

    return Handler


def main():
    log_dir = Path(os.environ.get('BRIDGE_LOG_DIR') or Path(__file__).resolve().parents[1] / '.data')
    log_dir.mkdir(exist_ok=True)
    AUDIT.addHandler(RotatingFileHandler(log_dir / 'real-stop.jsonl', maxBytes=1048576, backupCount=2))
    rclpy.init()
    robot = RealRobotStop()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(robot)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        except Exception:  # ROS context may close while the executor creates a wait set.
            if rclpy.ok():
                raise

    shutdown = Event()

    def monitor():
        while rclpy.ok() and not shutdown.is_set():
            try:
                robot.probe()
            except Exception as error:
                robot.verified = None
                robot.get_logger().error(str(error))
            shutdown.wait(0.75)

    monitoring = Thread(target=monitor, daemon=True)
    handler = make_handler(robot)
    worker = Thread(target=spin, daemon=True)
    worker.start()
    monitoring.start()
    try:
        port = int(os.environ.get('BRIDGE_PORT', 8768))  # another port only for emulator tests
        with ThreadingHTTPServer(('127.0.0.1', port), handler) as server:
            print(f'ROBOT KITCHEN real stop · {CONTROLLER} · 127.0.0.1:{port}', flush=True)
            server.timeout = 0.25
            while rclpy.ok() and worker.is_alive():
                server.handle_request()
    except KeyboardInterrupt:
        pass
    finally:
        shutdown.set()
        monitoring.join()
        executor.shutdown()
        worker.join()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
