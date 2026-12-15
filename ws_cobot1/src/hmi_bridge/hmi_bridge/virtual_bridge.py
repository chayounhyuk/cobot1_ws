import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from math import degrees, isfinite
from time import monotonic

import rclpy
from dsr_msgs2.srv import CheckMotion, GetRobotState, GetRobotSystem, MoveJoint, MoveStop
from onrobot_rg_msgs.srv import SetCommand
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

HOME_JOINTS_DEG = [15.0, -25.0, 100.0, 10.0, 85.0, 20.0]
JOINT_LIMITS_DEG = [360.0, 360.0, 150.0, 360.0, 360.0, 360.0]
GRIPPER_OPEN = -0.558505
GRIPPER_CLOSED = 0.785398
QSTOP = 1


class VirtualRobot(Node):
    def __init__(self):
        super().__init__('robot_kitchen_virtual_test')
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        prefix = '/dsr01/dsr_controller2'
        self.system = self.create_client(GetRobotSystem, prefix + '/system/get_robot_system', callback_group=self._cb_group)
        self.state = self.create_client(GetRobotState, prefix + '/system/get_robot_state', callback_group=self._cb_group)
        self.check_motion = self.create_client(CheckMotion, prefix + '/motion/check_motion', callback_group=self._cb_group)
        self.move = self.create_client(MoveJoint, prefix + '/motion/move_joint', callback_group=self._cb_group)
        self.stop_srv = self.create_client(MoveStop, prefix + '/motion/move_stop', callback_group=self._cb_group)
        self.grip = self.create_client(SetCommand, '/onrobot/sendCommand', callback_group=self._cb_group)
        self.create_subscription(JointState, '/dsr01/joint_states', self.read_arm, 5, callback_group=self._cb_group)
        self.create_subscription(JointState, '/dsr01/gripper_joint_states', self.read_grip, 5, callback_group=self._cb_group)
        self.joints = None
        self.finger = None
        self.arm_at = self.grip_at = self.move_at = 0.0
        self.gripping = False
        self.grip_seq = 0

    def call(self, client, request, timeout=0.6):
        if not client.service_is_ready():
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future)
            return None
        return future.result()

    def read_arm(self, message):
        positions = dict(zip(message.name, message.position))
        joints = [positions.get(f'joint_{axis}') for axis in range(1, 7)]
        if all(value is not None and isfinite(value) for value in joints):
            with self._lock:
                self.joints, self.arm_at = joints, monotonic()

    def read_grip(self, message):
        value = dict(zip(message.name, message.position)).get('rg2_finger_joint')
        if value is not None and isfinite(value):
            with self._lock:
                self.finger, self.grip_at = value, monotonic()

    def status(self):
        system = self.call(self.system, GetRobotSystem.Request())
        virtual = system is not None and system.success and system.robot_system == 1
        state = self.call(self.state, GetRobotState.Request()) if virtual else None
        motion = self.call(self.check_motion, CheckMotion.Request()) if virtual else None
        now = monotonic()
        with self._lock:
            joints = list(self.joints) if virtual and self.joints is not None and now - self.arm_at < 1.5 else None
            finger = self.finger if virtual and self.finger is not None and now - self.grip_at < 1.5 else None
            gripping = self.gripping
            move_at = self.move_at
        code = state.robot_state if state is not None and state.success else None
        arm_moving = (motion is not None and motion.success and motion.status != 0) or (now - move_at < 0.45)
        ready = code == 1 and joints is not None and now - move_at >= 0.25
        return {
            'state': code,
            'moving': arm_moving or gripping,
            'joints': joints,
            'finger': finger,
            'canMove': ready and self.move.service_is_ready(),
            'canGrip': ready and finger is not None and self.grip.service_is_ready(),
        }

    def _run_grip(self, command, seq):
        try:
            self.call(self.grip, SetCommand.Request(command=command), timeout=3.0)
        finally:
            with self._lock:
                if self.grip_seq == seq:
                    self.gripping = False

    def emergency_stop(self):
        with self._lock:
            self.grip_seq += 1
            self.gripping = False
            self.move_at = 0.0
            finger = self.finger
        stopped_arm = False
        if self.stop_srv.service_is_ready():
            response = self.call(self.stop_srv, MoveStop.Request(stop_mode=QSTOP), timeout=1.5)
            stopped_arm = response is not None and response.success
        if finger is not None and self.grip.service_is_ready():
            clamped = max(GRIPPER_OPEN, min(GRIPPER_CLOSED, finger))
            threading.Thread(
                target=self.call,
                args=(self.grip, SetCommand.Request(command=f'{clamped:.6f}'), 1.0),
                daemon=True,
            ).start()
        return stopped_arm

    def move_joints(self, target_deg, speed_pct=40.0):
        status = self.status()
        if not status['canMove']:
            return False, '가상 컨트롤러가 이동할 준비가 되지 않았어요. 대기 상태와 연결을 확인해 주세요.'
        if len(target_deg) != 6 or not all(
            isinstance(v, (int, float)) and isfinite(v) and abs(v) <= limit
            for v, limit in zip(target_deg, JOINT_LIMITS_DEG)
        ):
            return False, '관절 각도가 허용 범위를 벗어났어요.'
        speed = max(10.0, min(100.0, float(speed_pct)))
        current_deg = [degrees(v) for v in status['joints']]
        max_delta = max(abs(t - c) for t, c in zip(target_deg, current_deg))
        if max_delta < 0.05:
            return True, None
        vel = max(12.0, 55.0 * speed / 100.0)
        acc = vel * 2.0
        duration = max(1.2, max_delta / vel * 1.25)
        request = MoveJoint.Request(
            pos=[float(v) for v in target_deg],
            vel=float(vel),
            acc=float(acc),
            time=float(duration),
            sync_type=1,
        )
        with self._lock:
            self.move_at = monotonic()
        response = self.call(self.move, request, timeout=2.0)
        if response is not None and response.success:
            return True, None
        return False, '가상 컨트롤러가 이동 명령을 수락하지 않았어요.'

    def test(self, action, payload=None):
        payload = payload or {}
        if action == 'stop':
            self.emergency_stop()
            return True, None
        if action == 'home':
            return self.move_joints(HOME_JOINTS_DEG, payload.get('speed', 45))
        if action == 'move':
            if isinstance(payload.get('joints'), list):
                return self.move_joints(payload['joints'], payload.get('speed', 40))
            status = self.status()
            if not status['canMove']:
                return False, '가상 컨트롤러가 대기 상태가 아니에요.'
            joints = [degrees(value) for value in status['joints']]
            joints[0] = 45.0 if joints[0] < 22.5 else 0.0
            request = MoveJoint.Request(pos=joints, vel=16.0, acc=32.0, time=3.5, sync_type=1)
            with self._lock:
                self.move_at = monotonic()
            response = self.call(self.move, request, timeout=2.0)
            return (response is not None and response.success), '가상 컨트롤러가 이동 명령을 수락하지 않았어요.'
        if action in ('open', 'close'):
            status = self.status()
            if not status['canGrip']:
                return False, '가상 그리퍼가 준비되지 않았어요.'
            with self._lock:
                self.grip_seq += 1
                seq = self.grip_seq
                self.gripping = True
            threading.Thread(
                target=self._run_grip,
                args=('o' if action == 'open' else 'c', seq),
                daemon=True,
            ).start()
            return True, None
        return False, '지원하지 않는 동작이에요.'


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '73' or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or
            any(os.environ.get(key) for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_SUPER_CLIENT'))):
        raise SystemExit('Run this bridge in the local-only ROS domain 73.')
    rclpy.init()
    robot = VirtualRobot()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(robot)

    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, data):
            payload = json.dumps(data, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except BrokenPipeError:
                pass

        def do_GET(self):
            if self.path == '/status':
                self.respond(200, robot.status())
            else:
                self.respond(404, {})

        def do_POST(self):
            action = self.path.removeprefix('/')
            if action not in ('move', 'home', 'open', 'close', 'stop'):
                self.respond(404, {})
                return
            if self.headers.get('Content-Type') != 'application/json':
                self.respond(415, {})
                return
            length = int(self.headers.get('Content-Length') or 0)
            if length > 4096:
                self.respond(413, {})
                return
            body = {}
            if length > 0:
                try:
                    body = json.loads(self.rfile.read(length).decode('utf-8'))
                except (ValueError, UnicodeDecodeError):
                    self.respond(400, {'error': '요청 형식을 확인해 주세요.'})
                    return
            ok, error = robot.test(action, body if isinstance(body, dict) else {})
            if ok:
                self.respond(200, {'ok': True})
            else:
                self.respond(409, {'error': error or '가상 컨트롤러가 동작을 수락하지 않았어요.'})

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 8767), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('ROBOT KITCHEN virtual bridge · 127.0.0.1:8767', flush=True)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        server.server_close()
        executor.shutdown()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
