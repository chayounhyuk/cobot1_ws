"""HTTP and stop result regression tests. No ROS node or driver is started."""
import io
import json
import logging
import unittest
from time import monotonic
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from pathlib import Path
from threading import Event, Thread, Lock
from unittest.mock import Mock

import hmi_bridge.real_stop_bridge as bridge_module
bridge = vars(bridge_module)


class StopTest(unittest.TestCase):
    def test_combined_request_dispatches_independently(self):
        robot = Mock(verified=None)
        gripper_dispatched = Event()
        def stop_arm(record, key):
            return 'stopped' if gripper_dispatched.wait(1) else 'unconfirmed'
        def stop_gripper(record):
            gripper_dispatched.set()
            return 'unavailable'
        robot.stop.side_effect = stop_arm
        robot.stop_gripper.side_effect = stop_gripper
        with ThreadingHTTPServer(('127.0.0.1', 0), bridge['make_handler'](robot)) as server:
            thread = Thread(target=server.handle_request)
            thread.start()
            with_connection = HTTPConnection(*server.server_address, timeout=3)
            try:
                with_connection.request('POST', '/stop-all', body='{}', headers={
                    'Origin': 'http://localhost:5189', 'Content-Type': 'application/json'})
                response = with_connection.getresponse()
                self.assertEqual(response.status, 200)
                self.assertEqual(json.loads(response.read()), {'result': 'stopped', 'gripper': 'unavailable'})
            finally:
                with_connection.close()
                thread.join()

    def test_mode_timeout_during_move(self):
        cls = bridge['RealRobotStop']
        robot = Mock()
        robot.history = []
        robot.identity.return_value = ('controller', 'broadcaster')
        robot.verified = (robot.identity(), monotonic() - 4)
        robot.call.return_value = None
        cls.probe(robot)
        self.assertTrue(cls.ready(robot))
        robot.ready.side_effect = lambda: cls.ready(robot)
        robot.stop_lock = Lock()
        robot.result_lock = Lock()
        robot.call.reset_mock()
        self.assertEqual(cls.stop(robot, Mock(), 'test'), 'unconfirmed')
        robot.call.assert_called_once()
        self.assertIs(robot.call.call_args.args[0], robot.stop_service)
        robot.identity.return_value = ('changed', 'broadcaster')
        self.assertFalse(cls.ready(robot))
        robot.verified = (robot.identity(), monotonic() - 11)
        self.assertFalse(cls.ready(robot))
        robot.call.return_value = Mock(success=True, robot_system=1)
        cls.probe(robot)
        self.assertIsNone(robot.verified)

    def test_second_click_during_confirmation(self):
        robot = Mock()
        robot.stop_lock = Lock()
        robot.result_lock = Lock()
        robot.verified = ('session', monotonic())
        robot.identity.return_value = 'session'
        robot.sample = (monotonic(), (0,) * 6, 'session')
        robot.call.return_value.success = True
        stop = bridge['RealRobotStop'].stop

        def confirm(ticket, identity):
            robot.confirm_standstill.side_effect = None
            robot.confirm_standstill.return_value = True
            self.assertEqual(stop(robot, Mock(), 'second'), 'stopped')
            return True

        robot.confirm_standstill.side_effect = confirm
        self.assertEqual(stop(robot, Mock(), 'first'), 'unconfirmed')
        self.assertEqual(robot.call.call_count, 2)
        self.assertEqual(robot.watch[0], 'second')

    def test_motion_after_standstill(self):
        robot = Mock()
        robot.history = []
        identity = ('controller', 'broadcaster')
        robot.verified = (identity, monotonic())
        robot.watch = ('test', (0,) * 6, identity)
        msg = Mock(joint_names=[f'joint_{i}' for i in range(6, 0, -1)],
                   interface_values=[Mock(interface_names=['position'], values=[v])
                                     for v in [0, 0, 0, 0, 0, 0.1]])
        with self.assertLogs('stop.audit'):
            bridge['RealRobotStop'].on_joints(robot, msg)
        self.assertEqual(robot.restarted, 'test')
        self.assertAlmostEqual(robot.sample[1][0], 5.72958, places=4)

    def test_local_origins_and_results(self):
        robot = Mock()
        robot.history = []
        robot.stop_lock = Lock()
        robot.result_lock = Lock()
        robot.stop.side_effect = lambda record, key: bridge['RealRobotStop'].stop(robot, record, key)
        robot.verified = ('driver', monotonic())
        robot.identity.return_value = 'driver'
        robot.sample = (monotonic(), (0,) * 6, 'driver')
        robot.ready.return_value = True
        robot.call.return_value.success = True
        robot.confirm_standstill.return_value = True
        output = io.StringIO()
        handler = logging.StreamHandler(output)
        bridge['AUDIT'].addHandler(handler)
        self.addCleanup(bridge['AUDIT'].removeHandler, handler)
        with ThreadingHTTPServer(('127.0.0.1', 0), bridge['make_handler'](robot)) as server:
            def check(host, expected, status=200):
                thread = Thread(target=server.handle_request)
                thread.start()
                client = HTTPConnection(*server.server_address, timeout=3)
                client.request('POST', '/stop', headers={'Origin': 'http://' + host,
                                                         'Content-Type': 'application/json'})
                response = client.getresponse()
                self.assertEqual(response.status, status)
                self.assertEqual(json.loads(response.read())['result'], expected)
                client.close()
                thread.join()
            check('localhost:5173', 'unavailable', 403)
            robot.stop.assert_not_called()
            for host in ('localhost:5189', '127.0.0.1:5189'):
                check(host, 'stopped')
            robot.confirm_standstill.return_value = False
            check(host, 'unconfirmed')
            robot.call.return_value.success = False
            check(host, 'rejected')
            robot.call.return_value = None
            check(host, 'unconfirmed')
            robot.ready.return_value = False
            check(host, 'unavailable')
            records = [json.loads(line) for line in output.getvalue().splitlines()]
            self.assertEqual(len({row['request'] for row in records}), 7)
            self.assertEqual([row['stage'] for row in records[:6]],
                             ['received', 'forbidden', 'received', 'dispatch', 'service_success', 'stopped'])


if __name__ == '__main__':
    unittest.main()
