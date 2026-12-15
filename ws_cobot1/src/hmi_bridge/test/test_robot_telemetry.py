"""Offline tests with installed ROS message types. No ROS node is started."""
import unittest
from threading import Event
from unittest.mock import Mock, patch

from std_msgs.msg import Float64MultiArray
from hmi_bridge.robot_telemetry import FIELDS, Telemetry, decode


class TelemetryTests(unittest.TestCase):
    def test_position_excludes_solution_space(self):
        response = FIELDS['tcp'][1].Response()
        response.task_pos_info = [Float64MultiArray(data=[1., 2., 3., 4., 5., 6., 7.])]
        self.assertIsNone(decode('tcp', response))
        response.success = True
        self.assertEqual(decode('tcp', response), [1, 2, 3, 4, 5, 6])
        response.task_pos_info[0].data[1] = float('nan')
        self.assertIsNone(decode('tcp', response))

    @patch('hmi_bridge.robot_telemetry.monotonic')
    def test_session_and_age(self, clock):
        node = Mock(verified=('a', 10.), disconnected=Event())
        node.create_client.return_value.service_is_ready.return_value = False
        sampler = Telemetry(node, '/fixture')
        clock.return_value = 10.
        sampler.tick()
        sampler.values['state'] = (10., 6)
        self.assertEqual(sampler.snapshot(node.verified)['values'], {'state': 6})
        self.assertFalse(sampler.snapshot(('b', 10.))['values'])
        clock.return_value = 11.2
        self.assertFalse(sampler.snapshot(node.verified)['values'])
        node.disconnected.set()
        sampler.tick()
        self.assertFalse(sampler.values)

    @patch('hmi_bridge.robot_telemetry.monotonic')
    def test_one_request_per_field_and_timeout(self, clock):
        node = Mock(verified=('a', 10.), disconnected=Event())
        client = node.create_client.return_value
        client.call_async.return_value.done.return_value = False
        sampler = Telemetry(node, '/fixture')
        for clock.return_value in (10., 10.3):
            sampler.tick()
        self.assertEqual(client.call_async.call_count, len(FIELDS))
        clock.return_value = 10.7
        sampler.tick()
        self.assertEqual(client.remove_pending_request.call_count, len(FIELDS))
        self.assertFalse(sampler.snapshot(node.verified)['values'])

    @patch('hmi_bridge.robot_telemetry.monotonic')
    def test_one_late_reply_keeps_last_value_until_it_ages(self, clock):
        node = Mock(verified=('a', 10.), disconnected=Event())
        client = node.create_client.return_value
        sampler = Telemetry(node, '/fixture')
        clock.return_value = 10.
        sampler.tick()
        sampler.values['state'] = (10., 1)
        client.call_async.return_value.done.return_value = False
        for clock.return_value in (10.5, 11.):
            node.verified = ('a', clock.return_value)
            sampler.tick()
        self.assertEqual(sampler.snapshot(node.verified)['values'].get('state'), 1)  # 1.0 s old: still valid
        clock.return_value = node.verified = 11.2
        node.verified = ('a', 11.2)
        self.assertNotIn('state', sampler.snapshot(node.verified)['values'])  # older than 1.15 s


if __name__ == '__main__':
    unittest.main()
