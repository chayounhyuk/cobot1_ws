"""Exercise real ROS request classes with fake clients. No nodes or motion."""
from concurrent.futures import Future
from threading import Event, Lock
from time import monotonic
from unittest import TestCase, main
from unittest.mock import Mock, patch

from hmi_bridge.equipment import Equipment, SERVICES, HOME


class EquipmentTest(TestCase):
    def setUp(self):
        self.joints = [0.] * 6
        self.session = ('robot', monotonic())
        self.node = Mock(verified=self.session, sample=(monotonic(), self.joints, 'robot'),
                         stop_lock=Lock(), result_lock=Lock(), disconnected=Event(), restarted=None)
        self.node.pc_authority.return_value = True
        self.node.count_services.return_value = 1
        self.node.call.return_value = Mock(success=True, status=0)
        self.requests = []
        def send(req):
            self.requests.append(req)
            future = Future()
            future.set_result(Mock(success=True))
            return future
        self.node.create_client.return_value.call_async.side_effect = send
        self.eq = Equipment(self.node, '/dsr01/dsr_controller2')
        self.node.get_service_names_and_types_by_node.return_value = [(p, []) for p in self.eq.paths.values()]
        self.values = dict(mode=1, state=1, tcp=[300., -75., 310., 45., 90., 15.])
        self.node.call.return_value.task_pos_info = [Mock(data=self.values['tcp'])]
        thread = patch('hmi_bridge.equipment.Thread')
        thread.start()
        self.addCleanup(thread.stop)
        self.reach = patch('hmi_bridge.equipment.reachable_lift', return_value=100.)
        self.reach.start()
        self.addCleanup(self.reach.stop)
        lift = patch('hmi_bridge.equipment.HOME_LIFT', True)  # most tests below cover the optional lift stage
        lift.start()
        self.addCleanup(lift.stop)
        self.node.telemetry.snapshot.return_value = dict(values=self.values)

    def status(self):
        return self.eq.status(dict(telemetry=dict(values=self.values), ready=True, joints=self.joints,
                                   pcAuthority=True, disconnected=False, restarted=None), self.session)

    def command(self, action, value=None, result='accepted'):
        body = dict(token=self.status()['token'], action=action, value=value)
        self.assertEqual(self.eq.execute(body), result)
        self.assertEqual(self.eq.execute(body), 'stale')

    def test_modes_and_home(self):
        self.command('manual')
        self.assertEqual(self.requests[-1].robot_mode, 0)
        self.values['mode'] = 0
        self.command('home', result='blocked')
        self.command('auto')
        self.assertEqual(self.requests[-1].robot_mode, 1)
        self.values['mode'] = 1
        self.command('speed', 10)
        self.command('home', result='blocked')
        self.command('home_lift')
        req = self.requests[-1]
        self.assertIsInstance(req, SERVICES['lift'][1].Request)
        self.assertEqual((req.ref,req.mode,req.sync_type), (0,1,1))
        self.assertEqual(list(req.pos), [0.,0.,100.,0.,0.,0.])
        lift = self.eq.lift
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.command('home_lift',result='blocked')
        self.command('step',1,'blocked')
        self.values['state'] = 2
        self.values['tcp'][2] += 100
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.assertIs(self.requests[-1],req)
        self.values['state'] = 1
        self.assertEqual(self.eq.advance_lift(lift), 'accepted')
        self.assertEqual(self.eq.advance_lift(lift), 'stale')
        self.assertEqual(tuple(self.requests[-1].pos), HOME)
        self.assertEqual(self.requests[-1].sync_type, 1)
        self.command('step', 1, 'blocked')
        self.joints[2] = self.joints[4] = 45.
        self.assertEqual(self.status()['progress'], 75)
        self.joints[:] = HOME
        self.assertEqual(self.status()['progress'], 100)

    def start_lift(self):
        self.command('speed', 20)
        self.command('home_lift')
        lift = self.eq.lift
        self.values['state'] = 2
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.values['state'] = 1
        self.values['tcp'][2] += 100
        return lift

    def test_short_lift_and_timeout(self):
        lift = self.start_lift()
        self.values['tcp'][2] -= 5
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        lift.idle_since -= 4
        self.assertEqual(self.eq.advance_lift(lift), 'incomplete')
        self.assertEqual(len(self.requests), 2)

    def test_stop_during_lift(self):
        lift = self.start_lift()
        self.eq.begin_stop()
        self.eq.end_stop()
        self.assertEqual(self.eq.advance_lift(lift), 'stale')
        self.assertEqual(len(self.requests), 2)

    def test_lost_authority(self):
        lift = self.start_lift()
        self.node.pc_authority.return_value = False
        self.assertEqual(self.eq.advance_lift(lift), 'stale')
        self.assertEqual(len(self.requests), 2)

    def test_motion_still_active(self):
        lift = self.start_lift()
        self.node.call.return_value.status = 2
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.assertEqual(len(self.requests), 2)
        self.node.call.return_value.status = 0
        self.assertEqual(self.eq.advance_lift(lift), 'accepted')

    def test_lift_completes_while_state_stays_standby(self):
        # 2026-12-15 17:26: the real controller reported STANDBY for the whole ROS MoveLine.
        self.command('speed', 56)
        self.command('home_lift')
        lift = self.eq.lift
        self.node.call.return_value.status = 2
        self.values['tcp'][2] += 40
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.node.call.return_value.status = 0
        self.values['tcp'][2] += 60
        self.assertEqual(self.eq.advance_lift(lift), 'accepted')
        self.assertEqual(tuple(self.requests[-1].pos), HOME)
        self.assertEqual(self.status()['task'], 'HOME 2/2 · 관절 복귀')

    def test_lift_without_motion_reports_not_started(self):
        self.command('speed', 20)
        self.command('home_lift')
        lift = self.eq.lift
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        lift.idle_since -= 4
        self.assertEqual(self.eq.advance_lift(lift), 'not_started')

    def test_short_state_gap_keeps_speed_and_lift(self):
        lift = self.start_lift()
        self.values['tcp'][2] -= 50
        state = self.values.pop('state')
        info = self.status()
        self.assertNotIn('token', info)
        self.assertEqual((info['speed'], info['lifting']), (50, True))  # HOME runs at HOME_SPEED
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.values['state'] = state
        self.assertEqual(self.status()['speed'], 50)
        self.values.pop('state')
        self.status()
        self.eq.gap_since -= 2
        self.assertNotIn('speed', self.status())
        self.values['state'] = state
        self.assertIsNone(self.status()['speed'])

    def test_home_again_after_lift_runs_stage_two_only(self):
        lift = self.start_lift()
        self.node.call.return_value.status = 2  # stage 2 not sent yet
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.eq.raised = lift.xyz
        self.eq.lift = None
        self.node.call.return_value.status = 0
        self.node.call.return_value.task_pos_info = [Mock(data=list(self.values['tcp']))]
        self.command('home_lift')
        self.assertEqual(tuple(self.requests[-1].pos), HOME)
        self.assertEqual(sum(isinstance(r, SERVICES['lift'][1].Request) for r in self.requests), 1)

    def test_home_again_off_raised_position_lifts_next_time(self):
        lift = self.start_lift()
        self.eq.raised, self.eq.lift = lift.xyz, None
        self.node.call.return_value.task_pos_info = [Mock(data=[300., -75., 350., 45., 90., 15.])]
        self.values['tcp'] = [300., -75., 350., 45., 90., 15.]
        self.command('home_lift', result='blocked')
        self.assertIn('상승부터', self.status()['homeError'])
        self.assertIsNone(self.eq.raised)

    def test_lift_limited_to_reachable_distance(self):
        # 2026-12-15 17:43: +100 mm from [-10, 20, 26, 0, 134, -10] gave controller error 1206.
        self.reach.stop()
        self.joints[:] = [-10., 20., 26., 0., 134., -10.]
        self.command('speed', 17)
        self.command('home_lift')
        mm = self.requests[-1].pos[2]
        self.assertTrue(5 <= mm < 30, mm)
        self.assertEqual(self.eq.lift.xyz[2], self.values['tcp'][2] + mm)
        self.assertIn(f'{mm:.0f}mm', self.status()['task'])
        self.reach.start()

    def test_no_room_to_lift_goes_to_joint_return(self):
        self.eq.lift = None
        with patch('hmi_bridge.equipment.reachable_lift', return_value=2.):
            self.command('speed', 20)
            self.command('home_lift')
        self.assertEqual(tuple(self.requests[-1].pos), HOME)
        self.assertFalse(any(isinstance(r, SERVICES['lift'][1].Request) for r in self.requests))

    def test_home_goes_straight_without_lift(self):
        # User decision 2026-12-15: no +Z lift; one MoveJoint to HOME at 50%.
        with patch('hmi_bridge.equipment.HOME_LIFT', False):
            self.assertEqual(self.status()['homeMode'], 'joint')
            self.command('home_lift')
            req = self.requests[-1]
            self.assertIsInstance(req, SERVICES['move'][1].Request)
            self.assertEqual(tuple(req.pos), HOME)
            self.assertFalse(any(isinstance(r, SERVICES['lift'][1].Request) for r in self.requests))
            self.assertIsNone(self.eq.lift)
            self.assertEqual(self.status()['task'], 'HOME · 관절 복귀')
            self.assertEqual(self.eq.speed, 50)

    def test_home_one_press_sets_fixed_speed(self):
        self.assertIsNone(self.eq.speed)
        self.command('home_lift')
        speed = [c.args[1] for c in self.node.call.call_args_list if isinstance(c.args[1], SERVICES['speed'][1].Request)]
        self.assertEqual([r.speed for r in speed], [50])
        self.assertIsInstance(self.requests[-1], SERVICES['lift'][1].Request)
        self.assertEqual(self.eq.speed, 50)

    def test_manual_jog_hold_keepalive_release(self):
        # 2026-12-15: MoveJoint steps in manual mode did not move the robot; manual uses motion/jog.
        self.command('manual')
        self.values['mode'] = 0
        self.command('step', 1, 'blocked')
        self.command('home_lift', result='blocked')
        self.command('jog', -3, 'jogging')
        req = self.requests[-1]
        self.assertIsInstance(req, SERVICES['jog'][1].Request)
        self.assertEqual((req.jog_axis, req.move_reference, req.speed), (2, 0, -10.))
        self.assertEqual(self.status()['jog'], -3)
        self.assertEqual(self.eq.execute(dict(action='jog_keep', value=-3)), 'jogging')
        self.assertEqual(self.eq.execute(dict(action='jog_keep', value=3)), 'stale')
        self.command('jog', 1, 'blocked')  # one jog at a time
        self.assertEqual(self.eq.execute(dict(action='jog_stop')), 'jog_stopped')
        stops = [c.args[1] for c in self.node.call.call_args_list if isinstance(c.args[1], SERVICES['jog'][1].Request)]
        self.assertEqual({(r.jog_axis, r.speed) for r in stops}, {(a, 0.) for a in range(6)})
        self.assertIsNone(self.status()['jog'])
        self.assertEqual(self.eq.execute(dict(action='jog_keep', value=-3)), 'stale')

    def test_manual_speed_sets_jog_speed(self):
        self.values['mode'] = 0
        self.command('speed', 30)
        self.assertFalse(self.requests)  # no ChangeOperationSpeed in manual mode
        self.assertEqual(self.status()['speed'], 30)
        self.command('jog', 1, 'jogging')
        self.assertEqual(self.requests[-1].speed, 30.)

    def test_jog_watchdog_stops_without_keepalive(self):
        self.values['mode'] = 0
        self.command('jog', 2, 'jogging')
        jog = self.eq.jog
        jog.seen -= 1
        with patch('hmi_bridge.equipment.Event') as event:
            event.return_value.wait.return_value = False
            self.eq.watch_jog(jog)
        self.assertIsNone(self.eq.jog)
        self.assertIn('HMI 신호 끊김', self.status()['homeError'])
        self.assertTrue(any(isinstance(c.args[1], SERVICES['jog'][1].Request) and c.args[1].speed == 0.
                            for c in self.node.call.call_args_list))

    def test_jog_refused_at_joint_limit_and_in_auto(self):
        self.command('jog', 1, 'blocked')  # auto mode
        self.values['mode'] = 0
        self.joints[2] = 148.
        self.command('jog', 3, 'limit')
        self.command('jog', -3, 'jogging')

    def test_pause_own_move_while_state_standby(self):
        self.command('speed', 20)
        self.command('step', 1)
        self.node.call.return_value.status = 2
        self.command('pause')
        self.assertIsInstance(self.requests[-1], SERVICES['pause'][1].Request)

    def test_no_tcp_no_lift(self):
        self.command('speed', 20)
        self.values.pop('tcp')
        self.command('home_lift', result='stale')
        self.assertEqual(len(self.requests), 1)

    def test_position_changed_before_second_dispatch(self):
        lift = self.start_lift()
        self.node.call.return_value.task_pos_info = [Mock(data=[305.,-75.,410.,45.,90.,15.])]
        self.assertEqual(self.eq.advance_lift(lift), 'blocked')
        self.assertEqual(len(self.requests), 2)

    def test_paused_lift(self):
        lift = self.start_lift()
        self.values['state'] = 2
        self.node.call.return_value.status = 2
        self.command('pause')
        self.values['state'] = 1
        self.assertEqual(self.eq.advance_lift(lift), 'waiting')
        self.assertEqual(len(self.requests), 3)

    def test_no_status_poll(self):
        lift = self.start_lift()
        self.eq.last_status -= 3
        self.assertEqual(self.eq.advance_lift(lift), 'stale')
        self.assertEqual(len(self.requests), 2)

    def test_worker_cancels_on_timeout(self):
        lift = self.start_lift()
        lift.deadline = 0.
        self.eq.watch_lift(lift)
        self.assertFalse(self.status()['lifting'])
        self.assertIn('미진행', self.status()['homeError'])
        self.assertEqual(len(self.requests), 2)

    def test_worker_dispatches_once(self):
        lift = self.start_lift()
        self.eq.watch_lift(lift)
        self.assertEqual(tuple(self.requests[-1].pos), HOME)
        self.assertFalse(self.status()['lifting'])
        self.assertEqual(len(self.requests), 3)

    def test_steps(self):
        self.command('speed', 100)
        for n in range(6):
            for sign in (1,-1):
                self.command('step', sign*(n+1))
                self.joints[n] += sign
                self.assertEqual(list(self.requests[-1].pos), self.joints)
        self.assertIsNone(self.status()["target"])
        self.joints[2] = 150.
        self.command('step', 3, 'limit')

    def test_restart_without_speed_continues_stopped_motion(self):
        self.values['state'] = 2
        self.node.call.return_value.status = 2
        self.command('pause')
        self.assertIsNone(self.eq.speed)
        self.command('resume', result='resumed')
        self.assertIsInstance(self.requests[-1], SERVICES['resume'][1].Request)

    def test_pause_speed(self):
        self.command('speed', 0, 'held')
        self.command('step', 1, 'blocked')
        self.command('speed', 101, 'blocked')
        self.assertFalse(self.requests)
        self.command('speed', 1)
        self.values['state'] = 2
        self.node.call.return_value.status = 2
        self.command('speed', 0)
        self.assertIsInstance(self.requests[-1], SERVICES['pause'][1].Request)
        self.command('resume', result='blocked')
        self.command('speed', 30)
        self.command('resume', result='resumed')
        self.assertIsInstance(self.requests[-1], SERVICES['resume'][1].Request)
        self.command('pause')

    def test_pause_requires_busy(self):
        self.values['state'] = 2
        self.command('pause', result='motion_not_busy')
        self.node.call.return_value.success = False
        self.command('pause', result='motion_unavailable')
        self.assertFalse(self.requests)

    @patch('hmi_bridge.equipment.RESUME_CHECK_SECONDS', .03)
    def test_resume_without_busy_is_unconfirmed(self):
        self.command('speed', 20)
        self.values['state'] = 2
        self.node.call.return_value.status = 2
        self.command('pause')
        self.values['state'] = 1
        self.node.call.return_value.status = 0
        self.command('resume', result='resume_unconfirmed')
        self.assertIsInstance(self.requests[-1], SERVICES['resume'][1].Request)

    def test_stop_between_checks_and_dispatch(self):
        self.command('speed', 20)
        self.node.call.side_effect = lambda *_: (self.eq.begin_stop(), Mock(success=True, status=0))[1]
        self.command('step', 1, 'stale')
        self.assertNotIn('token', self.status())
        self.eq.end_stop()
        self.assertIsNone(self.status()['speed'])
        self.assertEqual(len(self.requests), 1)

    def test_interlocks(self):
        token = self.status()['token']
        self.eq.reset()
        self.assertEqual(self.eq.execute(dict(action='manual',token=token)), 'stale')
        self.node.pc_authority.return_value = False
        self.command('manual', result='stale')
        self.node.pc_authority.return_value = True
        self.node.stop_lock.acquire()
        self.assertNotIn('token', self.status())
        self.node.stop_lock.release()
        self.values['state'] = 6
        self.assertNotIn('token', self.status())
        self.assertFalse(self.requests)


if __name__ == '__main__':
    main()
