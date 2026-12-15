"""PyQt regression tests. No network, driver or command service required."""
import os
import sys
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import hmi
from PyQt5.QtWidgets import QPushButton
from PyQt5.QtWidgets import QPushButton


class StopUI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = hmi.QApplication.instance() or hmi.QApplication([])
        hmi.apply_theme(cls.app)

    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)
        self.enterContext(patch.object(hmi, 'DATA', self.path))
        self.calls = self.enterContext(patch.object(hmi.Transport, 'request'))
        self.w = hmi.Operator('real', 5189)
        self.addCleanup(self.w.close)
        self.w.show()
        self.app.processEvents()

    def test_stop_visible_and_fits_on_all_tabs(self):
        w = self.w
        stop = w.stop_button
        self.assertEqual(stop.text(), 'EMERGENCY STOP')
        for width, height in [(1180, 820), (800, 600), (1180, 820)]:
            w.resize(width, height)
            for index in range(w.tabs.count()):
                w.tabs.setCurrentIndex(index)
                self.app.processEvents()
                self.assertTrue(stop.isVisible())
                self.assertTrue(w.rect().contains(stop.geometry()))
                self.assertLess(stop.fontMetrics().horizontalAdvance(stop.text()), stop.width())
                self.assertLess(stop.fontMetrics().height(), stop.height())
                if width == 1180:
                    self.assertGreaterEqual(stop.font().pixelSize(), 50)

    def test_dashboard_equipment(self):
        w = self.w
        self.assertEqual(w.tabs.count(), 5)
        self.assertTrue(w.tabs.widget(0).isAncestorOf(w.timeline))
        w.tabs.setCurrentIndex(1)
        controls = {button.text() for button in w.tabs.widget(1).findChildren(QPushButton)}
        self.assertTrue({'STOP', 'START'} <= controls)
        self.assertNotIn('RESTART', controls)
        self.assertFalse({'모의 공정 일시정지', '모의 공정 재개'} & controls)
        eq = w.equipment
        self.assertFalse(eq.keys['home'].isEnabled())
        w.robot = dict(ready=True, pcAuthority=True, joints=[0.]*6, equipment=dict(token='sample',speed=25,homeMode='joint'),
                       telemetry=dict(values=dict(state=1, mode=1, tcp=[0.]*6, velocity=[3,4,0,0,0,2])))
        eq.speed.setValue(25)
        w.render_live()
        for label, value in zip(w.metrics, ('IDLE','5.0','2.0')):
            self.assertIn(value,label.text())
        self.assertEqual((eq.keys['auto'].text(), eq.keys['auto'].objectName()), ('자동', 'modeOn'))
        self.assertEqual((eq.keys['manual'].text(), eq.keys['manual'].objectName()), ('수동', 'modeOff'))
        self.calls.reset_mock()
        self.assertFalse(eq.keys[-6].isEnabled())  # + / − only jog in manual mode
        eq.keys['manual'].click()
        self.calls.assert_not_called()
        self.assertIsNotNone(eq.confirm)
        w.tabs.setCurrentIndex(0)
        self.assertIsNone(eq.confirm)
        w.robot = {}
        w.render_live()
        self.assertFalse(eq.keys['auto'].isEnabled())
        self.assertEqual((eq.keys['auto'].text(), eq.keys['auto'].objectName()), ('자동', ''))

    def test_home_explains_interlocks_and_expiry(self):
        w = self.w
        w.tabs.setCurrentIndex(1)
        panel = w.equipment
        home = panel.keys['home']
        w.robot = dict(ready=True, pcAuthority=None, joints=[0.]*6,
                       equipment=dict(reason='일반 오류'), telemetry=dict(values={}))
        self.calls.reset_mock()
        w.render_live()
        for text in ('PC 제어권 미확인', '상태 미확인', '자동 모드 미확인'):
            self.assertIn(text, panel.hint.text())
        home.click()
        self.calls.assert_not_called()
        w.robot.update(pcAuthority=True, equipment=dict(token='a', speed=0), telemetry=dict(values=dict(state=1,mode=1)))
        w.render_live()
        self.assertIn('0%', panel.hint.text())
        w.robot['equipment']['speed'] = None  # HOME sets its own 50%: no slider approval needed
        w.render_live()
        self.assertFalse(home.isEnabled())  # an older bridge could go straight to HOME
        w.robot['equipment']['homeMode'] = 'joint'
        w.render_live()
        self.assertFalse(home.isEnabled())
        w.robot['telemetry']['values']['tcp'] = [0.] * 6
        w.render_live()
        w.robot['equipment']['homeMode'] = 'lift'
        w.render_live()
        self.assertFalse(home.isEnabled())
        w.robot['equipment']['homeMode'] = 'joint'
        w.render_live()
        self.assertIn('상승 없이 관절', panel.hint.text())
        self.assertIn('50% 고정', panel.hint.text())
        w.robot['pcAuthority'] = False
        w.render_live()
        self.assertIn('미보유', panel.hint.text())
        home.click()
        self.calls.assert_not_called()

    def test_home_lift_only(self):
        w = self.w
        w.tabs.setCurrentIndex(1)
        panel = w.equipment
        w.robot = dict(ready=True, pcAuthority=True, joints=[0.]*6,
                       equipment=dict(token='a',speed=20,homeMode='joint'),
                       telemetry=dict(values=dict(state=1,mode=1,tcp=[0.]*6)))
        panel.speed.setValue(20)
        w.render_live()
        self.calls.reset_mock()
        panel.keys['home'].click()  # one press
        self.assertEqual(self.calls.call_args.args[2]['action'], 'home_lift')
        self.assertIn('속도 50%', w.local_events[0][-1])

    def click(self):
        self.w.stop_button.click()
        path, done, payload, key = self.calls.call_args.args
        self.assertEqual((path, payload), ('/api/doosan-real-stop/stop-all', {}))
        self.assertEqual(key, self.w.last_stop)
        return done, key

    def test_audit_and_restart(self):
        w = self.w
        done, key = self.click()
        row = dict(time='2026-12-14T05:00:00+00:00', stage='received', request=key)
        file = self.path / 'real-stop.jsonl'
        file.write_text(json.dumps(row))
        w.sync_history()
        with file.open('a') as stream:
            stream.write('\n' + json.dumps(dict(row, request='other')) + '\n')
        w.sync_history()
        w.robot = {'ready': True, 'restarted': key}
        w.render_live()
        done({'result': 'stopped'}, None)
        w.sync_history()
        self.assertIn('재이동', w.notice_title.text())
        self.assertIn('움직임 감지', w.result.text())
        entries = list(w.history.db.execute('SELECT detail FROM events WHERE request=?', (key,)))
        self.assertEqual(sum('브리지 수신' in text for text, in entries), 1)
        self.assertTrue(hmi.History(self.path).recent())

    def test_controller_alert_survives_reply_and_disconnect(self):
        w = self.w
        done, _ = self.click()
        w.robot = {'ready': True, 'telemetry': {'values': {'state': 6}}}
        w.render_live()
        done({'result': 'stopped'}, None)
        self.assertIn('비상정지', w.notice_title.text())
        w.notice.hide()
        w.robot = {}
        w.render_live()
        w.update_alerts()
        self.assertIn('마지막 수신 · 비상정지', w.warning.text())
        self.assertIn('미확인', w.live_summary.text())

    def test_manual_jog_stop_and_force_value(self):
        w = self.w
        w.tabs.setCurrentIndex(1)
        eq = w.equipment
        values = dict(state=1, mode=0, tcp=[0.]*6, wrench=[3., 4., 0., 0., 0., 0.])
        w.robot = dict(ready=True, pcAuthority=True, joints=[0.]*6, equipment=dict(token='t', speed=None, homeMode='joint'),
                       telemetry=dict(values=values))
        w.render_live()
        self.assertTrue(eq.keys[1].isEnabled() and eq.keys[-6].isEnabled())
        self.assertFalse(eq.keys['home'].isEnabled())
        self.assertTrue(eq.apply.isEnabled())  # manual: slider sets the jog speed
        self.assertIn('수동 모드', eq.hint.text())
        self.assertEqual(w.force.samples[-1], 5.)
        self.assertEqual(w.force.unit, 'N')
        self.assertFalse(eq.keys['pause'].isEnabled())
        values['mode'] = 1
        w.robot['equipment'].update(speed=20, target=[1., 0., 0., 0., 0., 0.])
        w.render_live()
        self.assertTrue(eq.keys['pause'].isEnabled())  # own move while the controller still says STANDBY

    def test_manual_jog_while_held(self):
        w = self.w
        w.tabs.setCurrentIndex(1)
        eq = w.equipment
        w.robot = dict(ready=True, pcAuthority=True, joints=[0., 0., 90., 0., 90., 0.],
                       equipment=dict(token='t', speed=None, homeMode='joint', jogSpeed=10),
                       telemetry=dict(values=dict(state=1, mode=0, tcp=[0.]*6)))
        w.render_live()
        self.assertIn('누르는 동안 이동 · 조그 10% (기본값', eq.hint.text())
        self.calls.reset_mock()
        eq.keys[-2].pressed.emit()
        self.assertEqual(self.calls.call_args.args[2], dict(action='jog', value=-2, token='t'))
        self.calls.call_args.args[1]({'result': 'jogging'}, None)
        w.robot['telemetry']['values']['state'] = 2
        w.robot['equipment']['jog'] = -2
        w.render_live()
        self.assertTrue(eq.keys[-2].isEnabled())  # the held key stays live while the robot moves
        self.assertFalse(eq.keys[3].isEnabled())
        eq.keep_jog()
        self.assertEqual(self.calls.call_args.args[2], dict(action='jog_keep', value=-2))
        eq.keys[-2].released.emit()
        self.assertEqual(self.calls.call_args.args[2], dict(action='jog_stop', value=None))
        self.assertIsNone(eq.jogging)
        self.assertFalse(eq.jog_clock.isActive())
        self.calls.call_args.args[1]({'result': 'jog_stopped'}, None)
        self.assertIn('조그 정지 확인', w.local_events[0][-1])

    def test_restart_after_stop_explains_missing_speed(self):
        # 2026-12-15 17:58: STOP accepted with no approved speed, so RESTART stayed grey without a reason.
        w = self.w
        w.tabs.setCurrentIndex(1)
        eq = w.equipment
        w.robot = dict(ready=True, pcAuthority=True, joints=[0.]*6, equipment=dict(token='t', speed=None, paused=True, homeMode='joint'),
                       telemetry=dict(values=dict(state=1, mode=1, tcp=[0.]*6)))
        w.render_live()
        self.assertTrue(eq.keys['resume'].isEnabled())  # continues the team's motion as it was
        self.assertIn('원래 속도로 이어서', eq.hint.text())
        w.robot['equipment']['speed'] = 0  # operator hold
        w.render_live()
        self.assertFalse(eq.keys['resume'].isEnabled())
        self.assertIn('0% 적용', eq.hint.text())

    def test_simulation_previews_without_commands(self):
        import preview
        w = self.w
        w.tabs.setCurrentIndex(1)
        eq = w.equipment
        joints = [0., 0., 90., 0., 90., 0.]
        w.robot = dict(ready=True, pcAuthority=True, joints=list(joints), equipment=dict(token='t', speed=20, homeMode='joint'),
                       telemetry=dict(values=dict(state=1, mode=1, tcp=[0.]*6)))
        eq.speed.setValue(20)
        w.render_live()
        self.assertFalse(w.joints.isVisible())
        self.calls.reset_mock()
        eq.sim_key.click()
        self.assertEqual(eq.sim, tuple(joints))
        eq.keys[1].click()
        eq.keys[-3].click()
        self.assertEqual(eq.sim, (1., 0., 89., 0., 90., 0.))
        self.assertIn('1.00°', eq.angles[0].text())
        eq.keys['home'].click()
        self.assertTrue(eq.sim_path)
        while eq.sim_path:
            eq.animate()
        self.assertEqual(tuple(round(a, 6) for a in eq.sim), preview.HOME)
        self.assertIn('재생 완료', eq.hint.text())
        w.robot['joints'] = [-18.73, 52.98, 31.0, 52.82, 103.18, 45.3]
        eq.reset_sim()
        eq.keys['home'].click()
        self.assertTrue(eq.sim_path)
        self.assertIn('HOME · 관절', eq.sim_path[0][1])
        eq.sim_clock.stop()
        eq.sim_path = []
        self.calls.assert_not_called()
        eq.sim_key.click()
        self.assertIsNone(eq.sim)
        eq.keys[1].click()
        self.calls.assert_not_called()  # back to real in auto mode: + / − send nothing

    def test_orders_start_without_overlay(self):
        # User decision 2026-12-15: no START overlay; REAL orders start cooking on arrival again.
        w = self.w
        self.assertFalse(hasattr(w, 'start_key'))
        order = dict(id='A-001', menu='오리지널 타코야키 ×1', amount=6500, state='queue', stage='',
                     percent=0, remaining=None)
        w.render_state(dict(status='대기', sensor={}, orders=[order], tracks=[], joints=None,
                            state=dict(mode='idle', operatingMode='auto', sec=0, speed=1, alarms=[], logs=[])))
        self.assertFalse([b for b in w.findChildren(QPushButton) if b.text().startswith('START\n')])

    def test_delayed_reply_and_failure(self):
        first, _ = self.click()
        second, _ = self.click()
        second({}, 'timeout')
        first({'result': 'stopped'}, None)
        self.assertIn('미확인', self.w.result.text())
        self.assertNotIn('비상정지', self.w.notice_title.text())

    def test_independent_device_results(self):
        done, _ = self.click()
        done({'result': 'unavailable', 'gripper': 'acknowledged'}, None)
        self.assertIn('M0609  미전송', self.w.result.text())
        self.assertIn('RG2  정지 쓰기 응답 수신 · 실제 정지 미확인', self.w.result.text())


if __name__ == '__main__':
    unittest.main()
