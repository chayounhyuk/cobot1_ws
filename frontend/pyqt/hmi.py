import argparse
from pathlib import Path
from PyQt5.QtGui import QFont
import sys
import time
import uuid
from collections import deque
from datetime import datetime
from functools import partial
from math import degrees, hypot, isfinite
from telemetry import STATES, COLLISIONS, summary, vector, rates, operating_state
from equipment_panel import EquipmentPanel

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QTabWidget,
                             QComboBox, QDoubleSpinBox, QGridLayout, QSlider, QScrollArea,
                             QMessageBox, QProgressBar)

from panels import StopButton, Table, Plot, Timeline, button, row, page
from mesh_view import robot_view
from transport import Transport
from stop_history import DATA, History, NORMAL

PORTS = {'mock': 5173, 'virtual': 5187, 'real': 5189}
AXES = ['x', 'y', 'z', 'rx', 'ry', 'rz']


def timer(parent, interval, callback):
    clock = QTimer(parent)
    clock.timeout.connect(callback)
    clock.start(interval)
    return clock


class Operator(QWidget):
    def __init__(self, mode, port):
        super().__init__()
        self.mode = mode
        self.api = Transport(f'http://127.0.0.1:{port}', self)
        self.waiting = set()
        self.local_events = deque(maxlen=250)
        self.history = History(DATA) if mode == 'real' else None
        self.restart_key = None
        self.last_alert = None
        self.last_connection = {}
        self.last_joint_time = None
        self.last_state_time = None
        self.error_alert = None
        if self.history:
            self.local_events.extend(self.history.recent())
        self.failures = deque(maxlen=100)
        self.jog = None
        self.last_stop = None
        self.seen_errors = deque(maxlen=100)
        self.last_state = None
        self.robot = {}
        self.state = {}
        self.online = False
        self.pose = {}
        self.setWindowTitle('ROBOT KITCHEN · PyQt 운영자 HMI · ' + mode.upper())
        self.resize(1180, 820)
        main = QVBoxLayout(self)
        self.link = QLabel('주문 서버 연결 중')
        self.source = QLabel('ROS 수신 대기' if mode != 'mock' else '모의 장비')
        main.setSpacing(5)
        brand = QLabel('ROBOT KITCHEN    /    ' + mode.upper())
        brand.setObjectName('brand')
        brand.setWordWrap(True)
        header = QHBoxLayout()
        info = QVBoxLayout()
        info.addWidget(brand)
        self.link.setWordWrap(True)
        self.source.setWordWrap(True)
        info.addLayout(row(self.link, self.source))
        header.addLayout(info, 9)
        if mode == 'real':
            self.stop_button = StopButton(self.stop)
        else:
            self.stop_button = button('모의 비상정지', self.stop)
            self.stop_button.setObjectName('stop')
            self.stop_button.setMinimumHeight(56)
        header.addWidget(self.stop_button, 11 if mode == 'real' else 4)
        main.addLayout(header)
        self.warning = QLabel()
        self.warning.setObjectName('warning')
        self.warning.setWordWrap(True)
        main.addWidget(self.warning)
        if mode == 'real':
            self.live_summary = QLabel(summary({}))
            self.live_summary.setWordWrap(True)
            self.live_summary.setObjectName('liveSummary')
            main.addWidget(self.live_summary)
            self.gripper_status = QLabel('RG2 정지 서비스 미확인')
            self.state_status = QLabel('상태 수신 대기')
            self.estop_status = QLabel('비상정지 미확인')
            self.authority = QLabel('● 제어권 미확인')
            self.authority.setToolTip('PC 미보유 시 다른 장치의 보유 여부는 확인할 수 없습니다.')
            self.runner_status = QLabel('시험 실행기 · 종료 보고 대기')
            self.runner_status.setTextFormat(Qt.PlainText)
            self.runner_status.setWordWrap(True)
            self.runner_status.hide()
            for label in (self.state_status, self.gripper_status, self.estop_status, self.authority):
                label.setWordWrap(True)
            main.addLayout(row(self.state_status, self.gripper_status, self.estop_status, self.authority))
            main.addWidget(self.runner_status)
            self.error_ack = button('오류 수신 확인', self.ack_error)
            self.error_ack.hide()
            main.addWidget(self.error_ack)
        self.result = QLabel('운영 명령 대기')
        self.result.setWordWrap(True)
        main.addWidget(self.result)
        self.tabs = QTabWidget()
        pages = QScrollArea()
        pages.setFrameShape(QScrollArea.NoFrame)
        pages.setWidgetResizable(True)
        pages.setWidget(self.tabs)
        self.tabs.setMinimumHeight(500)
        main.addWidget(pages, 1)
        dashboard = page(self.tabs, '통합 관제')
        self.metrics = []
        for title in ('MODE', 'LINEAR · mm/s', 'ANGULAR · °/s'):
            label = QLabel(title + '    —')
            label.setAlignment(Qt.AlignCenter)
            label.setObjectName('metric')
            label.setWordWrap(True)
            self.metrics.append(label)
        dashboard.addLayout(row(*self.metrics))
        if mode == 'real':
            self.task_progress = QProgressBar()
            self.task_progress.setToolTip('브리지에서 승인된 HOME / 관절 명령의 최대 잔여 각도 기준')
            self.task_progress.setFormat('실기 HMI 이동 · 수신 대기')
            self.task_progress.setValue(0)
            dashboard.addWidget(self.task_progress)
        self.summary = QLabel('모의 주문 수신 대기')
        self.summary.setWordWrap(True)
        dashboard.addWidget(self.summary)
        self.progress = QProgressBar()
        dashboard.addWidget(self.progress)
        self.orders = Table(['주문번호', '주문 내역', '금액', '상태', '공정', '진행', '예상 잔여'], 1)
        dashboard.addWidget(self.orders, 2)
        legend = QLabel('모의 작업 간트차트 (초)     파랑  로봇팔     주황  가열     옅은 색  예정     녹색 선  현재')
        legend.setWordWrap(True)
        dashboard.addWidget(legend)
        self.timeline = Timeline()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.timeline)
        dashboard.addWidget(scroll, 3)
        self.make_monitor()
        sensors = page(self.tabs, '통신 · 센서')
        self.channel = QLabel()
        self.sensor = QLabel()
        self.sensor.setWordWrap(True)
        self.channel.setWordWrap(True)
        sensors.addWidget(self.channel)
        self.latency = Plot('주문 API 왕복 지연 (ms) · 최근 100회')
        sensors.addWidget(self.latency)
        sensors.addWidget(self.sensor)
        self.force = Plot('TCP 외력 크기 (N)' if mode == 'real' else '모의 힘 (N)', 'N')
        sensors.addWidget(self.force)
        if mode == 'real':
            self.live_speed = Plot('TCP 선속도 (mm/s)')
            sensors.addWidget(self.live_speed)
            self.sensor.setText('실기 센서 수신 대기')
            sensors.addLayout(row(QLabel('거리 센서 · 별도 장치 신호 필요'),
                                  button('현재 수신값 기록', self.record_sensors)))
        else:
            sensors.addWidget(button('모의 센서값 기록', partial(self.command, 'sample')))
        logs = page(self.tabs, '알람 · 이력')
        self.alarms = Table(['ID', '발생', '주문', '모의 알람', '처리 상태'], 3)
        self.alarms.setSelectionMode(Table.SingleSelection)
        logs.addWidget(self.alarms)
        self.level = QComboBox()
        self.level.addItems(['전체', 'INFO', 'WARN', 'ERROR'])
        self.category = QComboBox()
        self.category.addItems(['전체 범위', 'command', 'sensor', 'system', 'process', 'order', 'robot'])
        logs.addLayout(row(button('선택 알람 확인', self.ack), self.level, self.category))
        self.logs = Table(['시각', '수준', '범위', '주문', '내용'], 4)
        logs.addWidget(self.logs, 2)
        self.level.currentIndexChanged.connect(self.show_logs)
        self.category.currentIndexChanged.connect(self.show_logs)
        settings = page(self.tabs, '모의 설정')
        settings.addWidget(QLabel('웹 주문과 연결된 모의 공정 설정'))
        for text, cmd in [('모의 비상정지', 'emergency'), ('충돌 감지', 'collision'), ('속도 제한 50%', 'limit')]:
            settings.addLayout(row(QLabel(text), button('적용', partial(self.command, cmd, enabled=True)),
                                   button('해제', partial(self.command, cmd, enabled=False))))
        settings.addLayout(row(*(button(label, partial(self.command, 'fault', fault=fault)) for label, fault in
                                [('통신 장애', 'offline'), ('로봇 오류', 'error'), ('장애 복구', None)])))
        settings.addLayout(row(*(button(f'시간 {speed}×', partial(self.command, 'speed', speed=speed)) for speed in (1, 2, 4))))
        settings.addWidget(button('모의 주문과 이력 초기화', self.reset))
        settings.addStretch()
        if mode == 'real':
            self.tabs.setCurrentIndex(0)
            self.notice = QWidget(self.tabs)
            self.notice.setObjectName('notice')
            box = QVBoxLayout(self.notice)
            self.notice_title = QLabel()
            self.notice_title.setObjectName('noticeTitle')
            self.notice_detail = QLabel()
            self.notice_detail.setWordWrap(True)
            box.addWidget(self.notice_title)
            box.addWidget(self.notice_detail)
            box.addWidget(button('창 닫기 · 장비 상태 유지', self.notice.hide))
            self.notice.hide()
            timer(self, 250, self.sync_history)
        self.tabs.currentChanged.connect(self.release)
        self.hold = timer(self, 180, self.keep)
        timer(self, 350, self.poll)
        if mode != 'mock':
            timer(self, 300, self.poll_robot)
            self.poll_robot()
        self.poll()

    def make_monitor(self):
        panel = page(self.tabs, '장비 · 제어')
        self.process_keys = []
        if self.mode != 'real':
            for label, command in [('일시정지', 'pause'), ('재개', 'resume')]:
                key = button('모의 공정 ' + label, partial(self.command, command))
                key.setEnabled(False)
                self.process_keys.append(key)
            panel.addLayout(row(*self.process_keys))
        if self.mode == 'real':
            area = QScrollArea()
            area.setWidgetResizable(True)
            contents = QWidget()
            layout = QHBoxLayout(contents)
            panel.addWidget(area)
            area.setWidget(contents)
            panel = QVBoxLayout()
            layout.addLayout(panel, 3)
            self.equipment = EquipmentPanel(self)
            layout.addWidget(self.equipment, 2)
        self.joints = QLabel('관절값 수신 대기')
        self.joints.setWordWrap(True)
        panel.addWidget(self.joints)
        if self.mode == 'real':
            self.joints.hide()  # the equipment panel lists each joint beside its +/- keys
        self.view = robot_view()
        panel.addWidget(self.view, 1)
        if self.mode == 'real':
            self.live_tcp = QLabel('TCP 수신 대기')
            self.live_tcp.setWordWrap(True)
            panel.addWidget(self.live_tcp)
            self.live_error = QLabel('최근 컨트롤러 오류 · 수신 이력 없음')
            self.live_error.setTextFormat(Qt.PlainText)
            self.live_error.setWordWrap(True)
            panel.addWidget(self.live_error)
            note = QLabel('0%는 신규 이동 차단 · 이동 중 일시정지 요청  |  외부 프로그램 별도 관리')
            note.setWordWrap(True)
            panel.addWidget(note)
            return
        self.rate_plot = Plot('모의 TCP 선속도 (mm/s)') if self.mode == 'mock' else None
        if self.rate_plot:
            panel.addWidget(self.rate_plot)
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(10, 100)
        self.speed.setValue(40)
        self.speed_label = QLabel('40%')
        self.speed.valueChanged.connect(lambda v: self.speed_label.setText(f'{v}%'))
        panel.addLayout(row(QLabel('모의 속도'), self.speed, self.speed_label))
        if self.mode == 'virtual':
            self.virtual_buttons = {}
            for cmd, text in [('move', '가상 J1 이동'), ('home', '가상 홈'), ('open', 'RG2 열기'), ('close', 'RG2 닫기')]:
                self.virtual_buttons[cmd] = button(text, partial(self.virtual, cmd))
            panel.addLayout(row(*self.virtual_buttons.values()))
        else:
            self.speed.sliderReleased.connect(lambda: self.command('motion-speed', percent=self.speed.value()))
            panel.addLayout(row(button('자동', partial(self.command, 'operating-mode', mode='auto')),
                                 button('수동', partial(self.command, 'operating-mode', mode='manual')),
                                 button('모의 이동 중지', partial(self.command, 'arm-stop'))))
        self.manual = QWidget()
        grid = QGridLayout(self.manual)
        grid.setSpacing(4)
        grid.setContentsMargins(0, 0, 0, 0)
        self.fields = {}
        self.current = {}
        for column, axis in enumerate(AXES):
            grid.addWidget(QLabel(axis.upper() + (' °' if axis.startswith('r') else ' mm')), 0, column)
            self.current[axis] = QLabel()
            grid.addWidget(self.current[axis], 1, column)
            field = QDoubleSpinBox()
            field.setRange(-2000, 2000)
            self.fields[axis] = field
            grid.addWidget(field, 2, column)
            if self.mode == 'virtual':
                continue
            for line, direction in [(3, 1), (4, -1)]:
                key = button(axis.upper() + (' +' if direction > 0 else ' −'), lambda: None)
                key.pressed.connect(partial(self.press, axis, direction))
                key.released.connect(self.release)
                grid.addWidget(key, line, column)
        grid.addWidget(button('현재값 복사', self.copy_pose), 5, 0, 1, 2)
        grid.addWidget(button('목표 이동', self.target), 5, 2, 1, 2)
        if self.mode == 'mock':
            grid.addWidget(button('모의 홈', partial(self.command, 'arm-home')), 5, 4, 1, 2)
        panel.addWidget(self.manual)
        self.manual.setEnabled(False)

    def copy_pose(self):
        for axis, value in self.pose.items():
            self.fields[axis].setValue(value)

    def target(self):
        target = {axis: field.value() for axis, field in self.fields.items()}
        if self.mode == 'mock':
            self.command('arm-move', target=target)
            return
        self.calculate_virtual(target)

    def calculate_virtual(self, target=None):
        joints = self.robot.get('joints')
        if not joints:
            return
        def done(data, error):
            if error:
                self.result.setText(error)
            elif target is not None:
                if self.manual.isEnabled() and self.robot.get('joints') == joints:
                    self.virtual('move', data['goal'])
                else:
                    self.result.setText('가상 상태가 변경되어 목표를 확인해야 합니다.')
            else:
                self.update_pose(data['pose'])
        self.api.request('/api/kitchen/virtual-pose', done, {'joints': joints, 'target': target})

    def update_pose(self, pose):
        first = not self.pose
        self.pose = pose
        for axis, value in pose.items():
            self.current[axis].setText(f'{value:.2f}')
        if first:
            self.copy_pose()

    def press(self, axis, direction):
        self.release()
        self.jog = uuid.uuid4().hex
        self.command('arm-jog', token=self.jog, axis=axis, direction=direction, frame='base')

    def keep(self):
        if self.jog and self.isActiveWindow() and self.online:
            self.command('arm-keep', token=self.jog)
        else:
            self.release()

    def release(self):
        if self.jog:
            token, self.jog = self.jog, None
            self.command('arm-release', token=token)

    def closeEvent(self, event):
        self.release()
        for clock in self.findChildren(QTimer):
            clock.stop()
        if self.history:
            self.sync_history()
            if self.history.db:
                self.history.db.close()
        self.api.shutdown()
        event.accept()

    def reset(self):
        if QMessageBox.question(self, '데모 초기화', '공유 모의 주문과 이력을 삭제할까요?',
                                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes:
            self.command('reset')

    def ack(self):
        item = self.alarms.item(self.alarms.currentRow(), 0)
        if item:
            self.command('ack', id=int(item.text()))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'notice'):
            self.center_notice()

    def center_notice(self):
        width = min(500, self.tabs.width()-16)
        self.notice.resize(width, self.notice.sizeHint().height())
        self.notice.move((self.tabs.width()-width)//2, (self.tabs.height()-self.notice.height())//2)

    def notify_operator(self, title, detail):
        self.notice_title.setText(title)
        self.notice_detail.setText(time.strftime('%H:%M:%S') + '   ·   ' + detail)
        self.center_notice()
        self.notice.show()
        self.notice.raise_()

    def sync_history(self):
        for stage, key, stamp, detail in self.history.stages():
            if stage == 'runner_shutdown' and key == self.last_stop:
                self.runner_status.setText(detail + ' · ' + key[:8])
            self.event_log(detail + ' · ' + key[:8],
                           'INFO' if stage in NORMAL else 'ERROR', key, stamp)
        self.history.flush()
        self.update_alerts()

    def event_log(self, text, level='INFO', key='', stamp=None):
        if self.history:
            entry = self.history.append(text, level, key, stamp)
        else:
            entry = (datetime.now().isoformat(timespec='seconds'), level, 'robot', '', text)
        self.local_events.appendleft(entry)
        self.show_logs()

    def show_logs(self):
        events = list(self.local_events)
        for item in self.state.get('logs', []):
            stamp = datetime.fromisoformat(item['time']).astimezone().isoformat(timespec='seconds')[:19]
            events.append((stamp, {'warn':'WARN', 'error':'ERROR'}.get(item['kind'], 'INFO'),
                           item['scope'], item.get('orderId') or '', item['text']))
        events.sort(key=lambda entry: entry[0], reverse=True)
        self.logs.fill([entry for entry in events
                        if (not self.level.currentIndex() or entry[1] == self.level.currentText())
                        and (not self.category.currentIndex() or entry[2] == self.category.currentText())])

    def command(self, kind, **args):
        def done(data, error):
            if error or 'snapshot' not in data:
                self.result.setText(error or '공정 응답 미확인')
                self.event_log(self.result.text(), 'ERROR')
            elif kind != 'arm-keep':
                self.poll()
        self.api.request('/api/kitchen', done, {'action':'command', 'command':{'type':kind, **args}})

    def virtual(self, action, goal=None):
        def done(data, error):
            text = error or '가상 명령 응답 · ' + action
            self.result.setText(text)
            self.event_log(text, 'ERROR' if error else 'INFO')
        payload = {'speed': self.speed.value()}
        if goal:
            payload['joints'] = goal
        self.api.request('/api/doosan-virtual/' + action, done, payload, timeout=5000)

    def record_sensors(self, key='', phase='수동'):
        values = self.robot.get('telemetry', {}).get('values', {})
        if not self.robot.get('ready') or not values:
            self.event_log(phase + ' · 실기 센서 미수신', 'WARN', key)
            return
        prefix = (key[:8] + ' · ') if key else ''
        details = [phase, rates(values), 'TCP ' + vector(values, 'tcp'),
                   '힘·모멘트 ' + vector(values, 'wrench'),
                   '관절 토크 ' + vector(values, 'torque'), '외부 토크 ' + vector(values, 'external')]
        self.event_log(prefix + '화면 수신값 · ' + ' | '.join(details), key=key)

    def stop(self):
        if self.mode != 'real':
            if self.mode == 'virtual':
                self.virtual('stop')
            self.command('emergency', enabled=True)
            return
        key = str(uuid.uuid4())
        self.equipment.cancel()
        self.last_stop = key
        self.runner_status.setText('시험 실행기 종료 미확인 · ' + key[:8])
        self.runner_status.show()
        self.result.setText('M0609 · RG2 정지 요청 중 · ' + key[:8])
        self.history.keys.append(key)
        def done(data, error):
            messages = {'stopped':'요청 후 정지값 관측', 'rejected':'정지 요청 거부',
                        'unavailable':'미전송 · 대상 확인 필요', 'busy':'이전 요청 처리 중 · 이번 요청 미전송'}
            arm = data.get('result') if not error else None
            gripper = data.get('gripper') if not error else None
            arm_text = messages.get(arm, '정지 미확인 · 현장 확인')
            if self.restart_key == key:
                arm_text = '정지 관측 후 움직임 감지 · 현장 확인'
            gripper_text = {
                'acknowledged': '정지 쓰기 응답 수신 · 실제 정지 미확인',
                'rejected': '정지 쓰기 실패',
                'unavailable': '미전송 · 정지 서비스 확인 필요',
                'busy': '이전 요청 처리 중 · 이번 요청 미전송',
            }.get(gripper, '정지 응답 미확인')
            text = f'M0609  {arm_text}   |   RG2  {gripper_text}   ·   {key[:8]}'
            level = 'INFO' if arm == 'stopped' and gripper == 'acknowledged' and self.restart_key != key else 'ERROR'
            self.event_log(text, level, key)
            self.record_sensors(key, '응답 시점')
            if self.last_stop == key:
                self.result.setText(text)
                if not self.last_alert and self.restart_key != key and (arm == 'stopped' or not self.restart_key):
                    self.notify_operator(
                        '실기 정지 요청 결과',
                        f'M0609  {arm_text}\nRG2  {gripper_text}\n요청 {key[:8]}')
        self.api.request('/api/doosan-real-stop/stop-all', done, {}, key, timeout=6500)
        self.event_log(self.result.text(), key=key)
        self.record_sensors(key, '요청 시점')

    def poll_robot(self):
        if 'robot' in self.waiting:
            return
        self.waiting.add('robot')
        real = self.mode == 'real'
        def done(data, error):
            self.waiting.discard('robot')
            self.robot = {} if error else data
            joints = self.robot.get('joints')
            valid = (isinstance(joints, list) and len(joints) == 6
                     and all(isinstance(j, (float, int)) and isfinite(j) for j in joints))
            if real:
                valid = valid and data.get('ready') and not data.get('disconnected')
                self.render_live()
            if valid:
                self.last_joint_time = time.strftime('%H:%M:%S')
                self.source.setText('● ROS 2 관절 수신  ' + self.last_joint_time)
                self.update_arm(joints if real else list(map(degrees, joints)))
                if not real:
                    self.calculate_virtual()
                    self.source.setText(f"가상 ROS 2 · 상태 {data.get('state')} · RG2 {data.get('finger')}")
            else:
                last = ' · 마지막 ' + self.last_joint_time if self.last_joint_time else ''
                self.source.setText('● 관절 미수신' + last)
                self.view.set_joints(None, True)
                self.joints.setText('수신 대기 · 표시된 자세는 마지막 수신값')
                self.joints.show()
            if real:
                self.track_link('관절', bool(valid), self.source)
            self.update_alerts()
        path = '/api/doosan-real-stop/status' if real else '/api/doosan-virtual/status'
        self.api.request(path, done, timeout=1500)

    def track_link(self, name, connected, label):
        label.setStyleSheet('color:#006950' if connected else 'color:#874200')
        previous = self.last_connection.get(name)
        if previous == connected:
            return
        self.last_connection[name] = connected
        status = '복구' if previous is False else '연결'
        self.event_log(name + (' ' + status if connected else ' 수신 미확인'),
                       'INFO' if connected else 'WARN')

    def ack_error(self):
        self.event_log('오류 수신 확인 · ' + self.error_alert)
        self.error_alert = None
        self.error_ack.hide()
        self.update_alerts()

    def render_authority(self):
        value = self.robot.get('pcAuthority')
        if not self.robot.get('ready') or self.robot.get('disconnected') or type(value) is not bool:
            value = None
        text, color = {
            True: ('제어권 PC 보유', '#006950'),
            False: ('제어권 PC 미보유', '#ae1025'),
            None: ('제어권 미확인', '#874200'),
        }[value]
        if self.authority.text() != '● ' + text:
            self.event_log(text, 'INFO' if value else 'WARN')
            self.authority.setText('● ' + text)
        self.authority.setStyleSheet('color:' + color)

    def render_metrics(self, mode, linear, angular):
        for label, title, value in zip(self.metrics, ('MODE', 'LINEAR · mm/s', 'ANGULAR · °/s'),
                                       (mode, linear, angular)):
            label.setText(title + '    ' + str(value))

    def render_live(self):
        telemetry = self.robot.get('telemetry', {})
        available = self.robot.get('ready') and not self.robot.get('disconnected')
        values = telemetry.get('values', {}) if available else {}
        state = values.get('state')
        if state is not None:
            self.last_state_time = time.strftime('%H:%M:%S')
        stamp = self.last_state_time or '—'
        self.state_status.setText(('● 상태 수신 ' if state is not None else '● 상태 미수신 · 마지막 ') + stamp)
        self.track_link('운전 상태', state is not None, self.state_status)
        gripper = bool(self.robot.get('gripperStopReady'))
        self.gripper_status.setText('● RG2 정지 서비스 ' + ('연결' if gripper else '미확인'))
        self.track_link('RG2 정지 서비스', gripper, self.gripper_status)
        estop = '감지' if state == 6 else '미감지' if state in STATES else '미확인'
        self.estop_status.setText('컨트롤러 비상정지 ' + estop)
        self.estop_status.setStyleSheet('color:#ae1025;font-weight:bold' if state == 6 else '')
        self.render_authority()
        self.equipment.refresh()
        eq = self.robot.get('equipment', {}) if available else {}
        name = eq.get('task')
        self.task_progress.setValue(eq.get('progress', 0))
        activity = ('일시정지 승인' if eq.get('paused') else '목표 도달 관측' if eq.get('progress') == 100
                    else 'TCP 위치 기준' if eq.get('lifting') else '관절각 기준')
        self.task_progress.setFormat(f'실기 HMI 이동 · {name} · {activity}   %p%' if name else
                                     '실기 HMI 이동 · ' + ('기록 없음' if eq.get('token') else '미확인'))
        velocity = values.get('velocity')
        self.render_metrics(operating_state(values),
                            f'{hypot(*velocity[:3]):.1f}' if velocity else '미확인',
                            f'{hypot(*velocity[3:]):.1f}' if velocity else '미확인')
        self.live_summary.setText(summary(values))
        self.live_tcp.setText(
            'TCP · 베이스 X Y Z (mm) / A B C (°)     ' + vector(values, 'tcp') +
            '\n' + rates(values) +
            '\nTCP 속도 성분 (mm/s · °/s)     ' + vector(values, 'velocity'))
        self.sensor.setText(
            '실기 · 힘 XYZ (N) / 모멘트 XYZ (N·m)     ' + vector(values, 'wrench') +
            '\n관절 토크 J1–J6 (N·m)     ' + vector(values, 'torque') +
            '\n외부 토크 J1–J6 (N·m)     ' + vector(values, 'external'))
        if values.get('velocity'):
            self.live_speed.add(hypot(*values['velocity'][:3]))
        else:
            self.live_speed.samples.clear()
            self.live_speed.update()
        if values.get('wrench'):
            self.force.add(hypot(*values['wrench'][:3]))
        else:
            self.force.samples.clear()
            self.force.update()
        restarted = self.robot.get('restarted')
        if restarted and restarted != self.restart_key:
            text = '정지 관측 후 움직임 감지 · ' + restarted[:8]
            self.result.setText(text)
            self.event_log(text, 'ERROR', restarted)
            if values.get('state') not in (5, 6, 9):
                self.notify_operator('재이동 감지', text + ' · 현장 확인 필요')
        if self.robot.get('ready'):
            self.restart_key = restarted
        if self.last_alert and self.notice.isVisible() and self.notice_title.text().startswith('컨트롤러'):
            if state is None:
                self.notice_title.setText('컨트롤러 수신 지연 · 마지막 ' + STATES[self.last_alert])
                self.center_notice()
            elif state not in (5, 6, 9):
                self.notice.hide()
            elif state == self.last_alert:
                self.notice_title.setText('컨트롤러 · ' + STATES[state])
        if state is not None:
            if state in (5, 6, 9) and self.last_alert != state:
                self.notify_operator('컨트롤러 · ' + STATES[state], '상태 코드 ' + str(state) + ' 수신 · 현장 확인 필요')
            self.last_alert = state if state in (5, 6, 9) else None
        if state != self.last_state:
            self.last_state = state
            self.event_log('실기 상태 · ' + STATES.get(state, str(state) if state is not None else '수신 지연'),
                           'ERROR' if state in (5, 6, 9) else 'WARN' if state is None else 'INFO')
        for entry in telemetry.get('errors', []):
            if entry['time'] in self.seen_errors:
                continue
            self.seen_errors.append(entry['time'])
            kind = '충돌 관련' if entry['code'] in COLLISIONS else '컨트롤러'
            stamp = datetime.fromisoformat(entry['time']).astimezone().strftime('%m-%d %H:%M:%S')
            message = f"{stamp}  {kind}  {entry['group']}/{entry['code']}  {entry['text']}"
            self.live_error.setText('최근 수신 · ' + message[:150])
            severe = entry['code'] in COLLISIONS or entry['level'] >= 3
            self.event_log(message, 'ERROR' if severe else 'WARN' if entry['level'] == 2 else 'INFO')
            if severe:
                self.error_alert = f"{stamp} {kind} 오류 수신 · {entry['group']}/{entry['code']}"
                self.error_ack.show()

    def update_arm(self, joints):
        self.view.set_joints(joints)
        self.joints.setText('      '.join(f'J{i}  {value:.2f}°' for i, value in enumerate(joints, 1)))
        self.joints.setVisible(self.mode != 'real')

    def update_alerts(self):
        alerts = []
        if self.mode == 'real':
            code = self.robot.get('telemetry', {}).get('values', {}).get('state')
            if code in (3, 5, 6, 9, 10, 15):
                alerts.append('실기 컨트롤러 · ' + STATES[code])
            elif code is None and self.robot.get('ready'):
                alerts.append('실기 상태 미확인')
            if self.last_alert and code is None:
                alerts.append('마지막 수신 · ' + STATES[self.last_alert] + ' · 현재 미확인')
            if self.robot.get('ready') and self.robot.get('pcAuthority') is False:
                alerts.append('PC 제어권 없음 · 현장 확인 필요')
            if self.error_alert:
                alerts.append(self.error_alert)
            if self.history.problem:
                alerts.append(self.history.problem)
            if self.robot.get('restarted'):
                alerts.append('정지 관측 후 움직임 감지 · 현장 확인')
            if not self.robot:
                alerts.append('정지 브리지 응답 미확인')
            elif self.robot.get('disconnected'):
                alerts.append('실기 연결 끊김 · 연결 확인 후 브리지 재시작 필요')
            elif not self.robot.get('ready'):
                alerts.append('실기 정지 경로 미확인')
            elif (self.robot.get('modeAge') or 0) > 2:
                alerts.append('실기 상태 응답 지연')
        state = self.state
        if state.get('emergencyStop'):
            alerts.append('모의 비상정지 활성 · 모의 설정에서 해제')
        if state.get('collision'):
            alerts.append('모의 충돌 감지')
        if state.get('fault'):
            alerts.append('모의 통신 장애' if state['fault'] == 'offline' else '모의 로봇 오류')
        if state.get('speedLimited'):
            alerts.append('모의 속도 제한 50%')
        if not self.online:
            alerts.append('주문 데이터 갱신 대기 · 이전 값 표시')
        self.warning.setText('   |   '.join(alerts))
        self.warning.setVisible(bool(alerts))
        if self.mode == 'virtual':
            self.manual.setEnabled(not alerts and bool(self.robot.get('canMove')))
            for name, widget in self.virtual_buttons.items():
                widget.setEnabled(not alerts and bool(self.robot.get('canGrip' if name in ('open','close') else 'canMove')))

    def poll(self):
        if 'store' in self.waiting:
            return
        self.waiting.add('store')
        started = time.monotonic()
        def done(data, error):
            self.waiting.discard('store')
            ms = (time.monotonic() - started) * 1000
            self.online = not error and 'state' in data
            self.failures.append(int(not self.online))
            self.link.setText('● 주문 API  ' + time.strftime('%H:%M:%S') if self.online else '주문 API 끊김')
            self.channel.setText(f'HTTP 응답 {ms:.0f} ms   |   최근 {len(self.failures)}회 조회 실패율 '
                                 f'{100 * sum(self.failures)/len(self.failures):.1f}%   |   {self.source.text()}')
            if not self.online:
                for key in self.process_keys:
                    key.setEnabled(False)
            if self.online:
                self.latency.add(ms)
                self.render_state(data)
            elif self.mode == 'mock':
                self.manual.setEnabled(False)
                self.view.set_joints(None, True)
                self.joints.setText('마지막 수신 자세 · 갱신 대기')
            self.update_alerts()
        self.api.request('/api/kitchen/operator', done, timeout=1800)

    def render_state(self, payload):
        self.state = state = payload['state']
        sensor = payload['sensor']
        orders = payload['orders']
        labels = {'queue':'대기', 'cook':'조리 중', 'stop':'중지', 'done':'완료'}
        active = [order for order in orders if order['state'] in ('cook', 'queue')]
        for key, required in zip(self.process_keys, ('running','paused')):
            key.setEnabled(bool(active) and (state['mode'] == 'running' if required == 'running' else
                           state['mode'] != 'running' and state['operatingMode'] == 'auto' and
                           not any(state.get(k) for k in ('fault','collision','emergencyStop'))))
        if self.mode != 'real':
            fault = any(state.get(k) for k in ('fault','collision','emergencyStop'))
            mode = ('ERROR' if fault else 'MANUAL' if state['operatingMode'] == 'manual'
                    else 'AUTO' if state['mode'] == 'running' else 'IDLE')
            self.render_metrics('모의 ' + mode, sensor['linear'], sensor['angular'])
        selected = next((o for o in active if o['state'] == 'cook'), active[0] if active else None)
        task = selected['id'] + ' · ' + (selected['stage'] or '대기') if selected else '주문 대기'
        self.summary.setText(f"모의 주문 공정   {payload['status']}   ·   {state['sec']}초   {state['speed']}×"
                             f"   ·   진행/대기 {len(active)}건   ·   {task}" +
                             ('   |   실기 조리 진행률 미연동' if self.mode == 'real' else ''))
        self.progress.setValue(selected['percent'] if selected else 0)
        self.progress.setFormat((selected['id'] + '   %p%') if selected else '주문 대기')
        self.orders.fill([(o['id'], o['menu'], f"{o['amount']:,}원", labels[o['state']], o['stage'],
                           str(o['percent'])+'%', '—' if o['remaining'] is None else str(o['remaining'])+'초')
                          for o in orders])
        self.timeline.refresh(payload['tracks'], state['sec'])
        if self.mode != 'real':
            self.force.add(sensor['force'])
            connection = '연결' if sensor['link'] else '끊김'
            self.sensor.setText(f"모의 PLC · TCP / Serial  {connection}     지연 {sensor['latency']} ms   "
                                f"손실 {sensor['loss']}%\n모의 힘 {sensor['force']:.1f} N     거리 {sensor['distance']} mm   "
                                f"충돌 {state['collision']}   속도 제한 {state['speedLimited']}")
        self.alarms.fill([(a['id'], datetime.fromisoformat(a['openedAt']).astimezone().strftime('%m-%d %H:%M:%S'),
                           a.get('orderId') or '장비', a['text'],
                           '해제' if a['clearedAt'] else '확인' if a['acknowledgedAt'] else '활성')
                          for a in state['alarms']])
        self.show_logs()
        if self.mode == 'mock':
            self.update_arm(payload['joints'])
            self.manual.setEnabled(payload['canJog'])
            if not self.speed.isSliderDown():
                self.speed.setValue(state['motionSpeed'])
            self.update_pose(payload['pose'])
            self.rate_plot.add(sensor['linear'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=PORTS, default='mock')
    parser.add_argument('--port', type=int, help='모의 주문 서버 포트')
    args = parser.parse_args()
    if args.port and args.mode != 'mock':
        parser.error('별도 포트는 모의 실행에서만 사용할 수 있습니다.')
    app = QApplication([sys.argv[0]])
    apply_theme(app)
    window = Operator(args.mode, args.port or PORTS[args.mode])
    window.show()
    sys.exit(app.exec_())


def apply_theme(app):
    app.setStyle('Fusion')
    font = QFont('Noto Sans CJK KR')
    font.setPixelSize(17)
    app.setFont(font)
    app.setStyleSheet(Path(__file__).with_name('hmi.qss').read_text(encoding='utf-8'))


if __name__ == '__main__':
    main()
