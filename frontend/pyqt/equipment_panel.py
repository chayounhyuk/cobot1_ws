"""REAL equipment controls. The ROS bridge checks each request again at dispatch."""
from functools import partial
from uuid import uuid4

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QGridLayout, QLabel, QSlider, QWidget
from panels import button
from preview import HOME, JOINT_RATE, Unreachable, joint_path, step
from telemetry import STATES, describe

RESULTS = {
    'accepted': '서비스 승인 · 실제 상태는 수신값 확인',
    'resumed': '서비스 승인 · 재개 후 이동 확인',
    'resume_unconfirmed': '서비스 승인 · 재개 후 이동 미확인',
    'motion_unavailable': 'CheckMotion 응답 미확인 · 일시정지 미전송',
    'motion_not_busy': 'CheckMotion에서 이동 중 아님 · 일시정지 미전송',
    'held': '0% · HMI 신규 이동 차단',
    'blocked': '운전 상태와 적용 속도 확인 필요',
    'limit': '관절 범위 초과',
    'busy': '다른 명령 처리 중',
    'stale': '상태 변경 또는 수신 만료 · 미전송',
    'unavailable': '서비스 미확인',
    'rejected': '컨트롤러 거부',
    'unconfirmed': '응답 미확인 · 현장 상태 확인 필요',
    'jogging': '조그 시작',
    'jog_stopped': '조그 정지 확인',
}
JOG_KEEPALIVE_MS = 100  # the bridge stops the jog after 0.4 s without one


def home_status(data, draft):
    """Explain missing prerequisites even when the bridge cannot issue a command token."""
    if not data:
        return '브리지 응답 미확인'
    if data.get('disconnected'):
        return '실기 연결 끊김'
    if not data.get('ready'):
        return '실기 대상 미확인'
    if data.get('restarted'):
        return '정지 후 재이동 감지'
    eq = data.get('equipment')
    if not eq:
        return '장비 제어 응답 없음 · 브리지 버전 확인'
    values = data.get('telemetry', {}).get('values', {})
    reasons = []
    if data.get('pcAuthority') is not True:
        reasons.append('PC 제어권 미보유' if data.get('pcAuthority') is False else 'PC 제어권 미확인')
    if not data.get('joints'):
        reasons.append('관절 미수신')
    if values.get('state') != 1:
        reasons.append('상태 ' + describe(STATES, values.get('state')))
    if values.get('mode') != 1:
        reasons.append('수동 모드' if values.get('mode') == 0 else '자동 모드 미확인')
    if reasons:
        return ' · '.join(reasons)
    if not eq.get('token'):
        return eq.get('reason') or '명령 승인 정보 미수신'
    if eq.get('paused'):
        return '일시정지 중'
    if eq.get('target'):
        return '이전 이동의 목표 도달 확인 중'
    if eq.get('speed') == 0:
        return '적용 속도 0% · HMI 신규 이동 차단'
    return ''  # HOME sets its own fixed speed


class EquipmentPanel(QWidget):
    def __init__(self, operator):
        super().__init__()
        self.operator = operator
        self.pending = False
        self.confirm = None
        self.expiry = QTimer(self)
        self.expiry.setSingleShot(True)
        self.expiry.timeout.connect(lambda: self.cancel('확인 시간 만료'))
        self.jogging = None  # signed joint while a manual jog key is held
        self.jog_clock = QTimer(self)
        self.jog_clock.timeout.connect(self.keep_jog)
        grid = QGridLayout(self)
        grid.setContentsMargins(4, 0, 4, 0)
        grid.setSpacing(6)
        self.keys = {}
        self.angles = []
        self.speed = QSlider(Qt.Vertical)
        self.speed.setRange(0, 100)
        self.speed.setValue(0)
        self.speed.setAccessibleName('실기 운전 속도 %')
        self.speed.setStyleSheet('QSlider::groove:vertical{width:10px;background:#bdd0e5;border-radius:5px}'
                                'QSlider::add-page:vertical{background:#006c60;border-radius:5px}'
                                'QSlider::handle:vertical{height:24px;margin:0 -11px;background:#154f92;border-radius:8px}')
        self.percent = QLabel('설정 0%')
        self.percent.setAlignment(Qt.AlignCenter)
        self.speed.valueChanged.connect(self.draft)
        self.speed.sliderReleased.connect(self.apply_speed)
        grid.addWidget(self.percent, 0, 4)
        grid.addWidget(self.speed, 1, 4, 6, 1, Qt.AlignHCenter)
        self.apply = button('속도 적용', self.apply_speed)
        grid.addWidget(self.apply, 7, 4)
        for col, (name, label) in enumerate([('manual','수동'),('auto','자동'),('home','HOME')]):
            key = button(label, partial(self.request, name, None, label))
            self.keys[name] = key
            grid.addWidget(key, 0, col, 1, 2 if col == 2 else 1)
        for index in range(1, 7):
            grid.addWidget(QLabel(f'J{index}'), index, 0)
            angle = QLabel('—')
            angle.setMinimumWidth(88)
            angle.setAlignment(Qt.AlignCenter)
            self.angles.append(angle)
            grid.addWidget(angle, index, 2)
            for col, sign, text in [(1,-1,'−'), (3,1,'+')]:
                label = f'J{index} {text}1°'
                key = button(text, partial(self.request, 'step', sign*index, label))
                key.pressed.connect(partial(self.press_jog, sign*index))
                key.released.connect(partial(self.release_jog, sign*index))
                key.setObjectName('joint')
                key.setAccessibleName(label)
                key.setMinimumWidth(56)
                self.keys[index*sign] = key
                grid.addWidget(key, index, col)
        for col, name, label in [(0,'pause','STOP'),(2,'resume','START')]:
            self.keys[name] = button(label, partial(self.request, name, None, label))
            grid.addWidget(self.keys[name], 7, col, 1, 2)
        self.sim = None  # preview joints while simulating; nothing is sent to the robot
        self.sim_path = []
        self.sim_note = ''
        self.sim_clock = QTimer(self)
        self.sim_clock.timeout.connect(self.animate)
        self.sim_key = button('시뮬레이션', self.toggle_sim)
        self.sim_key.setAccessibleName('시뮬레이션 · 실기 미전송 미리보기')
        self.sim_reset = button('미리보기 초기화', self.reset_sim)
        grid.addWidget(self.sim_key, 8, 0, 1, 2)
        grid.addWidget(self.sim_reset, 8, 2, 1, 3)
        self.hint = QLabel()
        self.hint.setObjectName('hint')
        self.hint.setWordWrap(True)
        self.hint.setMinimumWidth(350)
        grid.addWidget(self.hint, 9, 0, 1, 5)
        grid.setRowStretch(10, 1)
        self.refresh()

    def draft(self, value):
        self.percent.setText(f'설정 {value}%')
        self.cancel()

    def cancel(self, reason='확인 취소'):
        if self.confirm and self.confirm[0] == 'home':
            self.operator.event_log(f'HOME 미전송 · {reason}', 'WARN')
        self.confirm = None
        self.expiry.stop()
        self.refresh()

    def hideEvent(self, event):
        self.release_jog(self.jogging)
        self.cancel()
        super().hideEvent(event)

    def refresh(self):
        data = self.operator.robot
        eq = data.get('equipment', {})
        values = data.get('telemetry', {}).get('values', {})
        joints = data.get('joints')
        for i, label in enumerate(self.angles):
            if self.sim is not None:
                label.setText(f'{self.sim[i]:.2f}°')
                label.setToolTip(f'실기 {joints[i]:.2f}°' if joints and len(joints) == 6 else '실기 미수신')
                label.setStyleSheet('color:#17803a;font-weight:bold')
            else:
                label.setText(f'{joints[i]:.2f}°' if joints and len(joints) == 6 else '—')
                label.setToolTip('')
                label.setStyleSheet('')
        live = bool(eq.get('token') and not self.pending and data.get('ready')
                    and data.get('pcAuthority') is True and not data.get('disconnected'))
        standby = live and values.get('state') == 1 and not eq.get('paused') and not eq.get('target') and not eq.get('lifting')
        applied = eq.get('speed')
        move = standby and values.get('mode') == 1
        reason = home_status(data, self.speed.value())
        home_reason = reason
        if not home_reason and eq.get('homeMode') != 'joint':
            home_reason = '관절 직행 HOME 브리지 필요 · 브리지 재시작'
        if not home_reason and not values.get('tcp'):
            home_reason = 'TCP 수신 미확인'
        manual = values.get('mode') == 0
        # Manual mode: the bridge applies the slider to the jog speed (the controller rejects ChangeOperationSpeed).
        self.speed.setEnabled(live)
        self.apply.setEnabled(live)
        self.show_mode(values.get('mode') if data.get('ready') and not data.get('disconnected') else None)
        for name, key in self.keys.items():
            if name in ('manual','auto'):
                enabled = standby and values.get('mode') != int(name == 'auto')
            elif name == 'home':
                enabled = move and not home_reason
            elif name == 'pause':
                # ROS motions keep the robot state at STANDBY: also allow STOP for the bridge's own moves.
                moving = values.get('state') == 2 or bool(eq.get('target')) or bool(eq.get('lifting'))
                enabled = live and moving and not eq.get('paused')
            elif name == 'resume':
                enabled = live and bool(eq.get('paused')) and applied != 0  # continues the stopped motion as it was
            else:
                # Manual mode only: hold to jog. Keep the held key enabled while the robot moves.
                enabled = (standby and manual and not eq.get('jog')) or name == self.jogging
            if self.sim is not None and (name == 'home' or type(name) is int):
                enabled = not self.sim_path
            key.setEnabled(enabled)
        self.sim_key.setEnabled(self.sim is not None or bool(joints and len(joints) == 6))
        self.sim_reset.setEnabled(self.sim is not None)
        if self.confirm:
            action, value, _ = self.confirm
            if not self.keys[value if action == 'step' else action].isEnabled():
                self.cancel(reason or '상태 변경')
                return
        if self.sim is not None:
            hint = '시뮬레이션 · 실기 미전송 · ' + (self.sim_note or '+/− 또는 HOME으로 미리보기')
        elif self.confirm:
            hint = self.confirm[2] + ' · 미전송 · 경로 확인 후 5초 안에 같은 버튼으로 확인'
        elif self.pending:
            hint = '명령 응답 대기 중'
        elif eq.get('lifting'):
            hint = eq.get('task', 'HOME 1/2 · 상승') + ' · ' + ('일시정지' if eq.get('paused') else '도달 확인 중')
        elif eq.get('paused'):
            # START (MoveResume) continues the stopped motion; only an explicit 0% blocks it.
            hint = ('STOP 중 · 0% 적용 상태 · START 전 속도 적용 필요' if applied == 0 else
                    'STOP 중 · START 누르면 멈춘 동작을 원래 속도로 이어서 진행')
        elif eq.get('homeError'):
            hint = eq['homeError']
        elif eq.get('target') and eq.get('task','').startswith('HOME'):
            hint = eq['task']
        elif self.jogging or eq.get('jog'):
            joint = self.jogging or eq.get('jog')
            hint = f'조그 J{abs(joint)} {"+" if joint > 0 else "−"} · 떼면 정지'
        elif manual and standby:
            hint = (f'수동 모드 · + / − 누르는 동안 이동 · 조그 {applied or eq.get("jogSpeed", 10):.0f}%'
                    + ('' if applied else ' (기본값 · 슬라이더 후 속도 적용으로 변경)') + ' · 떼면 정지')
        elif values.get('mode') == 1 and standby and not home_reason:
            hint = f'HOME · 상승 없이 관절 [0, 0, 90, 0, 90, 0]° 이동 · 속도 {eq.get("homeSpeed", 50)}% 고정 · + / −는 수동 모드에서'
        elif home_reason:
            hint = 'HOME 불가 · ' + home_reason
        else:
            hint = f'HOME · 상승 없이 관절 [0, 0, 90, 0, 90, 0]° 이동 · 속도 {eq.get("homeSpeed", 50)}% 고정'
        self.keys['home'].setToolTip(hint)
        self.hint.setText(hint)
        tone = ('#0f5f2a', '#e7f6ec', '#17803a') if self.sim is not None else (
            ('#8a3900', '#fff3e6', '#d98a3d') if self.confirm or reason else ('#274365', '#eef4fb', '#9db7d6'))
        self.hint.setStyleSheet('color:%s;background:%s;border-left:4px solid %s;'
                                'font-size:14px;padding:3px 8px' % tone)

    def toggle_sim(self):
        if self.sim is None:
            joints = self.operator.robot.get('joints')
            if not joints or len(joints) != 6:
                return
            self.cancel('시뮬레이션 시작')
            self.sim = tuple(joints)
            self.sim_note = '현재 실기 자세에서 시작'
            self.operator.event_log('시뮬레이션 시작 · 실기 명령 미전송')
        else:
            self.sim = None
            self.sim_path = []
            self.sim_clock.stop()
            self.sim_note = ''
        self.sim_key.setText('시뮬레이션 종료' if self.sim is not None else '시뮬레이션')
        self.sim_key.setObjectName('modeOn' if self.sim is not None else '')
        self.sim_key.style().unpolish(self.sim_key)
        self.sim_key.style().polish(self.sim_key)
        for key, value in self.keys.items():
            if type(key) is int:
                value.setAutoRepeat(self.sim is not None)
                value.setAutoRepeatDelay(400)
                value.setAutoRepeatInterval(200)  # 1 deg per 0.2 s, the bridge's 5 deg/s at 100%
        self.show_preview()
        self.refresh()

    def reset_sim(self):
        joints = self.operator.robot.get('joints')
        if self.sim is None or not joints or len(joints) != 6:
            return
        self.sim_clock.stop()
        self.sim_path = []
        self.sim = tuple(joints)
        self.sim_note = '현재 실기 자세로 초기화'
        self.show_preview()
        self.refresh()

    def show_preview(self):
        view = getattr(self.operator, 'view', None)
        if view is not None and hasattr(view, 'set_preview'):
            view.set_preview(self.sim)

    def simulate(self, action, value):
        if self.sim_path:
            return
        try:
            if action == 'step':
                self.sim = step(self.sim, abs(value) - 1, 1 if value > 0 else -1)
                self.sim_note = f'J{abs(value)} {"+" if value > 0 else "−"}1° 미리보기 · 길게 누르면 연속'
            else:
                path = joint_path(self.sim, HOME)
                seconds = max(abs(a - b) for a, b in zip(self.sim, HOME)) / JOINT_RATE
                self.sim_path = [(joints, 'HOME · 관절 [0, 0, 90, 0, 90, 0]° 이동') for joints in path]
                self.sim_note = f'HOME 경로 재생 · 속도 100% 기준 약 {seconds:.0f}초 · 모형 기준 참고용'
                self.sim_clock.start(30)
        except Unreachable as error:
            self.sim_note = ('HOME 불가 · ' if action == 'home' else '') + str(error)
        self.show_preview()
        self.refresh()

    def animate(self):
        if self.sim is None or not self.sim_path:
            self.sim_clock.stop()
            return
        self.sim, stage = self.sim_path.pop(0)
        self.sim_note = stage + (' · 재생 중' if self.sim_path else ' · 재생 완료')
        if not self.sim_path:
            self.sim_clock.stop()
        self.show_preview()
        self.refresh()

    def show_mode(self, mode):
        """Received mode only: the active button is green, the other red, unknown stays neutral."""
        for name, label in (('manual', '수동'), ('auto', '자동')):
            key = self.keys[name]
            on = mode == int(name == 'auto') if mode in (0, 1) else None
            style = '' if on is None else 'modeOn' if on else 'modeOff'
            key.setAccessibleName(f'{label} 모드 ' + ('미확인' if on is None else 'ON' if on else 'OFF'))
            if key.objectName() != style:
                key.setObjectName(style)
                key.style().unpolish(key)
                key.style().polish(key)

    def apply_speed(self):
        value = self.speed.value()
        self.request('speed', value, f'속도 {value}%')

    def jog_post(self, action, value, done=None):
        owner = self.operator
        owner.api.request('/api/doosan-real-stop/equipment', done or (lambda data, error: None),
                          dict(action=action, value=value), str(uuid4()), timeout=1000)

    def press_jog(self, value):
        if self.sim is not None or self.jogging or not self.keys[value].isEnabled():
            return
        eq = self.operator.robot.get('equipment', {})
        if not eq.get('token') or eq.get('jog'):
            return
        self.jogging = value
        self.jog_clock.start(JOG_KEEPALIVE_MS)
        owner = self.operator
        label = f'조그 J{abs(value)} {"+" if value > 0 else "−"}'
        key = str(uuid4())
        owner.event_log('실기 요청 · ' + label, key=key)
        def done(data, error):
            result = 'unconfirmed' if error else data.get('result')
            if result != 'jogging':
                owner.event_log(label + ' · ' + RESULTS.get(result, RESULTS['unconfirmed']), 'WARN', key)
                owner.result.setText(label + ' · ' + RESULTS.get(result, RESULTS['unconfirmed']))
                if self.jogging == value:
                    self.jogging = None
                    self.jog_clock.stop()
                self.refresh()
        token = eq.pop('token')  # one use; the next status poll brings a new one
        owner.api.request('/api/doosan-real-stop/equipment', done,
                          dict(action='jog', value=value, token=token), key, timeout=2000)
        self.refresh()

    def keep_jog(self):
        if self.jogging:
            self.jog_post('jog_keep', self.jogging)

    def release_jog(self, value):
        if self.sim is not None or not self.jogging or value != self.jogging:
            return
        self.jogging = None
        self.jog_clock.stop()
        owner = self.operator
        label = f'조그 J{abs(value)} {"+" if value > 0 else "−"} 정지'
        def done(data, error):
            result = 'unconfirmed' if error else data.get('result')
            text = label + ' · ' + RESULTS.get(result, RESULTS['unconfirmed'])
            owner.event_log(text, 'INFO' if result == 'jog_stopped' else 'WARN')
            owner.result.setText(text)
        self.jog_post('jog_stop', None, done)
        self.refresh()

    def request(self, action, value, label):
        if self.sim is not None and action in ('step', 'home'):
            return self.simulate(action, value)
        if action == 'step':
            return  # live joint keys jog while held (manual mode); see press_jog
        eq = self.operator.robot.get('equipment', {})
        if self.pending or not eq.get('token'):
            return
        if action == 'home':
            if not self.keys['home'].isEnabled() or eq.get('homeMode') != 'joint':
                return
            label = f'HOME · 관절 → [0, 0, 90, 0, 90, 0]° · 속도 {eq.get("homeSpeed", 50)}%'
        # HOME, STOP, START and speed go on one press; a mode change still needs a second press.
        if action in ('manual', 'auto') and self.confirm != (action, value, label):
            if self.confirm:
                self.cancel('다른 명령 선택')
            self.confirm = (action, value, label)
            self.expiry.start(5000)
            self.refresh()
            return
        if action == 'home':
            self.confirm = None
        self.pending = True
        self.cancel()
        owner = self.operator
        stop = owner.last_stop
        key = str(uuid4())
        owner.event_log('실기 요청 · ' + label, key=key)
        def done(data, error):
            self.pending = False
            owner.robot.get("equipment", {}).pop("token", None)
            result = 'unconfirmed' if error else data.get('result')
            text = label + ' · ' + RESULTS.get(result, RESULTS['unconfirmed'])
            owner.event_log(text, 'INFO' if result in ('accepted', 'resumed', 'held') else 'WARN', key)
            if owner.last_stop == stop:
                owner.result.setText(text)
            self.refresh()
        owner.api.request('/api/doosan-real-stop/equipment', done,
                          dict(action='home_lift' if action == 'home' else action, value=value, token=eq['token']),
                          key, timeout=5500 if action == 'resume' else 3500)
