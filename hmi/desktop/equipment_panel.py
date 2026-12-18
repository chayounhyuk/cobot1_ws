"""REAL equipment controls. The ROS bridge checks each request again at dispatch."""
from functools import partial
from time import monotonic
from uuid import uuid4

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QSlider, QVBoxLayout, QWidget
from panels import button
import numpy as np
import workcell
from kitchen_scene import TOOL_SET
import re
from preview import HOME, JOINT_RATE, Unreachable, flange, joint_path, step, tcp_step
from telemetry import STATES, describe

RECOVERY = {5: (2, '안전 복구'), 3: (3, '서보 ON')}  # state -> (SetRobotControl value, label); as scripts/equipment.py
RECOVERY_NOTE = {
    5: '안전 정지 상태 · 로봇 주변과 정지 원인을 확인한 뒤 누르세요.',
    3: '서보 OFF 상태 · 로봇 주변을 확인한 뒤 누르세요. 비상정지 버튼이 눌려 있으면 먼저 풀어야 해요.',
    9: '안전 정지 2 · HMI로 복구할 수 없어요. 티치펜던트에서 복구 모드로 처리하세요.',
    10: '서보 OFF 2 · HMI로 복구할 수 없어요. 티치펜던트에서 복구 모드로 처리하세요.',
    6: '비상정지 · 비상정지 버튼을 먼저 풀어야 해요. 풀린 뒤 서보 ON이 나타나요.',
}
TCP_TITLE = 'TCP 조그 · 로봇 바닥 기준 · 수동: −/+ · 자동: 숫자 입력 (회전은 A/B/C 값)'

def tcp_list_text(name):
    """One line for the cell's TCPs from tools.yaml: ● in use, and whether its name/value is still to fill."""
    hand = workcell.resolve(TOOL_SET, name, '') if name else None
    unknown = bool(hand) and hand['note'].startswith('TCP "')
    parts = []
    for key, tool in TOOL_SET['tools'].items():
        if tool.get('uses_tcp'):
            continue  # sauce bottle: no TCP of its own
        names = ', '.join(tool.get('match') or []) or '이름 미입력'
        value = '' if tool.get('tcp') else ' · 값 미입력'
        mark = '● ' if hand and hand['tcp_tool'] == key and not unknown else ''
        parts.append(f"{mark}{tool['name']} ({names}{value})")
    return 'TCP 3개: ' + '  |  '.join(parts) + (f' · 받은 이름 "{name}" 은 tools.yaml 에 없음' if unknown else '')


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
    'gripping': '그리퍼 명령 전송 · 현재 너비로 확인',
    'recovered': '컨트롤러 승인 · 상태가 대기로 바뀌는지 확인',
}
GRIP_RESULTS = {'limit': '그리퍼 범위 밖 · 미전송', 'unavailable': '그리퍼 박스 응답 없음 · 미전송',
                'blocked': '로봇 정지 상태에서만 · 미전송'}
AXIS_NAMES = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'X', 'Y', 'Z', 'RX', 'RY', 'RZ']  # jog value ±1..12


def jog_name(value):
    return AXIS_NAMES[abs(value) - 1]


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



class ValueBox(QLineEdit):
    """Shows the live joint / TCP value; click to type a target, Enter twice to move there (auto mode)."""
    def __init__(self, row, on_enter):
        super().__init__('—')
        self.row = row
        self.setObjectName('value')
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumWidth(110)
        self.setToolTip('눌러서 목표값 입력 → Enter 두 번 (자동 모드)')
        self.returnPressed.connect(lambda: on_enter(self.row, self.text()))

    def show_value(self, text):
        if not self.hasFocus():  # never overwrite what the operator is typing
            self.setText(text)

    def focusInEvent(self, event):
        super().focusInEvent(event)
        number = re.search(r'-?\d+(\.\d+)?', self.text())
        self.setText(number.group(0) if number else '')
        self.selectAll()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape:
            self.clearFocus()
            return
        super().keyPressEvent(event)

MOTION_DEG = 0.02   # joint change between two polls (150 ms) that counts as moving
MOTION_HOLD = 1.5   # s STOP stays available after the last joint change (short pauses between moves)


class EquipmentPanel(QWidget):
    def __init__(self, operator):
        super().__init__()
        self.operator = operator
        self.pending = False
        self.last_joints = None   # (joints, time) to see the arm moving
        self.moved_at = 0.
        self.confirm = None
        self.expiry = QTimer(self)
        self.expiry.setSingleShot(True)
        self.expiry.timeout.connect(lambda: self.cancel('확인 시간 만료'))
        self.jogging = None  # signed joint while a manual jog key is held
        self.jog_clock = QTimer(self)
        self.jog_clock.timeout.connect(self.keep_jog)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 0, 4, 0)
        outer.setSpacing(8)
        self.keys = {}
        self.angles = []
        # Why a key is disabled or what it does now: first, in large type.
        self.hint = QLabel()
        self.hint.setObjectName('hint')
        self.hint.setWordWrap(True)
        self.hint.setMinimumWidth(350)
        outer.addWidget(self.hint)

        def section(title):
            box = QGroupBox(title)
            outer.addWidget(box)
            return box

        # Teach pendant recovery: shown only in a safety stop or servo off, two presses.
        self.recovery = section('안전 복구 · 티치펜던트 대신')
        rec = QVBoxLayout(self.recovery)
        self.recovery_note = QLabel()
        self.recovery_note.setWordWrap(True)
        rec.addWidget(self.recovery_note)
        self.keys['recover'] = button('안전 복구', self.request_recover)
        self.keys['recover'].setObjectName('run')
        rec.addWidget(self.keys['recover'])
        self.recovery.hide()

        modes = QHBoxLayout(section('운전 모드'))
        for name, label in [('manual','수동'),('auto','자동'),('home','HOME')]:
            key = button(label, partial(self.request, name, None, label))
            self.keys[name] = key
            modes.addWidget(key, 2 if name == 'home' else 1)

        grid = QGridLayout(section('관절 조그 · 수동: −/+ 누르는 동안 이동 · 자동: 숫자 눌러 목표 입력'))
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)
        for index in range(1, 7):
            name = QLabel(f'J{index}')
            name.setObjectName('jointName')
            grid.addWidget(name, index, 0)
            angle = ValueBox(index, self.goto)
            self.angles.append(angle)
            grid.addWidget(angle, index, 2)
            for col, sign, text in [(1,-1,'−'), (3,1,'+')]:
                label = f'J{index} {text}1°'
                key = button(text, partial(self.request, 'step', sign*index, label))
                key.pressed.connect(partial(self.press_jog, sign*index))
                key.released.connect(partial(self.release_jog, sign*index))
                key.setObjectName('joint')
                key.setAccessibleName(label)
                key.setMinimumWidth(64)
                self.keys[index*sign] = key
                grid.addWidget(key, index, col)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)

        # TCP straight-line jog along the robot base frame (teach pendant "task" jog). Manual mode, hold to move.
        self.tcp_box = section(TCP_TITLE)
        tcp = QGridLayout(self.tcp_box)
        tcp.setHorizontalSpacing(6)
        tcp.setVerticalSpacing(4)
        self.tcp_values = []
        for row, index in enumerate(range(7, 13)):
            name = QLabel(jog_name(index))
            name.setObjectName('jointName')
            tcp.addWidget(name, row, 0)
            value = ValueBox(index, self.goto)
            self.tcp_values.append(value)
            tcp.addWidget(value, row, 2)
            for col, sign, text in [(1,-1,'−'), (3,1,'+')]:
                key = button(text, partial(self.request, 'step', sign*index, f'TCP {jog_name(index)} {text}'))
                key.pressed.connect(partial(self.press_jog, sign*index))
                key.released.connect(partial(self.release_jog, sign*index))
                key.setObjectName('joint')
                key.setAccessibleName(f'TCP {jog_name(index)} {text}')
                key.setMinimumWidth(64)
                self.keys[index*sign] = key
                tcp.addWidget(key, row, col)
        # The cell has three TCPs (gripper, skewer, brush): show all, mark the one the controller uses now.
        self.tcp_list = QLabel(tcp_list_text(None))
        self.tcp_list.setObjectName('tcpList')
        self.tcp_list.setWordWrap(True)
        tcp.addWidget(self.tcp_list, 6, 0, 1, 4)
        tcp.setColumnStretch(1, 1)
        tcp.setColumnStretch(3, 1)

        # RG2 width and force, like the OnRobot web client. Sent only with 적용, robot stopped (manual or auto).
        grip = QGridLayout(section('그리퍼 RG2 · 로봇 정지 중에만 적용'))
        grip.setHorizontalSpacing(8)
        self.grip_state = QLabel('현재 너비 미확인')
        self.grip_state.setObjectName('value')
        grip.addWidget(self.grip_state, 0, 0, 1, 3)
        self.grip_width = QSlider(Qt.Horizontal)
        self.grip_width.setRange(0, 100)
        self.grip_width.setValue(45)  # the team's open width
        self.grip_force = QSlider(Qt.Horizontal)
        self.grip_force.setRange(3, 40)
        self.grip_force.setValue(3)  # the team's takoyaki grip force
        self.grip_labels = []
        for row, (name, slider, unit) in enumerate([('너비', self.grip_width, 'mm'), ('포스', self.grip_force, 'N')], 1):
            title = QLabel(name)
            title.setObjectName('jointName')
            grip.addWidget(title, row, 0)
            slider.setAccessibleName(f'그리퍼 {name} {unit}')
            slider.setStyleSheet('QSlider::groove:horizontal{height:10px;background:#bdd0e5;border-radius:5px}'
                                 'QSlider::sub-page:horizontal{background:#006c60;border-radius:5px}'
                                 'QSlider::handle:horizontal{width:24px;margin:-9px 0;background:#154f92;border-radius:8px}')
            grip.addWidget(slider, row, 1)
            value = QLabel()
            value.setObjectName('value')
            value.setMinimumWidth(80)
            self.grip_labels.append((value, slider, unit))
            grip.addWidget(value, row, 2)
            slider.valueChanged.connect(self.draft_grip)
        self.keys['grip'] = button('그리퍼 적용', self.apply_grip)
        grip.addWidget(self.keys['grip'], 3, 0, 1, 3)
        grip.setColumnStretch(1, 1)
        self.draft_grip()

        speed = QHBoxLayout(section('속도'))
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(0, 100)
        self.speed.setValue(0)
        self.speed.setAccessibleName('실기 운전 속도 %')
        self.speed.setStyleSheet('QSlider::groove:horizontal{height:10px;background:#bdd0e5;border-radius:5px}'
                                'QSlider::sub-page:horizontal{background:#006c60;border-radius:5px}'
                                'QSlider::handle:horizontal{width:24px;margin:-9px 0;background:#154f92;border-radius:8px}')
        self.percent = QLabel('설정 0%')
        self.percent.setObjectName('value')
        self.percent.setMinimumWidth(110)
        self.percent.setAlignment(Qt.AlignCenter)
        self.speed.valueChanged.connect(self.draft)
        self.speed.sliderReleased.connect(self.apply_speed)
        self.apply = button('속도 적용', self.apply_speed)
        speed.addWidget(self.speed, 1)
        speed.addWidget(self.percent)
        speed.addWidget(self.apply)

        run = QHBoxLayout(section('실행'))
        for name, label in [('pause','STOP'),('resume','START')]:
            self.keys[name] = button(label, partial(self.request, name, None, label))
            self.keys[name].setObjectName('run')
            run.addWidget(self.keys[name])

        self.sim = None  # preview joints while simulating; nothing is sent to the robot
        self.sim_tool = None  # received TCP in the model flange frame at the simulation start
        self.sim_turn = [0, 0, 0]  # RX/RY/RZ preview turn from the start, deg
        self.sim_path = []
        self.sim_note = ''
        self.sim_clock = QTimer(self)
        self.sim_clock.timeout.connect(self.animate)
        self.sim_key = button('시뮬레이션', self.toggle_sim)
        self.sim_key.setAccessibleName('시뮬레이션 · 실기 미전송 미리보기')
        self.sim_reset = button('미리보기 초기화', self.reset_sim)
        sim = QHBoxLayout(section('시뮬레이션 · 실기에 명령 보내지 않음'))
        sim.addWidget(self.sim_key)
        sim.addWidget(self.sim_reset)
        outer.addStretch(1)
        self.refresh()

    def draft(self, value):
        self.percent.setText(f'설정 {value}%')
        self.cancel()

    def goto(self, row, text):
        """Typed target in a jog row (row 1~6 joint, 7~12 TCP). Auto mode, two Enters; the bridge checks limits."""
        box = (self.angles + self.tcp_values)[row - 1 if row <= 6 else row - 7 + 6]
        number = re.search(r'-?\d+(\.\d+)?', text.replace(',', '.'))
        data = self.operator.robot
        values = data.get('telemetry', {}).get('values', {})
        if self.sim is not None:
            self.operator.result.setText('직접 입력은 실기 전용 · 시뮬레이션 종료 후 사용')
            box.clearFocus()
            return
        if not number:
            self.operator.result.setText('숫자를 입력하세요 · 예: 45 또는 -12.5')
            return
        target = round(float(number.group(0)), 1)
        if values.get('mode') != 1:
            self.operator.result.setText('직접 입력 이동은 자동 모드에서만 · 수동 모드는 −/+ 조그')
            box.clearFocus()
            return
        if row <= 6:
            joints = data.get('joints') or []
            now = joints[row - 1] if len(joints) == 6 else None
            unit, name = '°', f'J{row}'
        else:
            tcp = values.get('tcp') or []
            now = tcp[row - 7] if len(tcp) > row - 7 else None
            unit, name = ('mm' if row <= 9 else '°'), 'TCP ' + 'XYZABC'[row - 7]
        if now is None:
            self.operator.result.setText(f'{name} 현재값 미수신 · 이동 불가')
            return
        label = f'{name} → {target:.1f}{unit} (지금 {now:.1f}{unit}, {target - now:+.1f})'
        if self.confirm and self.confirm[0] == 'goto' and self.confirm[1] == [row, target]:
            label = self.confirm[2]  # second Enter: same target, even if the live value moved a little
            box.clearFocus()
        self.request('goto', [row, target], label)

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

    def watch_motion(self, joints):
        """Note when the received joint angles change (real arm moving, whoever commanded it)."""
        if not joints or len(joints) != 6:
            self.last_joints = None
            return
        if self.last_joints and max(abs(a - b) for a, b in zip(joints, self.last_joints)) > MOTION_DEG:
            self.moved_at = monotonic()
        self.last_joints = list(joints)

    def refresh(self):
        data = self.operator.robot
        eq = data.get('equipment', {})
        values = data.get('telemetry', {}).get('values', {})
        joints = data.get('joints')
        self.watch_motion(joints)
        for i, label in enumerate(self.angles):
            if self.sim is not None:
                label.show_value(f'{self.sim[i]:.2f}°')
                label.setToolTip(f'실기 {joints[i]:.2f}°' if joints and len(joints) == 6 else '실기 미수신')
                label.setStyleSheet('color:#17803a;font-weight:bold')
            else:
                label.show_value(f'{joints[i]:.2f}°' if joints and len(joints) == 6 else '—')
                label.setToolTip('')
                label.setStyleSheet('')
        rg2 = data.get('gripper')
        if rg2:
            self.grip_width.setMaximum(int(rg2['maxWidth']))
            self.grip_state.setText(f"현재 너비 {rg2['width']:.1f} mm   ·   "
                                    + ('● 그립 감지' if rg2['grip'] else '○ 그립 없음')
                                    + ('   ·   이동 중' if rg2['busy'] else '') + ('   ·   안전 오류' if rg2['safety'] else ''))
            self.grip_state.setStyleSheet('color:#ae1025' if rg2['safety'] else 'color:#0f5f2a' if rg2['grip'] else '')
        else:
            self.grip_state.setText('그리퍼 값 없음 · 브리지 재시작 필요' if 'gripper' not in data and data
                                    else '그리퍼 값 없음 · 그리퍼 제어 박스(192.168.1.1) 응답 없음')
            self.grip_state.setStyleSheet('color:#874200')
        tcp = values.get('tcp')
        # Coordinates are those of the controller's current TCP: say which (brush, skewer, gripper).
        name = values.get('tcpName')
        hand = workcell.resolve(TOOL_SET, name, '')
        title = TCP_TITLE.replace('TCP 조그', f"TCP 조그 · 기준 {TOOL_SET['tools'][hand['tcp_tool']]['name']} TCP"
                                  + (f' ({name})' if name else ' (이름 미수신 · 브리지 재시작 필요)' if name is None else ''), 1)
        text = tcp_list_text(name)
        if self.tcp_list.text() != text:
            self.tcp_list.setText(text)
        if self.tcp_box.title() != title:
            self.tcp_box.setTitle(title)
        for i, label in enumerate(self.tcp_values):
            # Rotation rows show the received A/B/C (Doosan ZYZ); in the simulation the turn from the start.
            prefix = '' if i < 3 else 'ABC'[i - 3] + ' '
            if self.sim is not None and self.sim_tool is not None:
                position, rotation = flange(self.sim)
                text = (f'{(position + rotation @ self.sim_tool)[i] * 1000:.1f}' if i < 3
                        else f'{self.sim_turn[i - 3]:+.0f}° 회전')
                label.show_value(text)
                label.setStyleSheet('color:#17803a;font-weight:bold')
            else:
                label.show_value(prefix + f'{tcp[i]:.1f}' + ('°' if i >= 3 else '') if tcp and len(tcp) > i else '—')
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
        state = values.get('state') if data.get('ready') and not data.get('disconnected') else None
        self.recovery.setVisible(state in RECOVERY_NOTE)
        if state in RECOVERY_NOTE:
            self.recovery_note.setText(RECOVERY_NOTE[state])
            self.keys['recover'].setText(RECOVERY[state][1] if state in RECOVERY else '티치펜던트에서 복구')
        for name, key in self.keys.items():
            if name == 'recover':
                key.setEnabled(state in RECOVERY and data.get('pcAuthority') is True and not self.pending)
                continue
            if name in ('manual','auto'):
                enabled = standby and values.get('mode') != int(name == 'auto')
            elif name == 'home':
                enabled = move and not home_reason
            elif name == 'pause':
                # ROS motions keep the robot state at STANDBY: also allow STOP for the bridge's own moves.
                # Team steps that move from the PC (step2, gas knob: movel/amovel) also leave it at STANDBY:
                # count joints that are really turning too (MOTION_HOLD s after the last change).
                moving = (values.get('state') == 2 or bool(eq.get('target')) or bool(eq.get('lifting'))
                          or monotonic() - self.moved_at < MOTION_HOLD)
                enabled = live and moving and not eq.get('paused')
            elif name == 'grip':
                rg2 = data.get('gripper')
                enabled = (standby and bool(rg2) and not rg2.get('busy') and not rg2.get('safety')
                           and not eq.get('jog') and not self.jogging and self.sim is None)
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
            if action == 'goto':
                values = data.get('telemetry', {}).get('values', {})
                if values.get('mode') != 1 or values.get('state') != 1 or eq.get('paused') or not eq.get('token') and not self.pending:
                    self.cancel(reason or '상태 변경')
                    return
            elif not self.keys[value if action == 'step' else action].isEnabled():
                self.cancel(reason or '상태 변경')
                return
        if self.sim is not None:
            hint = '시뮬레이션 · 실기 미전송 · ' + (self.sim_note or '+/− 또는 HOME으로 미리보기')
        elif self.confirm and self.confirm[0] == 'recover':
            hint = self.confirm[2] + ' · 미전송 · 로봇 주변에 사람·물건이 없으면 5초 안에 한 번 더'
        elif self.confirm and self.confirm[0] == 'goto':
            hint = self.confirm[2] + ' · 미전송 · 경로 확인 후 5초 안에 Enter 한 번 더'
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
            hint = f'조그 {jog_name(joint)} {"+" if joint > 0 else "−"} · 떼면 정지'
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
        self.hint.setStyleSheet('color:%s;background:%s;border-left:6px solid %s;'
                                'font-size:18px;font-weight:bold;padding:8px 10px' % tone)

    def toggle_sim(self):
        if self.sim is None:
            joints = self.operator.robot.get('joints')
            if not joints or len(joints) != 6:
                return
            self.cancel('시뮬레이션 시작')
            self.sim = tuple(joints)
            self.sim_tool = self.tcp_offset(joints)
            self.sim_turn = [0, 0, 0]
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

    def tcp_offset(self, joints):
        """The received TCP in the model flange frame (m), so the preview turns about the real TCP."""
        tcp = self.operator.robot.get('telemetry', {}).get('values', {}).get('tcp')
        if not tcp or len(tcp) < 3:
            return None
        position, rotation = flange(joints)
        return rotation.T @ (np.array(tcp[:3], float) / 1000 - position)

    def reset_sim(self):
        joints = self.operator.robot.get('joints')
        if self.sim is None or not joints or len(joints) != 6:
            return
        self.sim_clock.stop()
        self.sim_path = []
        self.sim = tuple(joints)
        self.sim_tool = self.tcp_offset(joints)
        self.sim_turn = [0, 0, 0]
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
            if action == 'step' and abs(value) > 6:
                axis, sign = abs(value) - 7, 1 if value > 0 else -1
                self.sim = tcp_step(self.sim, axis, sign, tool=self.sim_tool if self.sim_tool is not None else (0, 0, 0))
                if axis >= 3:
                    self.sim_turn[axis - 3] += sign
                unit = '1 mm' if axis < 3 else '1°'
                self.sim_note = f'TCP {jog_name(value)} {"+" if value > 0 else "−"}{unit} 미리보기 · 길게 누르면 연속'
            elif action == 'step':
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

    def request_recover(self):
        data = self.operator.robot
        state = data.get('telemetry', {}).get('values', {}).get('state')
        if state not in RECOVERY or not self.keys['recover'].isEnabled():
            return
        value, label = RECOVERY[state]
        label += ' · 주변 확인'
        if self.confirm != ('recover', value, label):  # always two presses
            if self.confirm:
                self.cancel('다른 명령 선택')
            self.confirm = ('recover', value, label)
            self.expiry.start(5000)
            self.refresh()
            return
        self.confirm = None
        self.expiry.stop()
        self.pending = True
        owner = self.operator
        key = str(uuid4())
        owner.event_log('실기 요청 · ' + label, key=key)
        def done(response, error):
            self.pending = False
            result = 'unconfirmed' if error else response.get('result')
            text = label + ' · ' + RESULTS.get(result, RESULTS['unconfirmed'])
            owner.event_log(text, 'INFO' if result == 'recovered' else 'WARN', key)
            owner.result.setText(text)
            self.refresh()
        owner.api.request('/api/doosan-real-stop/equipment', done, dict(action='recover', value=value), key, timeout=3500)
        self.refresh()

    def draft_grip(self, *_):
        for label, slider, unit in self.grip_labels:
            label.setText(f'{slider.value()} {unit}')
        if self.confirm and self.confirm[0] == 'grip':
            self.cancel('그리퍼 값 변경')

    def apply_grip(self):
        width, force = self.grip_width.value(), self.grip_force.value()
        self.request('grip', [width, force], f'그리퍼 {width} mm · {force} N')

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
            self.operator.result.setText(f'조그 {jog_name(value)} · 명령 준비 중 · 손 떼고 잠깐 뒤 다시')
            return
        self.jogging = value
        self.jog_clock.start(JOG_KEEPALIVE_MS)
        owner = self.operator
        label = f'조그 {jog_name(value)} {"+" if value > 0 else "−"}'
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
        label = f'조그 {jog_name(value)} {"+" if value > 0 else "−"} 정지'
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
            # Say why instead of ignoring the press (it felt slow).
            self.operator.result.setText(label + ' · ' + ('이전 명령 응답 대기 중 · 응답 후 다시' if self.pending
                                         else f"명령 준비 중 · 잠깐 뒤 다시 ({eq.get('reason') or '상태 수신 대기'})"))
            return
        if action == 'home':
            if not self.keys['home'].isEnabled() or eq.get('homeMode') != 'joint':
                return
            label = f'HOME · 관절 → [0, 0, 90, 0, 90, 0]° · 속도 {eq.get("homeSpeed", 50)}%'
        if action == 'grip':
            rg2 = self.operator.robot.get('gripper') or {}
            if not self.keys['grip'].isEnabled():
                return
            if rg2.get('grip') and value[0] > rg2.get('width', 0) + 1:
                label += ' · 잡은 물건을 놓칠 수 있음'
        # HOME, STOP, START and speed go on one press; a mode change, or widening a gripper that holds something,
        # needs a second press.
        if (action in ('manual', 'auto', 'goto') or label.endswith('놓칠 수 있음')) and self.confirm != (action, value, label):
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
        if owner.last_stop == stop:  # answer at once; the result line replaces it when the reply comes
            owner.result.setText(label + (' · 전송됨 · 다시 움직이는지 확인 중' if action == 'resume' else ' · 전송 중'))
        def done(data, error):
            self.pending = False
            owner.robot.get("equipment", {}).pop("token", None)
            result = 'unconfirmed' if error else data.get('result')
            text = label + ' · ' + ((action == 'grip' and GRIP_RESULTS.get(result))
                                    or RESULTS.get(result, RESULTS['unconfirmed']))
            owner.event_log(text, 'INFO' if result in ('accepted', 'resumed', 'held', 'gripping') else 'WARN', key)
            if owner.last_stop == stop:
                owner.result.setText(text)
            self.refresh()
        owner.api.request('/api/doosan-real-stop/equipment', done,
                          dict(action='home_lift' if action == 'home' else action, value=value, token=eq['token']),
                          key, timeout=5500 if action == 'resume' else 3500)
