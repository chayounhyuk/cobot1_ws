from collections import deque
from PyQt5.QtCore import Qt, QPointF, QRect, QEvent
from PyQt5.QtGui import QBrush, QFont, QFontMetrics, QPainter, QPen, QColor, QPolygonF
from PyQt5.QtWidgets import (QWidget, QTableWidget, QTableWidgetItem, QHeaderView,
                             QAbstractItemView, QToolTip, QSizePolicy, QPushButton, QHBoxLayout, QVBoxLayout, QLabel)


class StopButton(QPushButton):
    def __init__(self, action):
        super().__init__('EMERGENCY STOP')
        self.setObjectName('stop')
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.setFixedHeight(80)
        self.setMinimumWidth(242)
        self.clicked.connect(lambda: action())

    def resizeEvent(self, event):
        super().resizeEvent(event)
        font = QFont('DejaVu Sans')
        font.setWeight(QFont.Black)
        for size in range(60, 12, -1):
            font.setPixelSize(size)
            metrics = QFontMetrics(font)
            if metrics.horizontalAdvance(self.text()) <= self.width()-26 and metrics.height() <= self.height()-10:
                break
        self.setFont(font)


def button(text, action):
    widget = QPushButton(text)
    widget.clicked.connect(lambda: action())
    return widget


def row(*items):
    layout = QHBoxLayout()
    for widget in items:
        layout.addWidget(widget)
    return layout


def page(tabs, name):
    widget = QWidget()
    layout = QVBoxLayout(widget)
    tabs.addTab(widget, name)
    return layout


# Event highlighting for troubleshooting (CS view): red = safety stop, fault or unconfirmed result;
# amber = operator intervention (STOP / resume / recovery / HOME). Routine reception gaps stay plain.
RESOLVED_WORDS = ('해제',)  # "충돌 감지 해제", "비상정지 해제": the fix, shown amber
ALARM_WORDS = ('비상정지', '안전 정지', '서보 OFF', '충돌', '정지 요청', '정지값', '재이동', '움직임 감지',
               '미확인 · 현장', '거부', '실패', '오류', '끊김', '중지')
NOTICE_WORDS = ('STOP', 'RESTART', 'START ·', '실기 요청 · START', '일시정지', '재개', '안전 복구', '서보 ON', 'HOME', '미전송')
ROW_COLORS = {'alarm': '#ffd6da', 'notice': '#ffefc9'}


def event_tone(level, text, scope=''):
    if level != 'ERROR' and any(word in text for word in RESOLVED_WORDS):
        return 'notice'
    if level == 'ERROR' or any(word in text for word in ALARM_WORDS):
        return 'alarm'
    if any(word in text for word in NOTICE_WORDS) or (level == 'WARN' and scope in ('공정', '주문')):
        return 'notice'
    return None


class Table(QTableWidget):
    def __init__(self, labels, wide):
        super().__init__(0, len(labels))
        self.setHorizontalHeaderLabels(labels)
        self.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.horizontalHeader().setSectionResizeMode(wide, QHeaderView.Stretch)
        self.verticalHeader().setDefaultSectionSize(36)
        self.verticalHeader().hide()
        self.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.setAlternatingRowColors(True)
        self.previous = None

    def fill(self, rows, tones=None):
        """tones: per row 'alarm', 'notice' or None, for a red or amber row background."""
        if (rows, tones) == self.previous:
            return
        self.previous = (rows, tones)
        self.setRowCount(len(rows))
        for i, values in enumerate(rows):
            tone = tones[i] if tones else None
            for j, value in enumerate(values):
                item = self.item(i, j)
                if item is None:
                    item = QTableWidgetItem()
                    self.setItem(i, j, item)
                item.setText(str(value))
                item.setToolTip(str(value))
                item.setBackground(QColor(ROW_COLORS[tone]) if tone else QBrush())
                item.setForeground(QColor('#7a0d1c') if tone == 'alarm' else QBrush())


class Plot(QWidget):
    """Line graph of the last 100 samples. With a unit, a number column on the right shows the current value,
    the recent max / average / min and any extra lines from set_notes."""
    SIDE = 190

    def __init__(self, title, unit=None):
        super().__init__()
        self.title = title
        self.unit = unit
        self.samples = deque(maxlen=100)
        self.notes = []
        self.setMinimumHeight(65)

    def add(self, value):
        self.samples.append(value)
        self.update()

    def set_notes(self, notes):
        if notes != self.notes:
            self.notes = notes
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#ffffff'))
        painter.setPen(QColor('#17385d'))
        painter.drawText(12, 23, self.title)
        side = self.SIDE if self.unit else 0
        if self.unit:
            x = self.width() - side
            painter.fillRect(x, 0, side, self.height(), QColor('#f3f7fc'))
            big = QFont(painter.font())
            big.setBold(True)
            big.setPixelSize(26)
            small = QFont(painter.font())
            painter.setFont(big)
            painter.drawText(x + 14, 44, f'{self.samples[-1]:.1f} {self.unit}' if self.samples else '—')
            painter.setFont(small)
            painter.setPen(QColor('#405671'))
            lines = []
            if self.samples:
                values = list(self.samples)
                lines += [f'최대  {max(values):.1f}', f'평균  {sum(values) / len(values):.1f}', f'최소  {min(values):.1f}']
            for i, line in enumerate(lines + list(self.notes)):
                painter.drawText(x + 14, 74 + i * 22, line)
            painter.setPen(QColor('#17385d'))
        if len(self.samples) < 2:
            return
        maximum = max([1, *self.samples]) * 1.25  # headroom so a flat line stays below the title
        painter.setPen(QColor('#8aa0b8'))
        painter.drawText(12, 44, f'{maximum:.0f}')  # top of the scale
        painter.drawText(12, self.height() - 14, '0')
        width = self.width() - side - 50
        painter.setPen(QPen(QColor('#007866'), 2))
        painter.drawPolyline(QPolygonF([
            QPointF(40 + i * width / 99, self.height() - 10 - v / maximum * (self.height() - 40))
            for i, v in enumerate(self.samples)
        ]))


class ProcessSteps(QWidget):
    """Current order's recipe as a row of step boxes: done green, current blue with progress, next grey."""
    def __init__(self):
        super().__init__()
        self.scene = None
        self.setMinimumHeight(104)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def set_scene(self, scene):
        if scene != self.scene:
            self.scene = scene
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#f6f9fd'))
        font = QFont(self.font())
        font.setBold(True)
        font.setPixelSize(16)
        painter.setFont(font)
        steps = (self.scene or {}).get('steps') or []
        title = (self.scene['order'] + ' · 공정 진행 (예정 시간 기준)') if steps else '공정 진행 · 주문 대기'
        if not steps:  # show the recipe greyed out while waiting
            from kitchen_scene import STEPS
            steps = [{'name': name, 'used': 0, 'duration': 1} for name in STEPS]
        painter.setPen(QColor('#244367'))
        painter.drawText(10, 22, title)
        gap, top, height = 26, 34, 58
        width = (self.width() - 20 - gap * (len(steps) - 1)) / len(steps)
        for i, step in enumerate(steps):
            x = 10 + i * (width + gap)
            box = QRect(int(x), top, int(width), height)
            used, duration = step['used'], step['duration']
            done, active = used >= duration, 0 < used < duration
            fill, edge, text = (('#dff3e6', '#17803a', '#0f5f2a') if done else
                                ('#ffffff', '#154f92', '#123d75') if active else ('#e9eef4', '#bdcad8', '#6a7d93'))
            painter.setPen(QPen(QColor(edge), 3 if active else 1.5))
            painter.setBrush(QColor(fill))
            painter.drawRoundedRect(box, 8, 8)
            if active:
                bar = QRect(box.left() + 3, box.bottom() - 9, int((box.width() - 6) * used / duration), 6)
                painter.fillRect(bar, QColor('#74d7be'))
            painter.setPen(QColor(text))
            label = ('✓ ' if done else '▶ ' if active else '') + step['name']
            painter.drawText(box.adjusted(4, 0, -4, -6), Qt.AlignCenter | Qt.TextWordWrap, label)
            if i < len(steps) - 1:
                painter.setPen(QPen(QColor('#8aa2bf'), 2))
                mid = top + height // 2
                end = int(x + width + gap - 6)
                painter.drawLine(int(x + width + 5), mid, end, mid)
                painter.drawLine(end - 6, mid - 5, end, mid)
                painter.drawLine(end - 6, mid + 5, end, mid)


# Gantt colour per takoyaki step: (bar, text). Planned work is the same colour, lightened.
STEP_COLORS = {
    '가스레인지 켜기': ('#c62828', '#ffffff'),  # flame red
    '기름 바르기': ('#e0a526', '#3d2a00'),     # cooking oil
    '타코야키 로딩': ('#1759a6', '#ffffff'),    # blue
    '타코야키 뒤집기': ('#3f86d8', '#ffffff'),  # lighter blue
    '플레이팅': ('#2e8b6e', '#ffffff'),        # plate green
    '소스 바르기': ('#6b3a1e', '#ffffff'),      # takoyaki sauce brown
    '가스레인지 끄기': ('#7a7f87', '#ffffff'),  # gas off grey
}


def lighten(color, amount=.7):
    c = QColor(color)
    return QColor(*(int(v + (255 - v) * amount) for v in (c.red(), c.green(), c.blue())))


class Timeline(QWidget):
    def __init__(self):
        super().__init__()
        self.tracks = []
        self.now = 0
        self.origin = 0      # seconds axis counts from the newest order's first step (0 = its start)
        self.hit_areas = []

    def event(self, event):
        if event.type() == QEvent.ToolTip:
            for rect, text in self.hit_areas:
                if rect.contains(event.pos()):
                    QToolTip.showText(event.globalPos(), text, self, rect)
                    return True
            QToolTip.hideText()
        return super().event(event)

    def refresh(self, tracks, now):
        # Only orders with work inside the visible window, newest first: finished orders drop out instead of
        # pushing the current one below the fold.
        newest = next((t for t in reversed(tracks) if t['spans']), None)
        self.origin = min(span['start'] for span in newest['spans']) if newest else now
        self.now = now
        start = self.window()
        if not newest or all(span['end'] < start for span in newest['spans']):
            self.origin = now   # no order on screen (idle): axis starts at 0 now, the next order starts near 0
            start = self.window()
        tracks = [t for t in tracks if any(span['end'] >= start for span in t['spans'])]
        self.tracks = tracks[::-1]
        self.setMinimumSize(800, 60 + 48 * len(tracks))
        self.update()

    def window(self):
        """Left edge (absolute seconds): 45 s before now on a 15 s grid that starts at the newest order."""
        return self.origin + max(0, (self.now - self.origin) // 15 * 15 - 45)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#ffffff'))
        self.hit_areas.clear()
        start = self.window()
        scale = (self.width() - 254) / 150
        def x(t):
            return int(220 + (t - start) * scale)
        for t in range(start, start + 151, 15):
            painter.setPen(QColor('#ccdaea'))
            painter.drawLine(x(t), 30, x(t), self.height())
            painter.setPen(QColor('#364f6b'))
            painter.drawText(x(t)-9, 22, str(t - self.origin))
        short_names = {'가스레인지 켜기': '가스', '기름 바르기': '기름', '타코야키 로딩': '로딩',
                       '타코야키 뒤집기': '뒤집기', '플레이팅': '담기', '소스 바르기': '소스',
                       '가스레인지 끄기': '끄기'}
        for i, track in enumerate(self.tracks):
            y = 42 + i * 48
            painter.setPen(QColor('#172f4d'))
            painter.drawText(8, y + 20, track['label'])
            for span in track['spans']:
                for a, b, planned in [(span['start'], min(span['end'], self.now), False),
                                      (max(self.now, span['start']), span['end'], True)]:
                    a, b = max(a, start), min(b, start + 150)
                    if b <= a:
                        continue
                    arm = span['type'] == 'arm'
                    bar, text = STEP_COLORS.get(span['name'], ('#1759a6' if arm else '#a14905', '#ffffff'))
                    if planned:
                        color = lighten(bar)
                        painter.setPen(QColor(bar).darker(160))
                    else:
                        color = QColor(bar)
                        painter.setPen(QColor(text))
                    width = max(1, x(b)-x(a)-1)
                    rect = QRect(x(a), y, width, 32)
                    painter.fillRect(rect, color)
                    name = span['name']
                    self.hit_areas.append((rect, f'{name}  {a - self.origin}–{b - self.origin}초' + (' 예정' if planned else '')))
                    for text in (name, short_names.get(name, name)):
                        if painter.fontMetrics().horizontalAdvance(text) <= width:
                            painter.drawText(rect, Qt.AlignCenter, text)
                            break
        painter.setPen(QPen(QColor('#007354'), 2))
        painter.drawLine(x(self.now), 28, x(self.now), self.height())
