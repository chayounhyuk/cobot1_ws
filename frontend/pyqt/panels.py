from collections import deque
from PyQt5.QtCore import Qt, QPointF, QRect, QEvent
from PyQt5.QtGui import QFont, QFontMetrics, QPainter, QPen, QColor, QPolygonF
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

    def fill(self, rows):
        if rows == self.previous:
            return
        self.previous = rows
        self.setRowCount(len(rows))
        for i, values in enumerate(rows):
            for j, value in enumerate(values):
                item = self.item(i, j)
                if item is None:
                    item = QTableWidgetItem()
                    self.setItem(i, j, item)
                item.setText(str(value))
                item.setToolTip(str(value))


class Plot(QWidget):
    def __init__(self, title, unit=None):
        super().__init__()
        self.title = title
        self.unit = unit  # when set, the latest value is printed beside the title
        self.samples = deque(maxlen=100)
        self.setMinimumHeight(65)

    def add(self, value):
        self.samples.append(value)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#ffffff'))
        painter.setPen(QColor('#17385d'))
        painter.drawText(12, 23, self.title)
        if self.unit and self.samples:
            font = QFont(painter.font())
            font.setBold(True)
            font.setPixelSize(20)
            painter.setFont(font)
            painter.drawText(self.rect().adjusted(0, 4, -12, 0), Qt.AlignRight | Qt.AlignTop,
                             f'{self.samples[-1]:.1f} {self.unit}')
        if len(self.samples) < 2:
            return
        maximum = max([1, *self.samples])
        painter.setPen(QPen(QColor('#007866'), 2))
        painter.drawPolyline(QPolygonF([
            QPointF(10 + i * (self.width() - 20) / 99, self.height() - 10 - v / maximum * (self.height() - 40))
            for i, v in enumerate(self.samples)
        ]))


class Timeline(QWidget):
    def __init__(self):
        super().__init__()
        self.tracks = []
        self.now = 0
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
        self.tracks, self.now = tracks, now
        self.setMinimumSize(800, 60 + 48 * len(tracks))
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#ffffff'))
        self.hit_areas.clear()
        start = max(0, self.now // 15 * 15 - 45)
        scale = (self.width() - 254) / 150
        def x(t):
            return int(220 + (t - start) * scale)
        for t in range(start, start + 151, 15):
            painter.setPen(QColor('#ccdaea'))
            painter.drawLine(x(t), 30, x(t), self.height())
            painter.setPen(QColor('#364f6b'))
            painter.drawText(x(t)-9, 22, str(t))
        short_names = {'조리 준비': '준비', '기름 바르기': '기름', '재료 배치': '배치',
                       '타코야키 뒤집기': '뒤집기', '플레이팅': '담기', '소스 도포': '소스'}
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
                    if planned:
                        color = QColor('#cde4ff' if arm else '#ffdfb0')
                        painter.setPen(QColor('#123f72' if arm else '#693300'))
                    else:
                        color = QColor('#1759a6' if arm else '#a14905')
                        painter.setPen(Qt.white)
                    width = max(1, x(b)-x(a)-1)
                    rect = QRect(x(a), y, width, 32)
                    painter.fillRect(rect, color)
                    name = span['name']
                    self.hit_areas.append((rect, f'{name}  {a}–{b}초' + (' 예정' if planned else '')))
                    for text in (name, short_names.get(name, name)):
                        if painter.fontMetrics().horizontalAdvance(text) <= width:
                            painter.drawText(rect, Qt.AlignCenter, text)
                            break
        painter.setPen(QPen(QColor('#007354'), 2))
        painter.drawLine(x(self.now), 28, x(self.now), self.height())
