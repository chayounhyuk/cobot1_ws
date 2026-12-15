"""Qt rendering of the M0609 joint chain using the shared model transforms."""
from math import cos, radians, sin

from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtGui import QColor, QPainter, QPen, QQuaternion, QVector3D
from PyQt5.QtWidgets import QWidget

from preview import ORIGINS  # Doosan m0609.white.urdf, as used by src/domain/m0609.ts.


def arm_frames(degrees):
    position = QVector3D()
    orientation = QQuaternion()
    yield position, orientation
    for ((x, y, z), angles), angle in zip(ORIGINS, degrees):
        rx, ry, rz = [value * 180 / 3.141592653589793 for value in angles]
        position = position + orientation.rotatedVector(QVector3D(x, y, z))
        orientation = (orientation * QQuaternion.fromAxisAndAngle(0, 0, 1, rz)
                       * QQuaternion.fromAxisAndAngle(0, 1, 0, ry)
                       * QQuaternion.fromAxisAndAngle(1, 0, 0, rx)
                       * QQuaternion.fromAxisAndAngle(0, 0, 1, angle))
        yield position, orientation


# RG2 reference shape from src/pages/RobotScene.tsx, in the J6 frame: (size, centre, kind).
GRIPPER = (
    ((.074, .055, .038), (0, 0, .019), 'steel'),
    ((.108, .046, .048), (0, 0, .061), 'steel'),
    ((.118, .043, .012), (0, 0, .081), 'accent'),
    *(box for sign in (-1, 1) for box in (
        ((.018, .022, .052), (sign * .042, 0, .11), 'steel'),
        ((.018, .023, .026), (sign * .031, 0, .143), 'rubber'))),
)
TOOL_LENGTH = .155  # gripper fingertip along J6 Z, as in src/domain/m0609.ts; the axes sit here
AXIS_COLORS = (('X', '#e0312b'), ('Y', '#1f9d3a'), ('Z', '#1f5fd6'))


def axis_frames(frames, tool=TOOL_LENGTH):
    """Base and TCP frames as (origin, X, Y, Z unit vectors, length)."""
    origin, orientation = frames[-1]
    tcp = origin + orientation.rotatedVector(QVector3D(0, 0, tool))
    units = [QVector3D(1, 0, 0), QVector3D(0, 1, 0), QVector3D(0, 0, 1)]
    return [(QVector3D(), units, .2), (tcp, [orientation.rotatedVector(u) for u in units], .11)]


def arm_points(degrees):
    return [point for point, _ in arm_frames(degrees)]


class RobotView(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(300, 165)
        self.points = []
        self.yaw = radians(40)
        self.last_x = None
        self.stale = False
        self.frames = []
        self.preview = []
        self.tool = TOOL_LENGTH

    def set_joints(self, joints, stale=False):
        if joints is not None:
            self.frames = list(arm_frames(joints))
            self.points = [point for point, _ in self.frames]
        self.stale = stale
        self.update()

    def set_preview(self, joints):
        self.preview = list(arm_frames(joints)) if joints is not None else []
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.last_x = event.x()

    def mouseMoveEvent(self, event):
        if self.last_x is not None:
            self.yaw += (event.x() - self.last_x) * .01
            self.last_x = event.x()
            self.update()

    def mouseReleaseEvent(self, event):
        self.last_x = None

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#dcf3e2' if self.preview else '#e1edf9'))
        if not self.points:
            painter.setPen(QColor('#234266'))
            painter.drawText(self.rect(), Qt.AlignCenter, '관절 데이터 수신 대기')
            return

        def project(point):
            scale = min(self.width(), self.height()) * .62
            depth = point.x() * sin(self.yaw) + point.y() * cos(self.yaw)
            side = point.x() * cos(self.yaw) - point.y() * sin(self.yaw)
            return QPointF(self.width() / 2 + scale * side,
                           self.height() * .76 + scale * (.40 * depth - .9 * point.z()))

        def chain(frames, color, width):
            origin, orientation = frames[-1]
            tool = origin + orientation.rotatedVector(QVector3D(0, 0, self.tool))
            points = [project(point) for point, _ in frames]
            painter.setPen(QPen(color, width, Qt.SolidLine, Qt.RoundCap))
            for start, end in zip(points, points[1:]):
                painter.drawLine(start, end)
            painter.setPen(QPen(color.darker(130), 5, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(points[-1], project(tool))
            return points

        shown = self.preview or self.frames
        points = chain(shown, QColor('#985004' if self.stale and not self.preview else '#1b62a9'), 11)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor('#15345d'))
        for point in points:
            painter.drawEllipse(point, 6, 6)
        for origin, units, length in axis_frames(shown, self.tool):
            start = project(origin)
            for (name, color), unit in zip(AXIS_COLORS, units):
                end = project(origin + unit * length)
                painter.setPen(QPen(QColor(color), 3))
                painter.drawLine(start, end)
                painter.drawText(end + QPointF(3, -3), name)
        if self.preview:
            painter.setPen(QColor('#0f5f2a'))
            painter.drawText(10, 22, '시뮬레이션 · 실기 자세 아님 · 명령 미전송')
