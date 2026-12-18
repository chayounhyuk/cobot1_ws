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


# OnRobot RG2 links in the J6 (URDF link_6) frame, from m0609_rg2_bringup + onrobot_rg_description:
# link_6 -> tool0 -> rg2_base_link is a -90 degree turn about Z. finger_joint q opens (-) or closes (+).
RG2_OPEN = .3  # about 45 mm between the fingers, the team's open width


# Fingertip width (mm) -> finger_joint q, through the team's virtual calibration (28 mm 0.513, 45 mm 0.347)
# and the joint limits (closed 0.785, fully open -0.5585 at about 100 mm).
WIDTH_TO_Q = ((0., .785), (28., .513), (45., .347), (100., -.5585))


def width_to_q(width):
    if width is None:
        return RG2_OPEN
    points = WIDTH_TO_Q
    width = min(max(width, points[0][0]), points[-1][0])
    for (w0, q0), (w1, q1) in zip(points, points[1:]):
        if width <= w1:
            return q0 + (q1 - q0) * (width - w0) / (w1 - w0)


def rg2_links(q=RG2_OPEN):
    """[(part, QMatrix4x4 in the J6 frame)] for the RG2 mesh parts; q is finger_joint in rad."""
    from PyQt5.QtGui import QMatrix4x4
    deg = q * 180 / 3.141592653589793
    base = QMatrix4x4()
    base.rotate(-90, 0, 0, 1)
    links = [('base_link', base)]
    for side, sign in (('left', -1), ('right', 1)):
        outer = QMatrix4x4(base)
        outer.translate(0, sign * .017178, .125797)
        knuckle = QMatrix4x4(base)
        knuckle.translate(0, sign * .007678, .142297)
        if side == 'right':
            outer.rotate(180, 0, 0, 1)
            knuckle.rotate(180, 0, 0, 1)
        outer.rotate(-deg, 1, 0, 0)
        knuckle.rotate(-deg, 1, 0, 0)
        finger = QMatrix4x4(outer)
        finger.translate(0, -.039592, .038177)
        finger.rotate(deg, 1, 0, 0)
        links += [('outer_knuckle', outer), ('inner_knuckle', knuckle), ('inner_finger', finger)]
    return links


TOOL_LENGTH = .2084  # team TCP GripperDA_v1 (finger centre) along J6 Z, as in src/domain/m0609.ts; the axes sit here
AXIS_COLORS = (('X', '#e0312b'), ('Y', '#1f9d3a'), ('Z', '#1f5fd6'))


def axis_frames(frames, tool=TOOL_LENGTH):
    """Base and TCP frames as (origin, X, Y, Z unit vectors, length).

    tool: TCP length in m along the flange Z, or the 6 add_tcp numbers [x, y, z mm, A, B, C deg] (ZYZ)."""
    from workcell import zyz
    origin, orientation = frames[-1]
    offset = (0., 0., tool * 1000, 0., 0., 0.) if isinstance(tool, (int, float)) else tool
    rotation = zyz(*offset[3:])
    tcp = origin + orientation.rotatedVector(QVector3D(*(v / 1000 for v in offset[:3])))
    local = [QVector3D(rotation[0][i], rotation[1][i], rotation[2][i]) for i in range(3)]
    units = [QVector3D(1, 0, 0), QVector3D(0, 1, 0), QVector3D(0, 0, 1)]
    return [(QVector3D(), units, .2), (tcp, [orientation.rotatedVector(u) for u in local], .11)]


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

    def set_finger(self, width, grip=None, busy=False):
        pass  # the 2D fallback draws no fingers

    def set_scene(self, scene):
        """Takoyaki props need the OpenGL view; this fallback only names the step."""
        import kitchen_scene
        self.caption = kitchen_scene.caption(kitchen_scene.build(scene))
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
        if getattr(self, 'caption', ''):
            painter.setPen(QColor('#5a3412'))
            painter.drawText(10, self.height() - 12, self.caption)
        if self.preview:
            painter.setPen(QColor('#0f5f2a'))
            painter.drawText(10, 22, '시뮬레이션 · 실기 자세 아님 · 명령 미전송')
