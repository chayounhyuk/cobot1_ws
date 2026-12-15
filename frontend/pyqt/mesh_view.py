"""Desktop OpenGL compatibility renderer for the bundled M0609 mesh only."""
import ctypes as ct
import json
from math import cos, sin
from pathlib import Path
import struct

from PyQt5.QtGui import QColor, QFont, QMatrix4x4, QOpenGLContext, QPainter, QSurfaceFormat, QVector3D
from PyQt5.QtWidgets import QApplication, QOpenGLWidget
from PyQt5.QtCore import Qt

from robot_view import AXIS_COLORS, GRIPPER, TOOL_LENGTH, RobotView, arm_frames, axis_frames

MODEL = Path(__file__).resolve().parents[1] / 'src/assets/m0609/visual.glb'


def read_model():
    with MODEL.open('rb') as stream:
        magic, version, _, length, kind = struct.unpack('<4sIIII', stream.read(20))
        if (magic, version, kind) != (b'glTF', 2, 0x4E4F534A):
            raise ValueError('Unexpected model')
        scene = json.loads(stream.read(length))
        length, _ = struct.unpack('<II', stream.read(8))
        data = stream.read(length)

    def buffer(index, dtype, stride):
        accessor = scene['accessors'][index]
        view = scene['bufferViews'][accessor['bufferView']]
        offset = view.get('byteOffset', 0)
        raw = data[offset:offset + view['byteLength']]
        if accessor['componentType'] != dtype or len(raw) != stride * accessor['count']:
            raise ValueError('Unexpected geometry')
        return raw

    for node in scene['nodes']:
        index = int(node['name'].split('_')[1])
        part = scene['meshes'][node['mesh']]['primitives'][0]
        attributes = part['attributes']
        vertices = buffer(attributes['POSITION'], 5126, 12)
        normals = buffer(attributes['NORMAL'], 5126, 12)
        indices = buffer(part['indices'], 5123, 2)
        if index not in range(7) or len(vertices) != len(normals) or max(memoryview(indices).cast('H')) >= len(vertices)//12:
            raise ValueError('Invalid indices')
        yield index, part['material'], vertices, normals, indices


def robot_view():
    if QApplication.platformName() in ('xcb', 'wayland', 'wayland-egl'):
        try:
            context = QOpenGLContext()
            if context.create() and not context.isOpenGLES() and context.format().profile() != QSurfaceFormat.CoreProfile:
                return MeshView(ct.CDLL('libGL.so.1'), list(read_model()))
        except (OSError, ValueError, KeyError, IndexError, struct.error):
            pass
    return RobotView()


class MeshView(QOpenGLWidget):
    mousePressEvent = RobotView.mousePressEvent
    mouseReleaseEvent = RobotView.mouseReleaseEvent
    mouseMoveEvent = RobotView.mouseMoveEvent

    def __init__(self, gl, parts):
        super().__init__()
        fmt = QSurfaceFormat()
        fmt.setVersion(2, 1)
        fmt.setDepthBufferSize(24)
        fmt.setSamples(4)
        self.setFormat(fmt)
        self.setMinimumSize(300, 165)
        self.gl, self.parts = gl, parts
        self.frames = []
        self.preview = []
        self.tool = TOOL_LENGTH
        self.last_x = None
        self.yaw = .86
        self.stale = False
        f = ct.c_float
        for name, args in (('glVertex3f', [f]*3), ('glNormal3f', [f]*3), ('glLineWidth', [f]),
                           ('glColor4ub', [ct.c_ubyte]*4)):
            getattr(gl, name).argtypes = args

    def set_joints(self, joints, stale=False):
        if joints is not None:
            self.frames = list(arm_frames(joints))
        self.stale = stale
        self.update()

    def set_preview(self, joints):
        """Simulation pose shown in place of the received pose; None returns to the robot."""
        self.preview = list(arm_frames(joints)) if joints is not None else []
        self.update()

    def initializeGL(self):
        pass

    def reset_state(self):
        # QPainter labels change GL state at the end of each frame.
        gl = self.gl
        for capability in (0x0B71, 0x0B50, 0x4000, 0x0B57):  # depth, lighting, light 0, color material
            gl.glEnable(capability)
        gl.glDisable(0x0BE2)  # blend
        gl.glDepthMask(1)
        gl.glLightfv(0x4000, 0x1203, (ct.c_float*4)(.4, .7, 1, 0))
        gl.glLightModelfv(0x0B53, (ct.c_float*4)(.42, .46, .52, 1))
        gl.glEnableClientState(0x8074)  # vertex array
        gl.glEnableClientState(0x8075)  # normal array

    def draw_arm(self, view, frames, colors, alpha=255):
        gl = self.gl
        for index, material, vertices, normals, indices in self.parts:
            position, rotation = frames[index]
            matrix = QMatrix4x4(view)
            matrix.translate(position)
            matrix.rotate(rotation)
            gl.glLoadMatrixf((ct.c_float*16)(*matrix.data()))
            gl.glColor4ub(*colors[bool(material)], alpha)
            gl.glVertexPointer(3, 0x1406, 0, vertices)
            gl.glNormalPointer(0x1406, 0, normals)
            gl.glDrawElements(4, len(indices)//2, 0x1403, indices)
        position, rotation = frames[-1]
        matrix = QMatrix4x4(view)
        matrix.translate(position)
        matrix.rotate(rotation)
        gl.glLoadMatrixf((ct.c_float*16)(*matrix.data()))
        tones = {'steel': colors[2], 'accent': colors[3], 'rubber': colors[4]}
        for size, centre, kind in GRIPPER:
            gl.glColor4ub(*tones[kind], alpha)
            self.box(size, centre)

    def box(self, size, centre):
        gl = self.gl
        half = [s / 2 for s in size]
        gl.glBegin(7)  # quads
        for axis in range(3):
            for sign in (-1, 1):
                normal = [0, 0, 0]
                normal[axis] = sign
                gl.glNormal3f(*normal)
                u, v = [a for a in range(3) if a != axis]
                for du, dv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    corner = [0, 0, 0]
                    corner[axis] = sign * half[axis]
                    corner[u] = du * half[u] * sign
                    corner[v] = dv * half[v]
                    gl.glVertex3f(*(c + o for c, o in zip(corner, centre)))
        gl.glEnd()

    def paintGL(self):
        gl = self.gl
        self.reset_state()
        background = (.85, .95, .87, 1) if self.preview else (.82, .89, .97, 1)
        gl.glClearColor(*(ct.c_float(v) for v in background))
        gl.glClear(0x4100)
        if not self.frames:
            return
        center = sum((point for point, _ in self.frames), QVector3D()) / len(self.frames)
        radius = max((point-center).length() for point, _ in self.frames + self.preview) + .2
        aspect = self.width() / max(1, self.height())
        radius /= min(1, aspect)
        projection = QMatrix4x4()
        projection.ortho(-radius*aspect, radius*aspect, -radius, radius, .01, 6)
        gl.glMatrixMode(0x1701)  # projection
        gl.glLoadMatrixf((ct.c_float*16)(*projection.data()))
        view = QMatrix4x4()
        view.lookAt(center + QVector3D(2*sin(self.yaw), 2*cos(self.yaw), .85), center, QVector3D(0,0,1))
        gl.glMatrixMode(0x1700)  # model view
        stale = (230, 164, 71)
        live = [(198, 214, 240), (70, 112, 161), (37, 51, 73), (9, 173, 187), (121, 140, 160)]
        shown = self.preview or self.frames
        self.draw_arm(view, shown, [stale] * 5 if self.stale and not self.preview else live)
        gl.glLoadMatrixf((ct.c_float*16)(*view.data()))
        gl.glDisable(0x0B50)  # axes ignore lighting
        gl.glDisable(0x0B71)  # and stay visible through the arm
        gl.glLineWidth(3)
        labels = []
        screen = projection * view
        for origin, units, length in axis_frames(shown, self.tool):
            for (name, color), unit in zip(AXIS_COLORS, units):
                end = origin + unit * length
                gl.glColor4ub(*QColor(color).getRgb()[:3], 255)
                gl.glBegin(1)  # lines
                gl.glVertex3f(origin.x(), origin.y(), origin.z())
                gl.glVertex3f(end.x(), end.y(), end.z())
                gl.glEnd()
                point = screen.map(end)
                labels.append((name, color, (point.x() + 1) / 2 * self.width(), (1 - point.y()) / 2 * self.height()))
        painter = QPainter(self)
        font = QFont(painter.font())
        font.setBold(True)
        font.setPixelSize(15)
        painter.setFont(font)
        for name, color, x, y in labels:
            painter.setPen(QColor(color))
            painter.drawText(int(x) + 3, int(y) - 3, name)
        painter.setPen(QColor('#244367'))
        painter.drawText(8, self.height() - 10, '축  X 빨강 · Y 초록 · Z 파랑   |   큰 축 베이스 · 작은 축 그리퍼 끝')
        if self.preview:
            font.setPixelSize(17)
            painter.setFont(font)
            painter.setPen(QColor('#0f5f2a'))
            painter.drawText(10, 24, '시뮬레이션 · 실기 자세 아님 · 명령 미전송')
        painter.end()
