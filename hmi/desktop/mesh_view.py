"""Desktop OpenGL compatibility renderer for the bundled M0609 mesh only."""
import ctypes as ct
import json
from math import cos, pi, radians, sin
from pathlib import Path
import struct

from PyQt5.QtGui import QColor, QFont, QMatrix4x4, QQuaternion, QOpenGLContext, QPainter, QSurfaceFormat, QVector3D, QVector4D
from PyQt5.QtWidgets import QApplication, QOpenGLWidget
from PyQt5.QtCore import Qt, QTimer

import kitchen_scene as ks
import workcell
from cell_tracker import CellTracker, GRIPS, pinch, pose_matrix
from robot_view import AXIS_COLORS, TOOL_LENGTH, RobotView, arm_frames, axis_frames, rg2_links, RG2_OPEN, width_to_q

MODEL = Path(__file__).resolve().parents[1] / 'src/assets/m0609/visual.glb'
RG2 = MODEL.parents[1] / 'rg2/visual.glb'
# Default view, closer than the web RobotScene so the 30 mm balls can be seen: target (m), distance (m), elevation (deg), vertical FOV (deg).
CAMERA_TARGET = (.42, .1, .25)
CAMERA_DISTANCE = 1.85
CAMERA_ELEVATION = 24
CAMERA_FOV = 36


def read_glb(path):
    with path.open('rb') as stream:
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
        part = scene['meshes'][node['mesh']]['primitives'][0]
        attributes = part['attributes']
        vertices = buffer(attributes['POSITION'], 5126, 12)
        normals = buffer(attributes['NORMAL'], 5126, 12)
        indices = buffer(part['indices'], 5123, 2)
        if len(vertices) != len(normals) or max(memoryview(indices).cast('H')) >= len(vertices)//12:
            raise ValueError('Invalid indices')
        yield node['name'], part['material'], vertices, normals, indices


def read_model():
    for name, material, vertices, normals, indices in read_glb(MODEL):
        index = int(name.split('_')[1])
        if index not in range(7):
            raise ValueError('Unexpected part')
        yield index, material, vertices, normals, indices


def read_gripper():
    return {name.removeprefix('rg2_'): (material, vertices, normals, indices)
            for name, material, vertices, normals, indices in read_glb(RG2)}


def robot_view():
    if QApplication.platformName() in ('xcb', 'wayland', 'wayland-egl'):
        try:
            context = QOpenGLContext()
            if context.create() and not context.isOpenGLES() and context.format().profile() != QSurfaceFormat.CoreProfile:
                return MeshView(ct.CDLL('libGL.so.1'), list(read_model()), read_gripper())
        except (OSError, ValueError, KeyError, IndexError, struct.error):
            pass
    return RobotView()


def mix(a, b, t):
    return tuple(int(x + (y - x) * t) for x, y in zip(a, b))


class MeshView(QOpenGLWidget):
    mousePressEvent = RobotView.mousePressEvent
    mouseReleaseEvent = RobotView.mouseReleaseEvent
    mouseMoveEvent = RobotView.mouseMoveEvent

    def __init__(self, gl, parts, gripper):
        super().__init__()
        fmt = QSurfaceFormat()
        fmt.setVersion(2, 1)
        fmt.setDepthBufferSize(24)
        fmt.setSamples(4)
        self.setFormat(fmt)
        self.setMinimumSize(300, 165)
        self.gl, self.parts, self.gripper = gl, parts, gripper
        self.frames = []
        self.preview = []
        self.tool = TOOL_LENGTH
        self.last_x = None
        self.yaw = pi / 2  # camera on +X, looking at the front of the robot and the props
        self.stale = False
        self.scene = ks.build(None)
        self.finger = RG2_OPEN
        self.tcp_name = None     # controller's current TCP name; None = not received
        self.process_step = ''   # /kitchen/step from the integrated code
        self.hand = workcell.resolve(ks.TOOL_SET, None, '')
        self.rg2 = None           # (width, grip, busy); None = no gripper reading (mock): the scene follows the plan
        self.alarm = False        # grip-failure popup is up
        self.raw_scene = None
        self.tracker = CellTracker()
        self.clock = QTimer(self)  # only runs while something falls, slides or fades
        self.clock.setInterval(33)
        self.clock.timeout.connect(self.animate)
        f = ct.c_float
        for name, args in (('glVertex3f', [f]*3), ('glNormal3f', [f]*3), ('glLineWidth', [f]),
                           ('glColor4ub', [ct.c_ubyte]*4)):
            getattr(gl, name).argtypes = args

    def set_joints(self, joints, stale=False):
        if joints is not None:
            self.frames = list(arm_frames(joints))
        self.stale = stale
        self.track()
        self.update()

    def set_preview(self, joints):
        """Simulation pose shown in place of the received pose; None returns to the robot."""
        self.preview = list(arm_frames(joints)) if joints is not None else []
        self.update()

    def mouseDoubleClickEvent(self, event):
        self.yaw = pi / 2  # back to the front view
        self.update()

    def set_finger(self, width, grip=None, busy=False):
        """RG2 fingertip width in mm, grip detected and moving, from the Compute Box; None keeps the open pose."""
        rg2 = None if width is None else (width, bool(grip), bool(busy))
        if rg2 != self.rg2:
            self.finger, self.rg2 = width_to_q(width), rg2
            self.track()
            self.update()

    def set_alarm(self, alarm):
        """A grip-failure popup is waiting (bridge gripAlarm): the object is not in the hand."""
        if bool(alarm) != self.alarm:
            self.alarm = bool(alarm)
            self.track()
            self.update()

    def flange(self, frames=None):
        position, rotation = (frames or self.frames)[-1]
        return pose_matrix(position * 1000, rotation)

    def track(self):
        """Move balls, tools, knob and oil with the real arm and gripper (only with live readings)."""
        if self.rg2 is None or not self.frames or self.stale:
            return
        width, grip, busy = self.rg2
        self.tracker.update(self.flange(), width, grip, busy, self.tcp_name or '', self.raw_scene, self.process_step, self.alarm)
        if self.tracker.animating() and not self.clock.isActive():
            self.clock.start()

    def animate(self):
        if not self.tracker.animating():
            self.clock.stop()
        self.update()

    def held_tool(self):
        """Tool drawn in the hand: really gripped, or by plan while there are no live readings."""
        return self.tracker.tool if self.tracker.live else self.hand['tool'] if self.hand['tool'] in GRIPS else ''

    def set_scene(self, scene):
        """Takoyaki props from the order's step progress (dict from the operator API, or None)."""
        self.raw_scene = scene
        self.scene = ks.build(scene)
        self.resolve_hand()
        self.track()
        self.update()

    def set_tool_state(self, tcp_name, process_step=''):
        """Controller TCP name and the process step topic: which tool is drawn and where the TCP axes sit."""
        if (tcp_name, process_step) != (self.tcp_name, self.process_step):
            self.tcp_name, self.process_step = tcp_name, process_step or ''
            self.resolve_hand()
            self.track()
            self.update()

    def resolve_hand(self):
        # The process step topic is the real step; the order plan step is only an estimate.
        step = self.process_step or self.scene.step
        self.hand = workcell.resolve(ks.TOOL_SET, self.tcp_name, step)
        tools = ks.TOOL_SET['tools']
        self.tool = self.hand['tcp'] or tools[ks.TOOL_SET['default']]['tcp'] or TOOL_LENGTH

    def hand_caption(self):
        tools = ks.TOOL_SET['tools']
        hand = self.hand
        text = f"TCP 기준 {tools[hand['tcp_tool']]['name']}"
        if self.tcp_name:
            text += f' ({self.tcp_name})'
        held = self.held_tool()
        if held and (self.tracker.live or held != hand['tcp_tool']):
            text += f" · 손에 {tools[held]['name']}"
        if self.process_step:
            text += f' · 공정 {self.process_step}'
        notes = [hand['note'], ks.CELL_ERROR, ks.TOOL_ERROR]
        missing = [item['name'] for item in ks.ITEMS if item['at'] is None]
        if missing:
            notes.append('위치 미입력 ' + ', '.join(missing))
        return text + ''.join(f'   ·   {n}' for n in notes if n)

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
        flange = QMatrix4x4(view)
        flange.translate(position)
        flange.rotate(rotation)
        for part, local in rg2_links(self.finger):
            material, vertices, normals, indices = self.gripper[part]
            gl.glLoadMatrixf((ct.c_float*16)(*(flange * local).data()))
            gl.glColor4ub(*(colors[2] if material else colors[4]), alpha)
            gl.glVertexPointer(3, 0x1406, 0, vertices)
            gl.glNormalPointer(0x1406, 0, normals)
            gl.glDrawElements(4, len(indices)//2, 0x1403, indices)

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

    def place(self, view, centre_mm, rotation=None):
        matrix = QMatrix4x4(view)
        matrix.translate(*(v / 1000 for v in centre_mm))
        if rotation is not None:
            matrix.rotate(rotation)
        self.gl.glLoadMatrixf((ct.c_float*16)(*matrix.data()))

    def sphere(self, radius, top, bottom, squash=1., rings=10, sectors=16):
        """Sphere in the current frame; the +Z half uses top, the -Z half bottom."""
        gl = self.gl
        for ring in range(rings):
            gl.glColor4ub(*(top if ring >= rings // 2 else bottom), 255)
            gl.glBegin(8)  # quad strip
            for sector in range(sectors + 1):
                around = 2 * pi * sector / sectors
                for lat in (ring + 1, ring):
                    phi = pi * lat / rings - pi / 2
                    n = (cos(phi) * cos(around), cos(phi) * sin(around), sin(phi))
                    gl.glNormal3f(*n)
                    gl.glVertex3f(n[0] * radius, n[1] * radius, n[2] * radius * squash)
            gl.glEnd()

    def cylinder(self, radius, z0, z1, color, sectors=24):
        gl = self.gl
        gl.glColor4ub(*color, 255)
        gl.glBegin(8)
        for sector in range(sectors + 1):
            around = 2 * pi * sector / sectors
            x, y = cos(around), sin(around)
            gl.glNormal3f(x, y, 0)
            gl.glVertex3f(x * radius, y * radius, z1)
            gl.glVertex3f(x * radius, y * radius, z0)
        gl.glEnd()
        gl.glBegin(6)  # top cap
        gl.glNormal3f(0, 0, 1)
        gl.glVertex3f(0, 0, z1)
        for sector in range(sectors + 1):
            around = -2 * pi * sector / sectors
            gl.glVertex3f(cos(around) * radius, sin(around) * radius, z1)
        gl.glEnd()

    def draw_floor(self, view):
        """Table grid like the web view: 2.55 m square, 24 cells, centre lines darker."""
        gl = self.gl
        gl.glLoadMatrixf((ct.c_float*16)(*view.data()))
        gl.glDisable(0x0B50)  # lighting
        gl.glLineWidth(1)
        half, cells, z = 1.275, 24, ks.FLOOR / 1000
        gl.glBegin(1)  # lines
        for i in range(cells + 1):
            t = -half + 2 * half * i / cells
            gl.glColor4ub(*((107, 134, 164) if i == cells // 2 else (170, 191, 214)), 255)
            gl.glVertex3f(t, -half, z)
            gl.glVertex3f(t, half, z)
            gl.glVertex3f(-half, t, z)
            gl.glVertex3f(half, t, z)
        gl.glEnd()
        gl.glEnable(0x0B50)

    def cone(self, r0, r1, z0, z1, color, sectors=28):
        """Frustum in the current frame: radius r0 at z0, r1 at z1, with a top cap."""
        gl = self.gl
        gl.glColor4ub(*color, 255)
        slope = (r0 - r1) / max(1e-6, z1 - z0)
        gl.glBegin(8)
        for sector in range(sectors + 1):
            around = 2 * pi * sector / sectors
            x, y = cos(around), sin(around)
            gl.glNormal3f(x, y, slope)
            gl.glVertex3f(x * r1, y * r1, z1)
            gl.glVertex3f(x * r0, y * r0, z0)
        gl.glEnd()
        gl.glBegin(6)
        gl.glNormal3f(0, 0, 1)
        gl.glVertex3f(0, 0, z1)
        for sector in range(sectors + 1):
            around = -2 * pi * sector / sectors
            gl.glVertex3f(cos(around) * r1, sin(around) * r1, z1)
        gl.glEnd()

    def mould(self, view, centre, holes, color, oiled=()):
        """Purple silicone 4-hole mould: a low dish with darker cups; oiled cups turn gold."""
        x, y, top = centre
        self.place(view, (x, y, top - 18))
        self.cone(.062, .058, 0, .02, color)
        cup = tuple(max(0, int(c * .78)) for c in color)
        for i, hole in enumerate(holes):
            self.place(view, (hole[0], hole[1], top + 2.2))
            self.cylinder(.0165, 0, .0006, mix(cup, (226, 188, 64), oiled[i] if i < len(oiled) else 0.))

    def gas_knob(self, view, knob, turn):
        """Upside-down red cup with a white foam handle that turns 90 degrees, clockwise from above to light and tick marks."""
        x, y, top = knob['at'][0], knob['at'][1], knob.get('base_z', knob['at'][2] - 35)
        bottom = knob.get('cup_bottom_z', ks.FLOOR + 30)
        r_bottom, r_top = knob.get('cup_bottom_d', 100) / 2000, knob.get('cup_top_d', 78) / 2000
        self.place(view, (x, y, bottom))
        self.cone(r_bottom, r_top, 0, (top - bottom) / 1000, (214, 40, 44))
        self.cone(r_bottom + .012, r_bottom, 0, .002, (230, 60, 60))  # red tape at the foot
        start = knob.get('dial_start_deg', -45)
        self.gl.glColor4ub(30, 30, 30, 255)
        for step in range(13):  # dial marks on the board, 90 degrees
            angle = start - 7.5 * step
            self.place(view, (x, y, bottom), QQuaternion.fromAxisAndAngle(0, 0, 1, angle))
            long = step in (0, 12)
            self.box((.018 if long else .01, .003 if not long else .008, .001), (r_bottom + .02, 0, .001))
        self.place(view, (x, y, top), QQuaternion.fromAxisAndAngle(0, 0, 1, start - 90 * turn))
        self.gl.glColor4ub(246, 246, 246, 255)
        self.box((.06, .022, .038), (0, 0, .019))  # white foam handle
        self.gl.glColor4ub(20, 20, 20, 255)
        self.box((.004, .023, .012), (.02, 0, .026))  # black pointer mark

    def bottle(self, profile, grip_height, width, color, alpha=255, open_top=False, sectors=28):
        """Lathe shape from [(height, diameter)] mm; pressed flat between the fingers at grip_height."""
        gl = self.gl
        fine = [profile[0]]
        for (h0, d0), (h1, d1) in zip(profile, profile[1:]):
            n = max(1, int((h1 - h0) / 8))
            fine += [(h0 + (h1 - h0) * k / n, d0 + (d1 - d0) * k / n) for k in range(1, n + 1)]
        gl.glColor4ub(*(int(c) for c in color), int(alpha))
        rings = [(h / 1000, pinch(h, grip_height, d / 2, width) / 1000, d / 2000) for h, d in fine]
        for (z0, a0, b0), (z1, a1, b1) in zip(rings, rings[1:]):
            slope = (b0 - b1) / max(1e-6, z1 - z0)
            gl.glBegin(8)
            for sector in range(sectors + 1):
                around = 2 * pi * sector / sectors
                x, y = cos(around), sin(around)
                gl.glNormal3f(x, y, slope)
                gl.glVertex3f(x * a1, y * b1, z1)
                gl.glVertex3f(x * a0, y * b0, z0)
            gl.glEnd()
        for (z, a, b), up in ((rings[0], -1), *(() if open_top else ((rings[-1], 1),))):
            gl.glBegin(6)
            gl.glNormal3f(0, 0, up)
            gl.glVertex3f(0, 0, z)
            for sector in range(sectors + 1):
                around = up * 2 * pi * sector / sectors
                gl.glVertex3f(cos(around) * a, sin(around) * b, z)
            gl.glEnd()

    def draw_item(self, view, item, width=None):
        x, y, z = item['at']
        color = tuple(int(c) for c in item['color'])
        shape, size = item['shape'], item['size']
        self.place(view, (x, y, z))
        if shape == 'cylinder':
            self.cylinder(size[0] / 2000, 0, size[1] / 1000, color)
        elif shape == 'cone':
            self.cone(size[0] / 2000, size[1] / 2000, 0, size[2] / 1000, color)
        elif shape == 'bottle':
            grip = GRIPS[item['tool']]['pose'][2] - z if item.get('tool') else 0
            self.bottle(item['profile'], grip, width, color, item.get('alpha', 255), item.get('open', False))
        else:
            self.gl.glColor4ub(*color, int(item.get('alpha', 255)))
            self.box(tuple(v / 1000 for v in size), (0, 0, size[2] / 2000))

    def draw_kitchen(self, view, tool_frame):
        """Stove, griddle, tray, plate and takoyaki in the robot base frame (team-taught mm points)."""
        scene, live = self.scene, self.tracker.live
        flange = pose_matrix(tool_frame[0] * 1000, tool_frame[1])
        knob_turn = self.tracker.knob if live else scene.knob
        oil = [self.tracker.ramp(t) for t in self.tracker.oil] if live else [float(i < scene.oiled) for i in range(ks.BALLS)]
        pan_x = sum(p[0] for p in ks.PAN) / 4
        pan_y = sum(p[1] for p in ks.PAN) / 4
        cell = ks.CELL
        pan_top = cell['pan'].get('top', min(p[2] for p in ks.PAN) - ks.BALL_D / 2)
        stove_top = cell['gas_knob'].get('base_z', ks.KNOB[2] - 18)
        self.place(view, (0, 0, 0))
        if cell['stove']:  # old assumed stove; workcell.yaml stove: false when the real cell has none
            self.gl.glColor4ub(150, 157, 168, 255)
            self.box((.13, .27, (stove_top - ks.FLOOR) / 1000), (pan_x / 1000, (pan_y - 90) / 1000, (stove_top + ks.FLOOR) / 2000))
            self.gl.glColor4ub(58, 62, 70, 255)
            self.box((.115, .115, (pan_top - stove_top) / 1000), (pan_x / 1000, pan_y / 1000, (pan_top + stove_top) / 2000))
        if cell['stove']:
            if knob_turn >= .95:
                self.place(view, (pan_x, pan_y, stove_top))
                self.cylinder(.068, 0, .004, (255, 128, 24))
            for i, hole in enumerate(ks.PAN):
                self.place(view, (hole[0], hole[1], pan_top))
                self.cylinder(.019, 0, .0015, mix((30, 32, 38), (226, 188, 64), oil[i]))
            knob = QQuaternion.fromAxisAndAngle(0, 0, 1, 90 * knob_turn)
            self.place(view, (ks.KNOB[0], ks.KNOB[1], stove_top), knob)
            self.cylinder(.016, 0, .026, (40, 40, 44))
            self.gl.glColor4ub(230, 40, 40, 255)
            self.box((.026, .006, .004), (.006, 0, .028))
        else:
            # Both purple 4-hole moulds look the same; only the taught one shows oil and balls.
            color = tuple(int(c) for c in cell['pan'].get('color', (176, 150, 225)))
            for holes, oiled in ((ks.PAN, oil), (ks.PAN2, ())):
                if not holes:
                    continue
                cx = sum(h[0] for h in holes) / len(holes)
                cy = sum(h[1] for h in holes) / len(holes)
                self.mould(view, (cx, cy, pan_top), holes, color, oiled)
            self.gas_knob(view, cell['gas_knob'], knob_turn)
        tray_x = sum(p[0] for p in ks.TRAY) / 4
        tray_y = sum(p[1] for p in ks.TRAY) / 4
        tray_top = min(p[2] for p in ks.TRAY) - ks.BALL_D / 2
        self.place(view, (0, 0, 0))
        self.gl.glColor4ub(*(int(c) for c in ks.CELL['tray'].get('color', (196, 160, 112))), 255)
        self.box((.05, .14, (tray_top - ks.FLOOR) / 1000), (tray_x / 1000, tray_y / 1000, (tray_top + ks.FLOOR) / 2000))
        if cell['plate']['diameter']:
            self.place(view, (ks.PLATE[0], ks.PLATE[1], ks.PLATE[2]))
            self.cylinder(cell['plate']['diameter'] / 2000, 0, .006, (246, 246, 240))
        raw, cooked, sauce = (240, 214, 140), (176, 98, 36), (88, 42, 18)
        balls = self.tracker.view(flange) if live else scene.balls
        for ball in balls:
            rotation = ball.turn or QQuaternion.fromAxisAndAngle(1, 0, 0, 180 * ball.flip)
            self.place(view, ball.centre, rotation)  # raw all over until it is rolled; the griddle side browns most
            self.sphere(ks.BALL_D / 2000, mix(raw, cooked, .7 * ball.flip), mix(raw, cooked, ball.flip))
            if ball.sauce:
                self.place(view, (ball.centre[0], ball.centre[1], ball.centre[2] + ks.BALL_D * .32))
                self.sphere(ks.BALL_D * .45 / 1000 * float(ball.sauce), sauce, sauce, .35)
        flakes = self.tracker.ramp(self.tracker.flakes) if live else 0.
        if flakes:
            for i, ball in enumerate(b for b in balls if b.where == 'plate'):
                for k in range(5):
                    angle = 72 * k + 25 * i
                    self.place(view, (ball.centre[0] + 8 * cos(radians(angle)), ball.centre[1] + 8 * sin(radians(angle)),
                                      ball.centre[2] + 13.5), QQuaternion.fromEulerAngles(18, 0, angle))
                    self.gl.glColor4ub(*((244, 150, 70), (250, 190, 90), (226, 110, 50))[k % 3], 255)
                    self.box((.009 * flakes, .006 * flakes, .0008), (0, 0, .001))
        held, clear = self.held_tool(), []
        for item in ks.ITEMS:
            if item['at'] is None or (item.get('when') == 'flakes' and not flakes):
                continue  # not placed yet, or only there after the step that makes it
            place, width, tool = view, None, item.get('tool')
            if tool:
                move = self.tracker.tool_matrix(tool, flange, held == tool)
                shift = move.column(3)
                move.setColumn(3, QVector4D(shift.x() / 1000, shift.y() / 1000, shift.z() / 1000, 1))
                place, width = view * move, self.tracker.squeeze(tool)
            if item.get('alpha', 255) < 255:
                clear.append((place, item, width))
            else:
                self.draw_item(place, item, width)
        if clear:  # see-through bottles last
            self.gl.glEnable(0x0BE2)
            self.gl.glBlendFunc(0x0302, 0x0303)
            self.gl.glDepthMask(0)
            for args in clear:
                self.draw_item(*args)
            self.gl.glDepthMask(1)
            self.gl.glDisable(0x0BE2)

    def paintGL(self):
        gl = self.gl
        self.reset_state()
        background = (.85, .95, .87, 1) if self.preview else (.82, .89, .97, 1)
        gl.glClearColor(*(ct.c_float(v) for v in background))
        gl.glClear(0x4100)
        if not self.frames:
            return
        # Fixed front view from +X; drag turns about Z.
        aspect = self.width() / max(1, self.height())
        center = QVector3D(*CAMERA_TARGET)
        projection = QMatrix4x4()
        projection.perspective(CAMERA_FOV, aspect, .05, 20)
        gl.glMatrixMode(0x1701)  # projection
        gl.glLoadMatrixf((ct.c_float*16)(*projection.data()))
        view = QMatrix4x4()
        level = CAMERA_DISTANCE * cos(radians(CAMERA_ELEVATION))
        eye = center + QVector3D(level*sin(self.yaw), level*cos(self.yaw), CAMERA_DISTANCE * sin(radians(CAMERA_ELEVATION)))
        view.lookAt(eye, center, QVector3D(0,0,1))
        gl.glMatrixMode(0x1700)  # model view
        stale = (230, 164, 71)
        live = [(198, 214, 240), (70, 112, 161), (32, 34, 38), (9, 173, 187), (204, 206, 210)]
        shown = self.preview or self.frames
        self.draw_floor(view)
        self.draw_arm(view, shown, [stale] * 5 if self.stale and not self.preview else live)
        self.draw_kitchen(view, shown[-1])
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
        painter.drawText(8, self.height() - 10, '축  X 빨강 · Y 초록 · Z 파랑   |   큰 축 베이스 · 작은 축 지금 TCP   |   드래그 회전 · 더블클릭 정면')
        painter.setPen(QColor('#5a3412'))
        caption = ks.caption(self.scene)
        if self.tracker.live:
            caption = caption.replace('예정 시간 기준', '실제 TCP·그리퍼 기준')
            held = self.tracker.held()
            caption += ' · 공 ' + ({'gripper': '그리퍼로 잡음', 'skewer': '송곳에 꽂힘'}[held['held']] if held else '안 잡음')
        painter.drawText(8, self.height() - 32, caption)
        painter.setPen(QColor('#874200' if self.hand['note'] or ks.CELL_ERROR or ks.TOOL_ERROR else '#244367'))
        painter.drawText(8, self.height() - 54, self.hand_caption())
        if self.preview:
            font.setPixelSize(17)
            painter.setFont(font)
            painter.setPen(QColor('#0f5f2a'))
            painter.drawText(10, 24, '시뮬레이션 · 실기 자세 아님 · 명령 미전송')
        painter.end()
