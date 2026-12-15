"""
RViz 표시용 (그리퍼 + 직접교시 좌표): pick 자리 8개 / place 자리 8개 / 그리퍼에 잡힌 공

- 자리·놓인 공 : base_link 기준, 교시 좌표(TCP 위치)에 공 중심을 그림
- 잡힌 공     : link_6(플랜지) 기준 TCP 위치 -> 로봇팔을 따라 움직임
- 토픽 : /takoyaki_markers  (rviz/takoyaki_pick_and_place.rviz 설정에 이미 들어 있음)

공 마커는 자리마다 고정 ns/id 를 쓰고, 없어지면 DELETE 를 보내 RViz 에 잔상이 남지 않게 함.
"""
import threading

from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

MM = 0.001
COLOR_BALL = (0.85, 0.50, 0.18, 1.0)
COLOR_SAUCE = (0.35, 0.18, 0.08, 1.0)
COLOR_PICK_SPOT = (0.4, 0.8, 1.0, 0.5)
COLOR_PLACE_SPOT = (0.5, 1.0, 0.5, 0.5)
COLOR_TEXT_PICK = (0.4, 0.8, 1.0, 1.0)
COLOR_TEXT_PLACE = (0.5, 1.0, 0.5, 1.0)


class TakoyakiRvizMarkers:
    def __init__(self, node, pick_poses, place_poses, ball_d, tcp_z=208.4,
                 base_frame="base_link", flange_frame="link_6", rate_hz=5.0):
        self._node = node
        self._pick = pick_poses
        self._place = place_poses
        self._d = ball_d
        self._tcp_z = tcp_z
        self._base = base_frame
        self._flange = flange_frame
        self._period = 1.0 / rate_hz

        self._at_pick = [True] * len(pick_poses)
        self._at_place = [False] * len(place_poses)
        self._holding = False
        self._lock = threading.Lock()

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = node.create_publisher(MarkerArray, "/takoyaki_markers", qos)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        clear = MarkerArray()
        m = Marker()
        m.action = Marker.DELETEALL
        clear.markers.append(m)
        self._pub.publish(clear)
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._publish()

    def picked(self, i):
        with self._lock:
            self._at_pick[i] = False
            self._holding = True
        self._publish()

    def placed(self, i):
        with self._lock:
            self._at_place[i] = True
            self._holding = False
        self._publish()

    def _loop(self):
        while not self._stop.wait(self._period):
            self._publish()

    def _publish(self):
        with self._lock:
            at_pick, at_place, holding = list(self._at_pick), list(self._at_place), self._holding
        arr = MarkerArray()
        stamp = self._node.get_clock().now().to_msg()
        r = self._d / 2.0
        mid = [0]

        def add(m):
            m.header.stamp = stamp
            m.id = mid[0]
            mid[0] += 1
            arr.markers.append(m)

        def add_ball(ns, show, frame, x, y, cz, sauce_up=True):
            mks = self._ball_markers(frame, x, y, cz, sauce_up) if show else self._delete(ns)
            for k, m in enumerate(mks):
                m.ns, m.id = ns, k
                m.header.stamp = stamp
                m.frame_locked = frame == self._flange
                arr.markers.append(m)

        for kind, poses, filled, spot_c, text_c in (
                ("pick", self._pick, at_pick, COLOR_PICK_SPOT, COLOR_TEXT_PICK),
                ("place", self._place, at_place, COLOR_PLACE_SPOT, COLOR_TEXT_PLACE)):
            for i, p in enumerate(poses):
                x, y, z = p[0], p[1], p[2]
                spot = self._marker(f"{kind}_spots", Marker.CYLINDER, self._base, spot_c)
                spot.pose.position.x, spot.pose.position.y = x * MM, y * MM
                spot.pose.position.z = (z - r) * MM
                spot.scale.x = spot.scale.y = (self._d + 6.0) * MM
                spot.scale.z = 1.0 * MM
                add(spot)
                t = self._marker(f"{kind}_ids", Marker.TEXT_VIEW_FACING, self._base, text_c)
                t.pose.position.x, t.pose.position.y = x * MM, y * MM
                t.pose.position.z = (z + r + 15.0) * MM
                t.scale.z = 14.0 * MM
                t.text = f"{'P' if kind == 'pick' else 'T'}{i}"
                add(t)
                add_ball(f"ball_{kind}_{i}", filled[i], self._base, x, y, z)

        # 잡힌 공: 플랜지 기준 +Z 가 아래(공 쪽) → 소스(윗면)는 플랜지 쪽(z 작은 쪽)
        add_ball("ball_held", holding, self._flange, 0.0, 0.0, self._tcp_z, sauce_up=False)
        self._pub.publish(arr)

    def _marker(self, ns, mtype, frame, color):
        m = Marker()
        m.header.frame_id = frame
        m.ns = ns
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def _delete(self, ns):
        out = []
        for _ in range(2):
            m = Marker()
            m.header.frame_id = self._base
            m.ns = ns
            m.action = Marker.DELETE
            out.append(m)
        return out

    def _ball_markers(self, frame, x, y, cz, sauce_up=True):
        r = self._d / 2.0
        ball = self._marker("", Marker.SPHERE, frame, COLOR_BALL)
        ball.pose.position.x, ball.pose.position.y, ball.pose.position.z = x * MM, y * MM, cz * MM
        ball.scale.x = ball.scale.y = ball.scale.z = self._d * MM
        sauce = self._marker("", Marker.SPHERE, frame, COLOR_SAUCE)
        sauce.pose.position.x, sauce.pose.position.y = x * MM, y * MM
        sauce.pose.position.z = (cz + (r if sauce_up else -r) * 0.55) * MM
        sauce.scale.x = sauce.scale.y = self._d * 0.8 * MM
        sauce.scale.z = self._d * 0.25 * MM
        return [ball, sauce]
