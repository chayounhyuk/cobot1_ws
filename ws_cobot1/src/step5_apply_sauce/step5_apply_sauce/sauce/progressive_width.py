"""도포 중 Base TCP 의 진행 정도로 RG2 요청 폭을 계산한다 (2026-12-18 사인파: 진행 방향 거리 기준). 단위는 mm다."""
import math
import time

from . import real_config as config


# 2026-12-18 cha: 사인파 도포는 제어기가 경유점 사이를 곡선으로 보간하므로 경유점을 이은 선에서 조금 벗어날 수 있다.
TRACK_TOL_MM = 3.0  # TCP 가 도포 경로(경유점을 이은 선)에서 이만큼 넘게 벗어나면 조임 중단 (예전 지그재그는 1 mm)


class Stroke:
    """도포 경로의 진행 정도로 RG2 요청 폭을 정한다.

    2026-12-18 cha: 진행 정도는 시작점 → 끝점 방향(Base -Y, 70 mm)으로 얼마나 왔는지로 잰다.
    예전에는 지그재그 직선을 따라 간 길이로 쟀는데, 사인파는 실제 곡선이 경유점을 이은 선과 조금 달라
    길이로 재면 흔들린다. 진행 방향 거리는 곡선 모양과 상관없이 0 → 70 mm 로 늘어난다.
    """

    def __init__(self, start, goals):
        """도포 하강점(start)부터 마지막 경유점까지의 선분과 진행 방향을 준비한다."""
        self.hold = round(config.profile("hold") * 10)
        self.squeeze = round(config.profile("squeeze") * 10)
        self.lines = []
        a = start[:3]
        for goal in goals:
            b = goal[:3]
            length = math.dist(a, b)
            if not math.isfinite(length) or length <= 0 or b[2] != start[2]:
                raise ValueError("도포 직선 길이 또는 높이 오류")
            self.lines.append((a, b, length))
            a = b
        if not self.lines:
            raise ValueError("도포 경로 없음")
        self.origin = start[:3]
        self.length = math.dist(start[:3], goals[-1][:3])   # 진행 방향 전체 거리 (지금 70 mm)
        if self.length <= 0:
            raise ValueError("도포 시작점과 끝점이 같음")
        self.direction = [(goals[-1][i] - start[i]) / self.length for i in range(3)]

    def distance(self, xyz):
        """현재 TCP 가 진행 방향으로 온 거리(mm, 0 ~ length). 경로에서 TRACK_TOL_MM 넘게 벗어나면 중단."""
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            raise SystemExit("TCP 좌표 오류")
        nearest = math.inf
        for a, b, length in self.lines:
            delta = [b[i] - a[i] for i in range(3)]
            dot = sum((xyz[i] - a[i]) * delta[i] for i in range(3))
            fraction = min(1.0, max(0.0, dot / (length * length)))
            point = [a[i] + fraction * delta[i] for i in range(3)]
            nearest = min(nearest, math.dist(xyz, point))
        if nearest > TRACK_TOL_MM:
            raise SystemExit(f"TCP가 도포 경로에서 {TRACK_TOL_MM:g} mm 넘게 벗어남 ({nearest:.1f} mm)")
        progress = sum((xyz[i] - self.origin[i]) * self.direction[i] for i in range(3))
        return min(self.length, max(0.0, progress))

    def width(self, distance):
        """이동 거리 비율에 따라 요청 폭을 0.1 mm 단위 정수로 반환한다."""
        ratio = distance / self.length
        return round(self.hold - (self.hold - self.squeeze) * ratio)


SERVICE = "/onrobot/sendCommand"


def check_service(robot):
    """쓰기 요청 없이 동일한 형식의 RG2 서비스 하나가 있는지 확인한다."""
    from onrobot_rg_msgs.srv import SetCommand
    if SERVICE not in robot.clients:
        robot.clients[SERVICE] = robot.node.create_client(SetCommand, SERVICE)
    if not robot.clients[SERVICE].wait_for_service(timeout_sec=5) or robot.node.count_services(SERVICE) != 1:
        raise SystemExit(f"{SERVICE} 서비스 미발견 또는 중복")
    print(SERVICE, "발견 · 힘과 실제 폭은 현장 확인 필요")


def send(robot, width):
    """rg2_width_sender와 같은 숫자 문자열을 보낸다. 실패 시 재시도하지 않는다."""
    from onrobot_rg_msgs.srv import SetCommand
    if not round(config.profile("squeeze") * 10) <= width <= config.SERVICE_OPEN_MM * 10:
        raise SystemExit("도포 요청 폭 범위 초과")
    robot.call(SetCommand, SERVICE, command=str(width))
    print(f"RG2 요청 폭 {width / 10:.1f} mm · 실제 도달 미확인")


class Tracker:
    """DRL 종료를 기다리는 동안 실행 중인 팔의 위치를 조회한다."""

    def __init__(self, robot, start, goals):
        """이미 파지한 폭으로 시작하고 같은 폭은 재전송하지 않는다."""
        self.robot = robot
        self.stroke = Stroke(start, goals)
        self.last = self.stroke.hold
        self.end = None

    def update(self, distance):
        """위치 흔들림에 따른 재개방과 통신 지연에 따른 급조임을 방지한다."""
        width = self.stroke.width(distance)
        if width >= self.last:
            return
        if self.last - width > 10:
            raise SystemExit("위치 갱신 지연으로 요청 폭 변화가 1 mm 초과. 조임 중단")
        send(self.robot, width)
        self.last = width

    def collect(self, interval):
        """실행 중만 Base TCP를 읽고 실제 진행 거리에 맞춰 폭을 갱신한다."""
        robot = self.robot
        time.sleep(interval)
        pose = robot.call(robot.srv.GetCurrentPosx, "aux_control/get_current_posx", ref=0)
        state = robot.call(robot.srv.GetDrlState, "drl/get_drl_state").drl_state
        if state != 0:
            return
        distance = self.stroke.distance(pose.task_pos_info[0].data[:3])
        self.update(distance)
