"""Base TCP를 지그재그 위에 투영해 RG2 요청 폭을 계산한다. 경로 길이와 좌표 단위는 mm다."""
import math
import time

from . import real_config as config


class Stroke:
    """지그재그 각 선분의 시작 거리와 전체 길이를 보관한다."""

    def __init__(self, start, goals):
        """도포 하강점부터 마지막 직선까지의 누적 길이를 준비한다."""
        self.hold = round(config.profile("hold") * 10)
        self.squeeze = round(config.profile("squeeze") * 10)
        self.length = 0.0
        self.lines = []
        a = start[:3]
        for goal in goals:
            b = goal[:3]
            length = math.dist(a, b)
            if not math.isfinite(length) or length <= 0 or b[2] != start[2]:
                raise ValueError("도포 직선 길이 또는 높이 오류")
            self.lines.append((a, b, length, self.length))
            self.length += length
            a = b
        if not self.lines:
            raise ValueError("도포 경로 없음")

    def distance(self, xyz):
        """현재 TCP에서 가장 가까운 선분 위의 점까지 진행한 거리를 계산한다."""
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            raise SystemExit("TCP 좌표 오류")
        nearest = math.inf
        progress = 0.0
        for a, b, length, offset in self.lines:
            delta = [b[i] - a[i] for i in range(3)]
            dot = sum((xyz[i] - a[i]) * delta[i] for i in range(3))
            fraction = min(1.0, max(0.0, dot / (length * length)))
            point = [a[i] + fraction * delta[i] for i in range(3)]
            error = math.dist(xyz, point)
            if error < nearest:
                nearest = error
                progress = offset + length * fraction
        if nearest > 1.0:
            raise SystemExit("TCP가 도포 경로에서 1 mm 넘게 벗어남")
        return progress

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
