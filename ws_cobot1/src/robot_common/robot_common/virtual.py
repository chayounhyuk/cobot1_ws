"""가상 M0609(teamsodvir) 전용 부품: 가상 로봇 연결, 그리퍼-플랜지 좌표 변환, 관절 해 선택, 스플라인 재생과 도착 확인.

2026-12-16 다음 파일에서 같은 내용으로 옮겼다(원본은 각 step에 남아 있다).
  - step3 pick/virtual.py: flange_target, VirtualPick(꼬치 집기 전용 plan 제외)
  - step5 virtual/step5_plan.py: solve
  - step5 virtual/step5_virtual.py: move_joint, start_home, spline, duration
  - step5 virtual/katsuobushi_virtual.py: finger_angle, check_arrival, JOINT_SPEED, JOINT_ACCEL
가상 로봇에는 GripperDA_v1이 없어서, 실물 홈에서 잰 그리퍼-플랜지 관계로 좌표를 바꾼다.
실물 DRL, TCP 변경, 디지털 출력은 사용하지 않는다. 이 파일을 불러오는 것만으로는 ROS에 연결하지 않는다.
"""
import math
import time

from . import checks, motion_settings as settings
from .geometry import rotation, verify
from .poses import HOME, P_HOME

GRIPPER = "/onrobot/sendCommand"  # 가상 그리퍼 명령 서비스
JOINT_SPEED = 25.0  # 가상 관절 이동 속도(도/s)
JOINT_ACCEL = 30.0  # 가상 관절 이동 가속도(도/s²)


def flange_target(pose, home_flange):
    """그리퍼 TCP 자세 pose를 가상 플랜지 자세로 바꾼다. 홈에서 측정한 그리퍼 끝과 플랜지의 고정 관계를 쓴다."""
    # 홈에서 목표까지 그리퍼가 회전한 만큼 플랜지도 함께 회전한다.
    change = rotation(pose) * rotation(P_HOME).inv()
    offset = []
    for i in range(3):
        offset.append(home_flange[i] - P_HOME[i])
    xyz = change.apply(offset) + pose[:3]
    angles = (change * rotation(home_flange)).as_euler("ZYZ", degrees=True)
    return xyz.tolist() + angles.tolist()


def finger_angle(mm):
    """RG2 폭(mm)을 가상 gripper_virtual_node 입력(rad 글자)으로 바꾼다. 팀 RG2 드라이버의 폭 변환식을 적용한다."""
    # RG2 링크 길이와 간격(m), 영점 각도(rad)
    cosine = (mm / 2000 + 0.0144 - 0.108505 * math.cos(1.41371)) / 0.055
    angle = math.acos(cosine) - 0.76794
    if not -0.558505 <= angle <= 0.785398:
        raise ValueError("가상 RG2 관절 범위 초과")
    return str(angle)


class VirtualPick:
    """가상 팔과 가상 그리퍼만 제어한다."""

    def __init__(self, node):
        """서비스 연결을 재사용하며 네임스페이스는 팀 로봇으로 고정한다."""
        self.node = node
        self.clients = {}

    def call(self, service, path, **fields):
        """서비스가 하나일 때 한 번만 요청한다. fields는 요청에 넣을 설정값이다."""
        import rclpy
        if path not in self.clients:
            self.clients[path] = self.node.create_client(service, path)
        client = self.clients[path]
        if not client.wait_for_service(timeout_sec=4) or self.node.count_services(client.srv_name) != 1:
            raise SystemExit(f"서비스가 없거나 중복됨: {path}")
        if path == GRIPPER:
            self.check_gripper()
        future = client.call_async(service.Request(**fields))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=60)
        if not future.done():
            raise SystemExit(f"{path} 시간 초과. 진행 중일 수 있어 재전송하지 않습니다.")
        result = future.result()
        if not result or not result.success:
            raise SystemExit(f"{path} 실패")
        return result

    def check_gripper(self):
        """가상 노드의 서비스와 타입이 보일 때까지 최대 5초 동안 조회만 반복한다."""
        from rclpy.node import NodeNameNonExistentError

        expected = "onrobot_rg_msgs/srv/SetCommand"
        deadline = time.monotonic() + 5.0
        while True:
            try:
                services = self.node.get_service_names_and_types_by_node(
                    "gripper_virtual_node", "/dsr01")
            except NodeNameNonExistentError:
                reason = "/dsr01/gripper_virtual_node 노드를 찾지 못했습니다."
            else:
                reason = f"가상 노드에서 {GRIPPER} 서비스를 찾지 못했습니다."
                for name, types in services:
                    if name == GRIPPER:
                        if expected in types:
                            return
                        reason = f"{GRIPPER} 타입 불일치 (예상 {expected}, 조회 {types})"

            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise SystemExit(f"가상 그리퍼 확인 실패 (5초 경과). {reason}")
            time.sleep(min(0.2, remaining))

    def ready(self):
        """매 동작 전에 가상 시스템, 정지 상태, 자동 모드와 기본 플랜지를 확인한다."""
        from dsr_msgs2 import srv
        if self.call(srv.GetRobotSystem, "system/get_robot_system").robot_system != 1:
            raise SystemExit("가상 모드 미확인. 명령을 보내지 않습니다.")
        if self.call(srv.GetRobotState, "system/get_robot_state").robot_state != 1:
            raise SystemExit("가상 로봇 대기 상태 미확인")
        if self.call(srv.GetRobotMode, "system/get_robot_mode").robot_mode != 1:
            raise SystemExit("자동 모드 미확인")
        if self.call(srv.GetCurrentTcp, "tcp/get_current_tcp").info != "":
            raise SystemExit("기본 플랜지 TCP가 필요합니다. TCP를 변경하지 않았습니다.")
        self.check_gripper()

    def forward(self, joints):
        """관절각(도)으로 가상 플랜지의 Base 기준 좌표를 계산한다."""
        from dsr_msgs2 import srv
        result = self.call(srv.Fkin, "motion/fkin", pos=list(joints), ref=0)
        return list(result.conv_posx)

    def arrived(self, goal):
        """동기 이동 후 실제 가상 플랜지 위치를 확인한다(1 mm, 1도)."""
        from dsr_msgs2 import srv
        time.sleep(0.5)
        result = self.call(srv.GetCurrentPosx, "aux_control/get_current_posx", ref=0)
        verify(list(result.task_pos_info[0].data[:6]), goal)

    def grip(self, command):
        """가상 그리퍼에 명령 글자(finger_angle 결과)를 보내고 끝날 때까지 기다린다."""
        from onrobot_rg_msgs.srv import SetCommand
        self.ready()
        self.call(SetCommand, GRIPPER, command=command)

    def line(self, label, goal, speed, acceleration):
        """플랜지를 Base 기준 절대좌표로 직선 이동하고 도착을 검사한다."""
        from dsr_msgs2 import srv
        self.ready()
        print(label, flush=True)
        self.call(srv.MoveLine, "motion/move_line", pos=goal, ref=0, mode=0,
                  vel=speed, acc=acceleration, sync_type=0)
        self.arrived(goal)


def solve(robot, space, flange, previous):
    """고정 팔 배치(space)에서 직전 관절각(previous)에 가장 가까운 관절각을 선택하고 플랜지 복원 오차를 검사한다."""
    from dsr_msgs2 import srv
    result = robot.call(srv.Ikin, "motion/ikin", pos=flange, sol_space=space, ref=0)
    checks.check_values(result.conv_posj)
    joints = []
    for index, angle in enumerate(result.conv_posj):
        delta = math.remainder(angle - previous[index], 360)
        if abs(delta) > settings.MAX_CHANGE:
            raise SystemExit(f"가상 J{index+1} 급변 {delta:.2f}도")
        joints.append(previous[index] + delta)
    checks.limits(joints)
    verify(robot.forward(joints), flange)
    return joints


def check_arrival(robot, expected):
    """다음 단계 전에 가상 모델의 정지 상태와 도착 관절각(1도 이내)을 확인하고 관절각을 반환한다."""
    from dsr_msgs2 import srv
    robot.ready()
    joints = list(robot.call(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
    checks.limits(joints)
    if math.dist(joints, expected) > 1:
        raise SystemExit("가상 도착 관절각 불일치")
    return joints


def move_joint(robot, joints):
    """가상 제어기 확인 후 J1~6 목표 각도(도) 한 개로 관절 이동한다."""
    from dsr_msgs2 import srv
    robot.ready()
    robot.call(srv.MoveJoint, "motion/move_joint", pos=joints, vel=JOINT_SPEED,
               acc=JOINT_ACCEL, mode=0, sync_type=0)


def start_home(robot):
    """빈 가상 장면에서 홈을 맞추고 확인한 (관절각, 플랜지 좌표)를 반환한다."""
    move_joint(robot, HOME)
    return check_arrival(robot, HOME), robot.forward(HOME)


def spline(robot, points, target, duration):
    """검증된 가상 관절 표본(1~100개)을 지정 시간(초)에 연결하고 플랜지 도착을 확인한다."""
    from dsr_msgs2 import srv
    from std_msgs.msg import Float64MultiArray
    if not 1 <= len(points) <= 100:
        raise SystemExit("가상 스플라인 표본 개수 확인 필요")
    if len(points) == 1:
        move_joint(robot, points[0])
        robot.arrived(target)
        return
    messages = []
    for joints in points:
        messages.append(Float64MultiArray(data=joints))
    robot.ready()
    robot.call(srv.MoveSplineJoint, "motion/move_spline_joint",
               pos=messages, pos_cnt=len(points),
               vel=[JOINT_SPEED]*6, acc=[JOINT_ACCEL]*6,
               time=duration, mode=0, sync_type=0)
    robot.arrived(target)


def duration(before, target, previous, points, speed):
    """가상 재생 시간(초)을 거리(mm)와 관절별 누적 회전량(도)으로 추정한다. speed는 직선 속도(mm/s)다."""
    travel = [0.0] * 6
    for angles in points:
        for i in range(6):
            travel[i] += abs(angles[i] - previous[i])
        previous = angles
    linear_seconds = math.dist(before[:3], target[:3]) / speed
    joint_seconds = max(travel) / JOINT_SPEED
    # 기존 가상 재생용 최소 시간 1초와 여유 배율을 유지한다.
    return max(1.0, linear_seconds, joint_seconds) * 1.5
