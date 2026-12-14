"""teamsodvir용 꼬치 집기. 기본은 조회와 계산만 하며 --run으로 한 번 움직인다.

새 터미널에서 teamsod 후 python3 -m takoyaki.pick.virtual --run
실물 DRL, TCP 변경, 디지털 출력은 사용하지 않는다.
"""
import argparse
import math
import os
import time

from scipy.spatial.transform import Rotation

from .config import DEFAULT_SCALE, HOME, P_GRIP, P_HOME, SPEEDS, target_pose

GRIPPER = "/onrobot/sendCommand"


def check_environment():
    """팀 도메인 30과 로컬 탐색 설정을 확인한다."""
    if os.getenv("ROS_DOMAIN_ID") != "30" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("새 터미널에서 teamsod를 먼저 실행하세요.")
    for name in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        if os.getenv(name):
            raise SystemExit(f"{name} 설정이 있어 가상 시험을 중단합니다.")


def rotation(pose):
    """Base 기준 자세의 마지막 세 각도(도)를 두산 ZYZ 회전으로 바꾼다."""
    return Rotation.from_euler("ZYZ", pose[3:], degrees=True)


def flange_target(pose, home_flange):
    """홈에서 측정한 그리퍼 끝과 플랜지의 고정 관계를 목표 자세에 적용한다."""
    # 홈에서 목표까지 그리퍼가 회전한 만큼 플랜지도 함께 회전한다.
    change = rotation(pose) * rotation(P_HOME).inv()
    offset = []
    for i in range(3):
        offset.append(home_flange[i] - P_HOME[i])
    xyz = change.apply(offset) + pose[:3]
    angles = (change * rotation(home_flange)).as_euler("ZYZ", degrees=True)
    return xyz.tolist() + angles.tolist()


def verify(actual, target):
    """위치 오차 1 mm 또는 회전 오차 1도를 넘으면 다음 동작을 막는다."""
    if len(actual) != 6 or not all(map(math.isfinite, actual)):
        raise SystemExit("가상 위치 응답 오류")
    distance = math.dist(actual[:3], target[:3])
    angle = math.degrees((rotation(actual).inv() * rotation(target)).magnitude())
    if distance > 1 or angle > 1:
        raise SystemExit(f"목표 불일치 {distance:.2f} mm, {angle:.2f}도")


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

    def plan(self, lift_mm):
        """기존 집기 교시점에서 플랜지 목표를 구하고 각 끝점의 도달 가능성을 검사한다."""
        from dsr_msgs2 import srv
        final = target_pose(lift_mm)
        self.ready()
        home = self.forward(HOME)
        across = P_GRIP[:2] + P_HOME[2:]
        above = P_GRIP.copy()
        above[2] = P_HOME[2]
        targets = [home]
        for pose in (across, above, P_GRIP, final):
            goal = flange_target(pose, home)
            result = self.call(srv.Ikin, "motion/ikin", pos=goal, sol_space=2, ref=0)
            verify(self.forward(result.conv_posj), goal)
            targets.append(goal)
        print("홈 → 열기 → XY 접근 → 방향 정렬 → 하강 → 닫기 → 상승")
        print(f"목표 높이 {final[2]:.2f} mm. 끝점 검사 완료, 충돌과 실제 파지는 미검증.")
        return targets

    def arrived(self, goal):
        """동기 이동 후 실제 가상 플랜지 위치를 확인한다."""
        from dsr_msgs2 import srv
        time.sleep(0.5)
        result = self.call(srv.GetCurrentPosx, "aux_control/get_current_posx", ref=0)
        verify(list(result.task_pos_info[0].data[:6]), goal)

    def grip(self, command):
        """가상 그리퍼가 열리거나 닫힐 때까지 기다린다."""
        from onrobot_rg_msgs.srv import SetCommand
        self.ready()
        self.call(SetCommand, GRIPPER, command=command)

    def line(self, label, goal, speed, acceleration):
        """플랜지를 Base 기준 절대좌표로 이동하고 도착을 검사한다."""
        from dsr_msgs2 import srv
        self.ready()
        print(label, flush=True)
        self.call(srv.MoveLine, "motion/move_line", pos=goal, ref=0, mode=0,
                  vel=speed, acc=acceleration, sync_type=0)
        self.arrived(goal)

    def run(self, targets, scale, lift_mm):
        """깨끗한 가상 장면에서 홈부터 한 사이클만 실행한다."""
        from dsr_msgs2 import srv
        home, across, above, down, up = targets
        home_speed, xy, align, vertical = SPEEDS[scale]
        self.ready()
        self.call(srv.MoveJoint, "motion/move_joint", pos=HOME, vel=float(home_speed),
                  acc=10.0, mode=0, sync_type=0)
        self.arrived(home)
        self.grip("o")
        self.line("XY 접근", across, xy, [60, 10])
        self.line("방향 정렬", above, align, [20, 6])
        self.line("집기 하강", down, vertical, [20, 6])
        self.grip("c")
        if lift_mm != 0:
            self.line("꼬치 상승", up, vertical, [20, 6])
        print("가상 팔과 그리퍼 동작 완료")


def main():
    """기본은 끝점 검사다. --run을 지정한 경우에만 가상 명령을 보낸다."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--run", action="store_true", help="가상 집기 한 번 실행")
    parser.add_argument("--speed", type=float, choices=list(SPEEDS), default=DEFAULT_SCALE)
    parser.add_argument("--lift-mm", type=float, help="상승 거리(mm), 생략하면 홈 높이")
    args = parser.parse_args()
    check_environment()
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node("pick_virtual", namespace="/dsr01/dsr_controller2")
    try:
        robot = VirtualPick(node)
        targets = robot.plan(args.lift_mm)
        if args.run:
            robot.run(targets, args.speed, args.lift_mm)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
