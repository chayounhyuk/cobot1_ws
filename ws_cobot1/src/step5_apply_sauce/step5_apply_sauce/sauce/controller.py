"""실물 도포와 단독 시험에서 공유하는 제어기 연결 및 홈 자세 검사."""
import math
import time

from robot_common import checks
from robot_common.connection import RobotLink
from robot_common.poses import HOME, P_HOME

from . import approach


class SauceRobot(RobotLink):
    """강의실에서 서비스 제공자가 없거나 중복되면 전송을 거부한다."""

    def call(self, service, path, **fields):
        """각 요청 전에 해당 서비스 제공자가 하나인지 확인한다."""
        if path not in self.clients:
            self.clients[path] = self.node.create_client(service, path)
        client = self.clients[path]
        if not client.wait_for_service(timeout_sec=5) or self.node.count_services(client.srv_name) != 1:
            raise SystemExit(f"{path} 서비스 미발견 또는 중복")
        return super().call(service, path, **fields)


def confirm(label):
    """실물 장비와 경로, 작업 공간 점검을 마친 작업자만 전송을 승인한다."""
    print(label, "· Ctrl+C나 통신 종료는 로봇을 정지시키지 않습니다.")
    if input("동일 로봇·RG2 단독 제어, 통 지지와 경로 간섭 확인 후 GO 입력 > ").strip() != "GO":
        raise SystemExit("취소")


def predict_home(robot, joints, actual, goals):
    """홈 복귀 직선 경로를 현재 팔 배치로 계산해 마지막 관절각을 대조한다."""
    srv = robot.srv
    space = robot.call(srv.GetCurrentSolutionSpace, "aux_control/get_current_solution_space").sol_space
    if not 0 <= space <= 7:
        raise SystemExit("팔 배치 조회 실패")

    def inverse(pose):
        """Base TCP 자세를 현재 팔 배치의 관절각으로 변환한다."""
        return list(robot.call(srv.Ikin, "motion/ikin", pos=pose, sol_space=space, ref=0).conv_posj)

    def forward(angles):
        """현재 TCP 설정으로 관절각을 Base 자세로 변환한다."""
        return list(robot.call(srv.Fkin, "motion/fkin", pos=angles, ref=0).conv_posx)

    end = approach.predict(actual, joints, goals, inverse, forward)
    if math.dist(end, HOME) > 0.2:
        raise SystemExit("예상 홈 관절각 불일치")
    return end


def wait_home(robot):
    """홈 전용으로 DRL 실행과 종료를 확인하고 실제 홈 관절각과 TCP를 읽는다."""
    limit = time.monotonic() + 120
    playing = False
    while time.monotonic() < limit:
        state = robot.call(robot.srv.GetDrlState, "drl/get_drl_state").drl_state
        if state == 0:
            playing = True
        elif state in (1, 3) and playing:
            joints, pose = checks.snapshot(robot, P_HOME)
            if math.dist(joints, HOME) > 0.2:
                raise SystemExit("실제 홈 관절각 불일치")
            return joints, pose
        elif state not in (1, 3):
            raise SystemExit("홈 이동 상태 미확인")
        time.sleep(0.4)  # 2026-12-18 cha: 0.25 → 0.4 (드라이버 조회 줄이기)
    raise SystemExit("홈 이동 시간 초과. 계속 움직일 수 있습니다.")


def unchanged(robot, pose, joints):
    """승인 또는 출력 변경 중 위치와 관절각이 달라지면 중단한다."""
    latest, _ = checks.snapshot(robot, pose)
    if math.dist(latest, joints) > 0.2:
        raise SystemExit("검사 후 관절각 변경")


def route(joints, actual):
    """홈이면 생략하고, 아니면 현재와 홈 중 높은 Z에서 수평 이동과 회전을 계획한다."""
    checks.limits(joints)
    checks.check_values(actual)
    if math.dist(joints, HOME) <= 0.2:
        checks.verify(actual, P_HOME)
        return []
    goals = approach.route(actual, P_HOME)
    if not goals:
        raise SystemExit("TCP는 홈 근처지만 홈 관절각이 다릅니다. 현재 팔 배치를 확인하세요.")
    return goals


def confirm_empty():
    """이동 전에 작업자가 실제 그리퍼의 개방과 빈 상태를 확인한다."""
    if input("그리퍼가 실제로 열려 있고 비어 있는 경우만 OPEN 입력 > ").strip() != "OPEN":
        raise SystemExit("빈 그리퍼 열림 미확인. 이동 취소")
