"""Step 5 가상 로봇 전용 이동과 도착 검사. manual_tests/virtual_trial.py에서 사용한다.

teamsodvir의 빈 장면에서만 사용한다. 이 모듈을 불러와도 이동하지 않는다.
"""
import math

from dsr_msgs2 import srv
from robot_common import checks
from robot_common.poses import HOME
from robot_common.virtual import VirtualPick
from std_msgs.msg import Float64MultiArray
from . import katsuobushi_virtual as flakes
from .step5_plan import solve


def move_joint(robot, joints):
    """가상 제어기 확인 후 J1~6 목표 각도(도) 한 개로 이동한다."""
    robot.ready()
    robot.call(srv.MoveJoint, "motion/move_joint", pos=joints, vel=flakes.JOINT_SPEED,
               acc=flakes.JOINT_ACCEL, mode=0, sync_type=0)


def start_home(robot):
    """빈 가상 장면에서 홈을 맞추고 확인한 관절각과 플랜지 좌표를 반환한다."""
    move_joint(robot, HOME)
    return flakes.check_arrival(robot, HOME), robot.forward(HOME)


def spline(robot, points, target, duration):
    """검증된 가상 관절 표본을 지정 시간(초)에 연결하고 플랜지 도착을 확인한다."""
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
               vel=[flakes.JOINT_SPEED]*6, acc=[flakes.JOINT_ACCEL]*6,
               time=duration, mode=0, sync_type=0)
    robot.arrived(target)


def duration(before, target, previous, points, speed):
    """가상 재생 시간(초)을 거리(mm)와 관절별 누적 회전량(도)으로 추정한다."""
    travel = [0.0] * 6
    for angles in points:
        for i in range(6):
            travel[i] += abs(angles[i] - previous[i])
        previous = angles
    linear_seconds = math.dist(before[:3], target[:3]) / speed
    joint_seconds = max(travel) / flakes.JOINT_SPEED
    # 기존 가상 재생용 최소 시간 1초와 여유 배율을 유지한다.
    return max(1.0, linear_seconds, joint_seconds) * 1.5


class VirtualCycle(VirtualPick):
    """가쓰오부시 가상 직선도 플랜지 표본을 통과하는 관절 이동으로 재생한다."""

    def line(self, label, goal, speed, acceleration):
        """가상 현재점부터 목표까지 미리 검사한 뒤 한 번 이동한다. 속도는 mm/s 기준이다."""
        self.ready()
        previous = list(self.call(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
        checks.limits(previous)
        before = self.forward(previous)
        space = self.call(srv.GetSolutionSpace, "aux_control/get_solution_space", pos=previous).sol_space
        if not 0 <= space <= 7:
            raise SystemExit("가상 팔 배치 오류")
        points = []
        current = previous
        for point in flakes.samples(before, goal):
            joints = solve(self, space, point, current)
            if current[2] * joints[2] <= 0:
                raise SystemExit("가상 직선 J3 0도 통과")
            current = joints
            points.append(current)
        print(label, flush=True)
        flakes.check_arrival(self, previous)
        spline(self, points, goal, duration(before, goal, previous, points, speed[0]))
