#!/usr/bin/env python3
import argparse
import json
import sys
from math import isfinite
from time import monotonic, sleep
from urllib.request import urlopen

import rclpy
from dsr_msgs2.srv import CheckMotion, GetCurrentPosj, GetRobotState, GetRobotSystem, MoveJoint, MoveStop
from rclpy.node import Node
from hmi_bridge.data_dir import data_dir
from hmi_bridge.real_stop_audit import StopAudit
from pathlib import Path


CONTROLLER = '/dsr01/dsr_controller2'
DEFAULT_JOINT = 1
DEFAULT_DELTA_DEG = 10.0      # 양수 = 관절 + 방향 (J1은 위에서 볼 때 반시계)
DELTA_LIMIT_DEG = 10.0
DEFAULT_VELOCITY_DEG_S = 3.0
VELOCITY_LIMIT_DEG_S = 5.0
ACCELERATION_DEG_S2 = 6.0
POSITION_TOLERANCE_DEG = 0.05


class StopTest(Node):
    def __init__(self):
        super().__init__('robot_kitchen_stop_test_move')
        self.system = self.create_client(GetRobotSystem, CONTROLLER + '/system/get_robot_system')
        self.state = self.create_client(GetRobotState, CONTROLLER + '/system/get_robot_state')
        self.position = self.create_client(GetCurrentPosj, CONTROLLER + '/aux_control/get_current_posj')
        self.motion = self.create_client(CheckMotion, CONTROLLER + '/motion/check_motion')
        self.move = self.create_client(MoveJoint, CONTROLLER + '/motion/move_joint')
        self.stop_service = self.create_client(MoveStop, CONTROLLER + '/motion/move_stop')
        self.stop_requested = False
        self.audit = StopAudit(data_dir() / 'real-stop.jsonl')

    def read(self, client, request, label):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'{label} 서비스에 연결하지 못했어요.')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f'{label} 응답을 확인하지 못했어요.')
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f'컨트롤러가 {label} 요청을 수락하지 않았어요.')
        return response

    def require_real_controller(self):
        driver = ('dsr_controller2', '/dsr01')
        deadline = monotonic() + 5
        while driver not in self.get_node_names_and_namespaces() and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        system = self.read(self.system, GetRobotSystem.Request(), '운용 환경 조회')
        if system.robot_system != 0 or self.get_node_names_and_namespaces().count(driver) != 1:
            raise RuntimeError('실물 ROS 2 드라이버 dsr01/dsr_controller2 한 대를 확인해 주세요.')

    def joints(self):
        pose = self.read(self.position, GetCurrentPosj.Request(), '현재 관절값 조회').pos
        if len(pose) != 6 or not all(isfinite(value) for value in pose):
            raise RuntimeError('현재 관절값을 확인하지 못했어요.')
        return list(pose)

    def motion_status(self):
        return self.read(self.motion, CheckMotion.Request(), '이동 상태 조회').status

    def require_ready(self):
        try:
            with urlopen('http://127.0.0.1:8768/status', timeout=1.5) as response:
                bridge_ready = json.load(response).get('ready') is True
        except (OSError, ValueError, AttributeError):
            bridge_ready = False
        if not bridge_ready:
            raise RuntimeError('실기 정지 브리지를 실행하고 HMI에서 실기 연결됨을 확인해 주세요.')
        self.require_real_controller()
        if self.read(self.state, GetRobotState.Request(), '로봇 상태 조회').robot_state != 1 or self.motion_status() != 0:
            raise RuntimeError('로봇이 이동 가능한 대기 상태인지 확인해 주세요.')

    def move_leg(self, axis, start_pose, angle, velocity, label):
        if self.audit.read_new():
            self.stop_requested = True
            self.get_logger().warning('HMI 정지 요청이 있어 이동 명령을 보내지 않아요.')
            return False
        target = start_pose.copy()
        target[axis] = angle
        self.get_logger().info(f'{label} J{axis + 1} · {start_pose[axis]:.2f}° → {angle:.2f}° · {velocity:g}°/s')
        request = MoveJoint.Request(
            pos=target, vel=velocity, acc=ACCELERATION_DEG_S2,
            time=0.0, radius=0.0, mode=0, blend_type=0, sync_type=1,
        )
        future = self.move.call_async(request)
        started = monotonic()
        while not future.done():
            if self.audit.read_new():
                self.stop_requested = True
                self.send_quick_stop()
                self.get_logger().warning('HMI 정지 요청 감지 · Quick Stop 재요청 · 후속 동작 잠금')
                deadline = monotonic() + 45.0
                while not future.done() and monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.1)
                if not future.done():
                    self.move.remove_pending_request(future)
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
            if monotonic() - started > 45.0:
                raise RuntimeError(f'{label} 이동 응답 시간 초과')
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f'{label} 요청이 거부됐어요.')
        return self.observe(axis, start_pose[axis], angle)

    def round_trip(self, axis, delta, velocity):
        self.stop_requested = False
        if self.audit.read_new():
            self.stop_requested = True
            self.get_logger().warning('HMI 정지 요청이 있어 복귀 이동을 보내지 않아요.')
            return
        self.require_ready()
        initial = self.joints()
        home = initial[axis]
        if not self.move_leg(axis, initial, home + delta, velocity, '왕복 이동 1/2 (가는 길)') or self.stop_requested:
            self.get_logger().warning('가는 길에서 목표 전에 멈춰 복귀 이동을 보내지 않아요.')
            return
        self.require_ready()
        if not self.move_leg(axis, self.joints(), home, velocity, '왕복 이동 2/2 (돌아오는 길)'):
            self.get_logger().warning('돌아오는 길에서 시작 각도 전에 멈췄어요.')
            return
        self.get_logger().info(f'왕복 완료 · 정지 버튼이 눌리지 않았어요. J{axis + 1} {home:.2f}°')

    def observe(self, axis, initial, target):
        started_at = monotonic()
        seen_motion = False
        idle_pose = None
        while monotonic() - started_at < 20:
            if self.audit.read_new():
                self.stop_requested = True
                self.send_quick_stop()
                self.get_logger().warning('HMI 정지 요청 감지 · 후속 동작 잠금')
                return False
            motion = self.motion_status()
            actual = self.joints()[axis]
            if not seen_motion and (motion == 2 or abs(actual - initial) > POSITION_TOLERANCE_DEG):
                seen_motion = True
                self.get_logger().info(f'이동 관측 J{axis + 1} · {actual:.2f}°')

            if motion == 0 and seen_motion:
                now = monotonic()
                if idle_pose is None or abs(actual - idle_pose[1]) > POSITION_TOLERANCE_DEG:
                    idle_pose = (now, actual)
                elif now - idle_pose[0] >= 0.25:
                    outcome = '목표 도달' if abs(actual - target) <= POSITION_TOLERANCE_DEG else '목표 도달 전 이동 종료'
                    self.get_logger().info(f'{outcome} · J{axis + 1} {actual:.2f}° / 목표 {target:.2f}°')
                    return outcome == '목표 도달'
            else:
                idle_pose = None
            sleep(0.1)
        raise RuntimeError('이동 종료를 확인하지 못했어요. 로봇 상태를 확인해 주세요.')

    def send_quick_stop(self):
        if not self.stop_service.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Quick Stop 서비스 응답 없음 · 현장 확인 필요')
            return
        future = self.stop_service.call_async(MoveStop.Request(stop_mode=1))
        deadline = monotonic() + 2.0
        while not future.done() and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done() or not getattr(future.result(), 'success', False):
            self.get_logger().error('Quick Stop 응답 미확인 · 현장 확인 필요')


def main():
    parser = argparse.ArgumentParser(description='실물 M0609 단일 관절 왕복 이동과 HMI 정지 시험')
    parser.add_argument('--joint', type=int, choices=range(1, 7), default=DEFAULT_JOINT,
                        help=f'시험할 관절 번호, 기본 J{DEFAULT_JOINT}')
    parser.add_argument('--delta-deg', type=float, default=DEFAULT_DELTA_DEG,
                        help=f'현재 각도 기준 왕복 폭(°), 양수 = + 방향, 기본 {DEFAULT_DELTA_DEG:g}, 최대 ±{DELTA_LIMIT_DEG:g}')
    parser.add_argument('--velocity-deg-s', type=float, default=DEFAULT_VELOCITY_DEG_S,
                        help=f'관절 속도(°/s), 기본 {DEFAULT_VELOCITY_DEG_S:g}, 최대 {VELOCITY_LIMIT_DEG_S:g}')
    parser.add_argument('--execute', action='store_true', help='현재 각도에서 왕복 이동을 한 번 실행. 기본 실행은 조회 전용')
    args = parser.parse_args()
    if not (isfinite(args.delta_deg) and POSITION_TOLERANCE_DEG < abs(args.delta_deg) <= DELTA_LIMIT_DEG):
        parser.error(f'--delta-deg는 절댓값 {POSITION_TOLERANCE_DEG:g} 초과 {DELTA_LIMIT_DEG:g} 이하여야 합니다.')
    if not (isfinite(args.velocity_deg_s) and 0 < args.velocity_deg_s <= VELOCITY_LIMIT_DEG_S):
        parser.error(f'--velocity-deg-s는 0 초과 {VELOCITY_LIMIT_DEG_S:g} 이하여야 합니다.')

    rclpy.init(args=[])
    node = StopTest()
    try:
        node.require_real_controller()
        pose = node.joints()
        print('현재 관절각 · ' + ' / '.join(f'J{i} {angle:.2f}°' for i, angle in enumerate(pose, 1)))
        axis = args.joint - 1
        print(f'계획 · J{args.joint} {pose[axis]:.2f}° → {pose[axis] + args.delta_deg:.2f}° → {pose[axis]:.2f}° · {args.velocity_deg_s:g}°/s')
        if args.execute:
            node.round_trip(axis, args.delta_deg, args.velocity_deg_s)
            if node.audit.received:
                return 2
        else:
            print('조회만 했어요. 실행하려면 --execute를 붙이세요.')
        return 0
    except RuntimeError as error:
        print(error, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if args.execute:
            node.audit.report_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
