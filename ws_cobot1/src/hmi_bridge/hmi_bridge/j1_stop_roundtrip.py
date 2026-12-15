#!/usr/bin/env python3
"""One operator-gated J1 out-and-back stop test for the real M0609.

This script never runs a repeating loop of motions. Each leg is a single
MoveJoint request. A new HMI stop request in the local audit log latches this
run and prevents the return leg from being sent.
"""

import argparse
import json
import sys
from math import isfinite
from pathlib import Path
from time import monotonic, sleep
from urllib.request import urlopen

import rclpy
from dsr_msgs2.srv import CheckMotion, GetCurrentPosj, GetRobotState, GetRobotSystem, MoveJoint, MoveStop
from rclpy.node import Node
from hmi_bridge.data_dir import data_dir
from hmi_bridge.real_stop_audit import StopAudit


CONTROLLER = '/dsr01/dsr_controller2'
BRIDGE_STATUS = 'http://127.0.0.1:8768/status'
AUDIT_FILE = data_dir() / 'real-stop.jsonl'
TRAVEL_DEG = 10.0
VELOCITY_DEG_S = 0.5
ACCELERATION_DEG_S2 = 1.0
POSITION_TOLERANCE_DEG = 0.15
J1_TEST_LIMIT_DEG = 180.0


class J1StopTest(Node):
    def __init__(self):
        super().__init__('robot_kitchen_j1_stop_roundtrip')
        self.system = self.create_client(GetRobotSystem, CONTROLLER + '/system/get_robot_system')
        self.state = self.create_client(GetRobotState, CONTROLLER + '/system/get_robot_state')
        self.position = self.create_client(GetCurrentPosj, CONTROLLER + '/aux_control/get_current_posj')
        self.motion = self.create_client(CheckMotion, CONTROLLER + '/motion/check_motion')
        self.move = self.create_client(MoveJoint, CONTROLLER + '/motion/move_joint')
        self.stop_service = self.create_client(MoveStop, CONTROLLER + '/motion/move_stop')
        self.audit = StopAudit(AUDIT_FILE)

    def call(self, client, request, label, timeout=2.0):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'{label} 서비스에 연결할 수 없습니다.')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f'{label} 응답 시간 초과. 후속 이동은 보내지 않습니다.')
        response = future.result()
        if response is None or not getattr(response, 'success', False):
            raise RuntimeError(f'{label} 요청이 거부됐습니다.')
        return response

    def require_real_controller(self):
        driver = ('dsr_controller2', '/dsr01')
        deadline = monotonic() + 5.0
        while driver not in self.get_node_names_and_namespaces() and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.get_node_names_and_namespaces().count(driver) != 1:
            raise RuntimeError('실기 dsr01/dsr_controller2 한 대를 확인할 수 없습니다.')
        system = self.call(self.system, GetRobotSystem.Request(), '운용 환경 조회')
        if system.robot_system != 0:
            raise RuntimeError('실기 모드가 아닙니다. 이동하지 않습니다.')

    def bridge_status(self):
        try:
            with urlopen(BRIDGE_STATUS, timeout=1.5) as response:
                status = json.load(response)
        except (OSError, ValueError) as error:
            raise RuntimeError(f'실기 정지 브리지 상태를 읽지 못했습니다: {error}') from error
        if status.get('ready') is not True or status.get('disconnected') is not False:
            raise RuntimeError('실기 정지 브리지가 준비되지 않았습니다.')
        joints = status.get('joints')
        if not isinstance(joints, list) or len(joints) != 6 or not all(map(isfinite, joints)):
            raise RuntimeError('브리지 실기 관절값이 유효하지 않습니다.')
        return status

    def joints(self):
        values = self.call(self.position, GetCurrentPosj.Request(), '현재 관절값 조회').pos
        if len(values) != 6 or not all(map(isfinite, values)):
            raise RuntimeError('컨트롤러 관절값이 유효하지 않습니다.')
        return list(values)

    def motion_status(self):
        return self.call(self.motion, CheckMotion.Request(), '이동 상태 조회').status

    def preflight(self):
        status = self.bridge_status()
        self.require_real_controller()
        current = self.joints()
        state = self.call(self.state, GetRobotState.Request(), '로봇 상태 조회').robot_state
        if state != 1 or self.motion_status() != 0:
            raise RuntimeError('로봇이 대기 상태가 아닙니다. 이동하지 않습니다.')
        if any(abs(a - b) > 0.5 for a, b in zip(current, status['joints'])):
            raise RuntimeError('컨트롤러와 HMI 브리지 관절값이 일치하지 않습니다.')
        if self.audit.read_new():
            raise RuntimeError('이번 실행 중 HMI 정지 요청이 이미 기록되어 이동을 잠갔습니다.')
        return current

    def move_once(self, start, target, leg_name):
        current = self.preflight()
        if abs(current[0] - start) > 0.5:
            raise RuntimeError('현재 J1이 예상 위치와 달라 후속 이동을 막았습니다.')
        if not -J1_TEST_LIMIT_DEG <= target <= J1_TEST_LIMIT_DEG:
            raise RuntimeError(f'J1 목표 {target:.2f}°가 시험 제한 ±{J1_TEST_LIMIT_DEG:.0f}° 밖입니다.')
        if self.audit.read_new():
            raise RuntimeError('HMI 정지 요청이 기록되어 후속 이동을 막았습니다.')

        goal = current.copy()
        goal[0] = target
        print(f'{leg_name}: J1 {current[0]:.2f}° → {target:.2f}° · {VELOCITY_DEG_S:.1f}°/s', flush=True)
        request = MoveJoint.Request(
            pos=goal, vel=VELOCITY_DEG_S, acc=ACCELERATION_DEG_S2,
            time=0.0, radius=0.0, mode=0, blend_type=0, sync_type=1,
        )
        future = self.move.call_async(request)
        deadline = monotonic() + 40.0
        while not future.done() and monotonic() < deadline:
            if self.audit.read_new():
                print('HMI 정지 요청 감지 · Quick Stop 전송 · 후속 이동 잠금', flush=True)
                stop_future = self.stop_service.call_async(MoveStop.Request(stop_mode=1))
                stop_deadline = monotonic() + 2.0
                while not stop_future.done() and monotonic() < stop_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                while not future.done() and monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.1)
                if not future.done():
                    self.move.remove_pending_request(future)
                return self.joints()[0], False, True
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            self.move.remove_pending_request(future)
            raise RuntimeError(f'{leg_name} 응답 시간 초과. 후속 이동을 막았습니다.')
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(f'{leg_name} 요청이 거부됐습니다.')
        return self.observe(current[0], target)

    def observe(self, initial, target):
        started = monotonic()
        seen_motion = False
        stable_since = None
        stable_position = None
        while monotonic() - started < 40.0:
            stop_seen = self.audit.read_new()
            motion = self.motion_status()
            actual = self.joints()[0]
            if stop_seen and not seen_motion and motion == 0:
                print(f'HMI 정지 요청 로그 감지 · 이동 시작 전 J1 {actual:.2f}°', flush=True)
                return actual, False, True
            if not seen_motion and (motion == 2 or abs(actual - initial) > 0.05):
                seen_motion = True
                print(f'이동 관측: J1 {actual:.2f}°', flush=True)

            if motion == 0 and seen_motion:
                if stable_position is None or abs(actual - stable_position) > 0.05:
                    stable_position = actual
                    stable_since = monotonic()
                elif monotonic() - stable_since >= 0.4:
                    reached = abs(actual - target) <= POSITION_TOLERANCE_DEG
                    label = '목표 도달' if reached else '목표 전 정지'
                    if stop_seen:
                        label += ' · HMI 정지 요청 로그 감지'
                    print(f'{label}: J1 {actual:.2f}° / 목표 {target:.2f}°', flush=True)
                    return actual, reached, stop_seen
            else:
                stable_position = None
                stable_since = None
            sleep(0.1)
        raise RuntimeError('40초 안에 이동 종료를 확인하지 못했습니다. 복귀 동작은 보내지 않습니다.')


def main():
    parser = argparse.ArgumentParser(description='실물 M0609 J1 단일 왕복 시험 (HMI 정지 시 복귀 차단)')
    parser.add_argument('--direction', choices=('positive', 'negative'), required=True,
                        help='첫 10° 이동 방향. 작업영역에 맞게 현장에서 선택')
    parser.add_argument('--execute', action='store_true', help='실제 이동 전송. 생략하면 조회만 합니다.')
    args = parser.parse_args()

    rclpy.init(args=[])
    node = J1StopTest()
    try:
        node.require_real_controller()
        start = node.joints()[0]
        delta = TRAVEL_DEG if args.direction == 'positive' else -TRAVEL_DEG
        target = start + delta
        if not -J1_TEST_LIMIT_DEG <= target <= J1_TEST_LIMIT_DEG:
            raise RuntimeError(f'계산된 J1 목표 {target:.2f}°가 ±{J1_TEST_LIMIT_DEG:.0f}° 시험 제한 밖입니다.')
        node.bridge_status()
        print(f'현재 J1 {start:.2f}° · 첫 목표 {target:.2f}° · 복귀 목표 {start:.2f}°', flush=True)
        if not args.execute:
            print('조회 전용입니다. 실제 이동은 --execute 옵션과 확인 입력이 필요합니다.')
            return 0
        if not node.audit.confirm('실기 이동을 시작하려면 MOVE 입력:', 'MOVE'):
            print('취소했습니다. 로봇 이동 없음.')
            return 2 if node.audit.received else 0

        actual, reached, stop_seen = node.move_once(start, target, '첫 이동')
        if stop_seen or not reached:
            print('복귀 이동은 차단했습니다. 로봇과 HMI 상태를 확인하세요.')
            return 2

        if not node.audit.confirm('첫 목표 도달 · 복귀하려면 RETURN 입력:', 'RETURN'):
            print('복귀 취소. 추가 이동 없음.')
            return 2 if node.audit.received else 0

        actual, reached, stop_seen = node.move_once(actual, start, '복귀 이동')
        if stop_seen or not reached:
            print('복귀 중 정지 또는 목표 미도달. 추가 이동 없음.')
            return 2
        print(f'왕복 1회 완료 · J1 {actual:.2f}°', flush=True)
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        if isinstance(error, KeyboardInterrupt):
            print('키보드 중단. 추가 이동은 보내지 않습니다.', file=sys.stderr)
            return 130
        print(str(error), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if args.execute:
            node.audit.report_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
