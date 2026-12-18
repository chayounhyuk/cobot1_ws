"""잡기 확인 + HMI 팝업 대기 (2026-12-17 HMI 추가).

그리퍼를 닫은 뒤, 그리고 물건을 들고 옮기는 중간에 RG2 의 "잡음" 신호(flags bit 1)를 읽는다.
못 잡았거나 떨어뜨렸으면 /kitchen/grip_alarm 으로 알리고, HMI(PyQt) 작업자가
[다시 잡기] 또는 [공정 중단] 을 누를 때까지 기다린다 (시간 제한 없음).

- 상태: /dsr01/rg2/status (std_srvs/Trigger, OnRobotRGControllerServer) → {"flags": 2, "width_mm": 29.6, ...}
- 알림: /kitchen/grip_alarm (std_msgs/String, JSON) 를 기다리는 동안 1초마다 다시 보낸다.
- 답:   /kitchen/grip_answer (std_srvs/Trigger, 정지 브리지) → {"id": ..., "answer": "retry" | "abort" | ""}
반죽은 말랑해서 폭으로는 구분이 안 된다(빈손 28 mm, 공 27.8~28.3 mm 실측). 그래서 폭이 아니라 신호만 본다.
"""
import json
import time
import uuid

STATUS_SERVICE = "/dsr01/rg2/status"
ALARM_TOPIC = "/kitchen/grip_alarm"
ANSWER_SERVICE = "/kitchen/grip_answer"
BUSY_BIT, GRIP_BIT = 1, 2
SETTLE_S = 3.0       # 그리퍼가 멈출 때까지 기다리는 최대 시간
POLL_S = 0.5


class GripAbort(RuntimeError):
    """작업자가 HMI 팝업에서 [공정 중단] 을 눌렀다."""


class GripGuard:
    def __init__(self, step, node=None):
        import rclpy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.step = step
        # 다른 실행기(executor)와 섞이지 않게 전용 노드로 서비스를 부른다.
        self.node = rclpy.create_node(f"grip_guard_{step}_{uuid.uuid4().hex[:6]}")
        self.status_cli = self.node.create_client(Trigger, STATUS_SERVICE)
        self.answer_cli = self.node.create_client(Trigger, ANSWER_SERVICE)
        self.pub = self.node.create_publisher(String, ALARM_TOPIC, 10)
        self._String, self._Trigger = String, Trigger
        self._settled = set()
        self.log = (node or self.node).get_logger()

    def _call(self, client, timeout=2.0, tries=1):
        from .connection import wait_reply
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        if client not in self._settled:
            # 2026-12-18 cha: 처음 쓰는 서비스는 1초 쉬고 첫 요청 (Discovery Server 첫 응답 유실 → 잡기 확인을 건너뛰지 않게)
            time.sleep(1.0)
            self._settled.add(client)
        future = wait_reply(self.node, client, self._Trigger.Request(), timeout, tries)
        return None if future is None else future.result()

    def read(self):
        """(동작 중, 잡음, 폭). 읽지 못하면 None."""
        reply = self._call(self.status_cli, tries=3)  # 2026-12-18 cha: 상태 조회는 읽기 전용이라 응답이 사라지면 다시 묻는다
        if reply is None or not reply.success:
            return None
        try:
            data = json.loads(reply.message)
            flags = int(data["flags"])
            return bool(flags & BUSY_BIT), bool(flags & GRIP_BIT), float(data["width_mm"])
        except (ValueError, KeyError, TypeError):
            return None

    def held(self):
        """그리퍼가 멈출 때까지 기다린 뒤 잡음 신호. 상태를 못 읽으면 None (판단 불가 → 막지 않음)."""
        end = time.monotonic() + SETTLE_S
        state = self.read()
        while state is not None and state[0] and time.monotonic() < end:
            time.sleep(0.1)
            state = self.read()
        if state is None:
            self.log.warn("RG2 상태를 읽지 못해 잡기 확인을 건너뜁니다.")
            return None
        self.log.info(f"잡기 확인: {'잡음' if state[1] else '안 잡힘'} · 폭 {state[2]:.1f} mm")
        return state[1]

    def wait_operator(self, what, text):
        """HMI 팝업에 알리고 작업자 답을 기다린다. retry 면 돌아오고 abort 면 GripAbort."""
        import rclpy
        alarm = dict(id=uuid.uuid4().hex, step=self.step, what=what, text=text, time=time.time())
        message = self._String(data=json.dumps(alarm, ensure_ascii=False))
        self.log.error(f"[잡기 실패] {text} → HMI 팝업에서 [다시 잡기] 또는 [공정 중단] 을 기다립니다.")
        last = 0.0
        while True:
            now = time.monotonic()
            if now - last >= 1.0:
                last = now
                self.pub.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            reply = self._call(self.answer_cli, timeout=1.0)
            if reply is not None and reply.success:
                try:
                    data = json.loads(reply.message)
                except ValueError:
                    data = {}
                if data.get("id") == alarm["id"]:
                    if data.get("answer") == "retry":
                        self.log.info("작업자 확인 → 다시 잡기")
                        return
                    if data.get("answer") == "abort":
                        raise GripAbort(f"작업자 공정 중단 ({text})")
            time.sleep(POLL_S)

    def check(self, what, text, recover, retry):
        """잡음 신호가 없으면: recover() (안전 자세로) → 팝업 대기 → retry() 후 다시 확인. 잡힐 때까지 반복."""
        while self.held() is False:
            recover()
            self.wait_operator(what, text)
            retry()

    def close(self):
        self.node.destroy_node()


class _NoGuard:
    """ROS 가 없을 때(오프라인 시험): 확인하지 않는다."""
    def held(self):
        return None

    def check(self, what, text, recover, retry):
        pass

    def close(self):
        pass


def make(step, node=None):
    """ROS 가 돌고 있으면 GripGuard, 아니면 확인하지 않는 가짜(오프라인 시험이 예전처럼 돌게)."""
    import rclpy
    return GripGuard(step, node) if rclpy.ok() else _NoGuard()
