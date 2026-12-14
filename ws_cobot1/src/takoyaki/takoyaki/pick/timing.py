"""PICK 실험 중 ROS 관절 데이터를 기록한다. 이동 명령은 발행하지 않는다."""
import csv
import time
from datetime import datetime
from pathlib import Path


class MotionIntervals:
    """센서 값을 하나씩 읽어 움직인 구간의 시작과 끝만 보관한다."""

    def __init__(self, threshold, gap):
        """움직임을 판정할 기준값과 한 구간으로 볼 최대 간격(초)을 정한다."""
        self.threshold = threshold
        self.gap = gap
        self.spans = []

    def add(self, seconds, value):
        """기준값을 넘으면 이전 구간을 연장하거나 새 구간을 시작한다."""
        if value <= self.threshold:
            return
        if not self.spans or seconds - self.spans[-1][1] > self.gap:
            self.spans.append([seconds, seconds])
        else:
            self.spans[-1][1] = seconds

    def result(self):
        """0.1초보다 짧은 움직임은 제외한다."""
        result = []
        for start, end in self.spans:
            if end - start >= 0.1:
                result.append((start, end))
        return result


def intervals(samples, threshold=0.0005, gap=0.06):
    """기존 분석 코드에서 넘기는 시간과 속도 목록을 구간으로 바꾼다."""
    motion = MotionIntervals(threshold, gap)
    for seconds, speed in samples:
        motion.add(seconds, speed)
    return motion.result()


def analyze(rows, begin, end):
    """센서 기록을 한 번 읽어 표본 수와 팔, 손가락의 움직임 구간을 구한다."""
    arm = MotionIntervals(0.0005, 0.06)
    fingers = MotionIntervals(0.0025, 0.12)
    previous = None
    count = 0
    for row in rows:
        if not begin <= row[0] <= end:
            continue
        count += 1
        seconds = row[0] - begin
        # 7~12열은 관절 속도 6개다. 가장 빠른 관절을 기준으로 판정한다.
        speed = 0
        for velocity in row[7:13]:
            speed = max(speed, abs(velocity))
        arm.add(seconds, speed)
        finger = row[-1]
        if finger is not None:
            if previous is not None:
                fingers.add(seconds, abs(finger - previous))
            previous = finger
    return count, arm.result(), fingers.result()


class PickTiming:
    def __init__(self, node, route, lifting=True):
        """시작 경로에 맞춰 구간 이름을 정하고 관절 센서에 연결한다."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        self.node = node
        self.begin = self.end = None
        self.rows = []
        self.finger = None
        self.labels = ["XY 접근", "방향 정렬", "집기 하강"]
        if lifting:
            self.labels.append("꼬치 상승")
        if route != "홈 도착 상태":
            self.labels.insert(0, "홈 복귀")
        if route.startswith("거치대"):
            self.labels.insert(0, "거치대 이탈")
        node.create_subscription(JointState, "/dsr01/joint_states", self.arm, qos_profile_sensor_data)
        node.create_subscription(JointState, "/dsr01/gripper_joint_states", self.grip, qos_profile_sensor_data)

    def grip(self, msg):
        """가장 최근 그리퍼 손가락 위치를 기억한다."""
        if msg.position:
            self.finger = msg.position[0]

    def arm(self, msg):
        """측정 시각과 팔 관절 위치, 속도, 손가락 위치를 한 줄에 기록한다."""
        if len(msg.velocity) == 6 and len(msg.position) == 6:
            self.rows.append((time.monotonic(), *msg.position, *msg.velocity, self.finger))

    def collect(self, seconds):
        """지정한 시간 동안 센서 메시지를 받아 처리한다."""
        import rclpy
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def prepare(self):
        """저장 폴더를 준비하고 실행 전 센서가 응답하는지 확인한다."""
        self.directory = Path.home() / "pick_timings"
        self.directory.mkdir(exist_ok=True)
        self.collect(1.5)
        if len(self.rows) < 20:
            raise SystemExit("관절 데이터 부족. 측정과 이동을 취소합니다.")
        print("관절 측정 준비 완료", self.directory)

    def save(self):
        """원본을 CSV로 저장하고 실제 움직임과 대기 시간을 나눠 출력한다."""
        path = self.directory / datetime.now().strftime("pick_%Y%m%d_%H%M%S_%f.csv")
        with path.open("x", newline="") as file:
            writer = csv.writer(file)
            writer.writerow("seconds,q1,q2,q3,q4,q5,q6,v1,v2,v3,v4,v5,v6,finger".split(","))
            for row in self.rows:
                writer.writerow([row[0] - self.begin, *row[1:]])
        print("센서 기록", path)
        if self.end is None:
            print("정지 시각 미확인. 부분 기록만 저장했습니다.")
            return
        count, spans, fingers = analyze(self.rows, self.begin, self.end)
        elapsed = self.end - self.begin
        print(f"DRL 요청부터 정지 감지까지 {elapsed:.2f}초 · {count}개 표본")
        # 손가락 움직임은 팔 동작과 겹칠 수 있어 합산하지 않는다.
        for start, end in fingers:
            print(f"손가락 위치 변화 감지  {start:.2f} ~ {end:.2f}초 (팔 구간과 중복 가능)")
        self.report(spans, elapsed)

    def report(self, spans, elapsed):
        """팔 이동 시간과 정지 시간을 분리하고 구간 수가 맞을 때만 이름을 붙인다."""
        labels = self.labels
        if len(spans) != len(labels):
            print("검출 구간 수가 예상과 달라 번호로만 표시합니다.")
            labels = []
            for i in range(len(spans)):
                labels.append(str(i + 1))
        previous = 0
        moving = 0
        for name, (a, b) in zip(labels, spans):
            if a - previous >= 0.2:
                print(f"팔 정지 구간  {a-previous:.2f}초")
            print(f"{name}  {a:.2f} ~ {b:.2f}초  ({b-a:.2f}초)")
            moving += b - a
            previous = b
        print(f"마지막 움직임 이후 정지 감지까지 {elapsed-previous:.2f}초")
        print(f"팔 이동 합계 {moving:.2f}초 · 그 외 시간 {elapsed - moving:.2f}초")
        # 동일한 전체 경로를 비교하되, 시작 위치에 따라 달라지는 준비 시간도 분리한다.
        if "홈 복귀" in labels:
            home_time = spans[labels.index("홈 복귀")][1]
            print(f"요청부터 홈 도착까지 {home_time:.2f}초")
            print(f"홈 도착부터 집기 종료까지 {elapsed-home_time:.2f}초")
