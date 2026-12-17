"""step4 좌표 기록기 (로봇을 움직이지 않음, 읽기만 함).

펜던트로 자세를 맞춘 뒤 Enter 를 누르면 Base 기준 Skewer TCP 좌표(posx)와 관절각(posj)을
config/pack_poses.json 에 바로 저장한다. 활성 TCP 가 Skewer 가 아니면 저장하지 않는다.

  T1-0 ~ T1-3 : 뒤집힌 공에 송곳 끝이 닿아 들어가기 직전 자세 (여기서 송곳 축으로 10 mm 전진해 꽂음)
  BOX         : 포장대에서 공을 뺄 자세 (공을 꽂은 채, 여기서 Z −10 mm → 송곳 축으로 20 mm 후퇴)
                --boxes 4 면 BOX-0 ~ BOX-3 (공마다 다른 자리)

실행 (bringup 과 같은 네트워크 설정의 터미널):
    source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
    ros2 run step4_pack_to_box record_pack_poses
    ros2 run step4_pack_to_box record_pack_poses --only T1-2 BOX     # 일부만 다시
    ros2 run step4_pack_to_box record_pack_poses --boxes 4           # 포장 자리 4개

입력: Enter = 저장 / s = 건너뛰기 / q = 종료
"""
import argparse
import json
import math
import os
import sys
import time

NAMESPACE = "/dsr01/dsr_controller2"
TCP_NAME = "Skewer"
PICKS = ["T1-0", "T1-1", "T1-2", "T1-3"]
LIFT = 90.0          # step3 roll/config.py LIFT 와 같은 값 (꽂은 뒤 Z 상승량)
REACH_WARN = 650.0   # 베이스에서 수평 거리, 넘으면 도달 못 할 수 있음 (step2 경험)
DEFAULT_OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
                           "config", "pack_poses.json")

PROMPTS = {
    "pick": "송곳 끝을 뒤집힌 공 표면에 닿게(들어가기 직전) 맞추세요.",
    "box": "공을 꽂은 채 포장대에서 공을 뺄 자세로 맞추세요 (여기서 Z −10 mm 후 송곳 축 20 mm 후퇴).",
}


def box_names(count):
    return ["BOX"] if count == 1 else [f"BOX-{i}" for i in range(count)]


def awl_axis(posx):
    """송곳 축(툴 Z) 방향 단위벡터 (Base). posx 는 ZYZ 오일러각."""
    a, b = math.radians(posx[3]), math.radians(posx[4])
    return [math.cos(a) * math.sin(b), math.sin(a) * math.sin(b), math.cos(b)]


def describe(posx):
    """기록한 자세를 점검용 숫자로 보여준다."""
    ax = awl_axis(posx)
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, -ax[2]))))   # + 면 끝이 아래로
    reach = math.hypot(posx[0], posx[1])
    lines = [f"  송곳 축 방향 {[round(v, 2) for v in ax]}  (끝이 수평에서 {tilt:+.1f}도 {'아래' if tilt >= 0 else '위'})",
             f"  베이스에서 수평 거리 {reach:.0f} mm"]
    if reach > REACH_WARN:
        lines.append(f"  ! {REACH_WARN:.0f} mm 넘음: 도달 못 할 수 있음")
    return lines


class Reader:
    """dsr_controller2 서비스로 현재 TCP 이름, 좌표, 관절각을 읽는다."""

    def __init__(self):
        import rclpy
        from dsr_msgs2.srv import GetCurrentPosj, GetCurrentPosx, GetCurrentTcp
        self.rclpy = rclpy
        rclpy.init(args=[])
        self.node = rclpy.create_node("record_pack_poses", namespace=NAMESPACE)
        self.srv = {
            "tcp": (GetCurrentTcp, self.node.create_client(GetCurrentTcp, "tcp/get_current_tcp")),
            "posx": (GetCurrentPosx, self.node.create_client(GetCurrentPosx, "aux_control/get_current_posx")),
            "posj": (GetCurrentPosj, self.node.create_client(GetCurrentPosj, "aux_control/get_current_posj")),
        }
        self.ready = set()

    def call(self, key, **kwargs):
        kind, client = self.srv[key]
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"{client.srv_name} 서비스 없음 (bringup / 네트워크 설정 확인)")
        if key not in self.ready:
            # Discovery Server 에서는 서비스가 보인 직후 첫 응답이 사라질 수 있다.
            time.sleep(1.0)
            self.ready.add(key)
        for _ in range(3):   # 읽기 전용이라 다시 보내도 안전
            future = client.call_async(kind.Request(**kwargs))
            self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            if future.done():
                break
            client.remove_pending_request(future)
        else:
            raise RuntimeError(f"{client.srv_name} 3번 모두 응답 없음 (bringup PC / Discovery 확인)")
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f"{client.srv_name} 응답 실패 (로봇 상태 확인)")
        return result

    def read(self):
        tcp = self.call("tcp").info
        posx = list(self.call("posx", ref=0).task_pos_info[0].data[:6])
        posj = list(self.call("posj").pos)
        return tcp, [round(v, 2) for v in posx], [round(v, 2) for v in posj]

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


def load(path):
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    return {"frame": "Base, TCP Skewer, mm / deg (ZYZ)",
            "meaning": "T1-x = 공에 들어가기 직전 / BOX = 포장대에서 공을 뺄 자세",
            "poses": {}}


def save(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def record(reader, name, data, path):
    """자세 하나를 기록한다. 저장했으면 True."""
    old = data["poses"].get(name)
    print(f"\n[{name}] {PROMPTS['box' if name.startswith('BOX') else 'pick']}")
    if old:
        print(f"  기존 값 {old['posx']} (Enter 하면 덮어씀)")
    while True:
        key = input("  Enter=저장 / s=건너뛰기 / q=종료 > ").strip().lower()
        if key == "q":
            raise KeyboardInterrupt
        if key == "s":
            print("  건너뜀")
            return False
        if key:
            continue
        try:
            tcp, posx, posj = reader.read()
        except RuntimeError as error:
            print(f"  읽기 실패: {error}")
            continue
        if tcp != TCP_NAME:
            print(f"  활성 TCP 가 {tcp!r} 입니다. 펜던트에서 {TCP_NAME} 로 바꾼 뒤 다시 Enter.")
            continue
        if not all(map(math.isfinite, posx + posj)):
            print("  좌표 값 이상. 다시 Enter.")
            continue
        data["poses"][name] = {"posx": posx, "posj": posj, "time": time.strftime("%Y-%m-%d %H:%M:%S")}
        save(path, data)
        print(f"  저장 posx {posx}")
        print(f"       posj {posj}")
        for line in describe(posx):
            print(line)
        return True


def summary(data, boxes):
    poses = data["poses"]
    print("\n=== 기록된 값 ===")
    for name, item in poses.items():
        print(f"{name:6s} {item['posx']}")
    picks = [poses[n]["posx"] for n in PICKS if n in poses]
    if picks:
        travel = max(p[2] for p in picks) + LIFT
        print(f"\n꽂은 뒤 상승 높이(찍는 Z + {LIFT:g}) 최대 {travel:.1f} mm")
        for name in boxes:
            if name in poses:
                print(f"  {name} Z {poses[name]['posx'][2]:.1f} → 이동 높이와 차이 {poses[name]['posx'][2] - travel:+.1f} mm")
    missing = [n for n in PICKS + boxes if n not in poses]
    if missing:
        print(f"아직 없음: {', '.join(missing)}  (--only 로 다시 기록)")


def main(argv=None):
    parser = argparse.ArgumentParser(description="step4 좌표 기록 (로봇 이동 없음)")
    parser.add_argument("--out", default=DEFAULT_OUT, help="저장 파일 (기본 config/pack_poses.json)")
    parser.add_argument("--boxes", type=int, default=1, choices=[1, 4],
                        help="포장 자리 수: 1 = BOX 하나, 4 = BOX-0~3 (기본 1)")
    parser.add_argument("--only", nargs="+", metavar="NAME", help="이 이름만 기록 (예: --only T1-2 BOX)")
    args = parser.parse_args(argv)

    boxes = box_names(args.boxes)
    allowed = PICKS + boxes
    if args.only:
        bad = [n for n in args.only if n not in allowed]
        if bad:
            parser.error(f"모르는 이름 {bad}. 가능: {' '.join(allowed)}")
    names = args.only or allowed
    data = load(args.out)
    print(f"저장 파일: {args.out}")
    print(f"기록 순서: {', '.join(names)}")
    print(f"활성 TCP 가 {TCP_NAME} 인지 매번 확인합니다. 이 프로그램은 로봇을 움직이지 않습니다.")

    reader = Reader()
    try:
        for name in names:
            record(reader, name, data, args.out)
    except (KeyboardInterrupt, EOFError):
        print("\n종료")
    finally:
        reader.close()
    summary(data, boxes)


if __name__ == "__main__":
    sys.exit(main())
