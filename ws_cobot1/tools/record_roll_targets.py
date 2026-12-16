#!/usr/bin/env python3
"""step3 뒤집기 칸별 TARGET 좌표 기록기 (로봇을 움직이지 않음, 읽기만 함).

펜던트로 송곳 끝을 공 표면에 닿게(들어가기 직전) 맞춘 뒤 Enter 를 누르면
Base 기준 Skewer TCP 좌표(posx)와 관절각(posj)을 JSON 에 저장한다.
활성 TCP 가 Skewer 가 아니면 저장하지 않는다.

실행 (bringup 이 떠 있는 것과 같은 네트워크 설정의 터미널에서):
    source ~/cobot1_ws/ws_dsr/install/setup.bash
    python3 ~/cobot1_ws/ws_cobot1/tools/record_roll_targets.py
    python3 ~/cobot1_ws/ws_cobot1/tools/record_roll_targets.py --only T2-1   # 특정 칸만 다시

입력: Enter = 저장 / s = 이 칸 건너뛰기 / q = 종료 (저장한 것은 매번 파일에 바로 기록됨)
"""
import argparse
import json
import math
import os
import sys
import time

NAMESPACE = "/dsr01/dsr_controller2"
TCP_NAME = "Skewer"
CELLS = ["T1-1", "T1-2", "T1-3", "T2-0", "T2-1", "T2-2", "T2-3"]
PLATE = "PLATE"  # 판 바닥 높이 (송곳 끝을 빈 칸 바닥에 대고 기록, 선택)
DEFAULT_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "roll_targets.json")

# 팀원이 실물에서 성공한 T1-0 (roll/config.py 의 TARGET). 기록 파일에 참고용으로 같이 넣는다.
T1_0 = {
    "posx": [378.27, -101.10, 142.21, 68.09, 104.65, 6.18],
    "posj": None,
    "note": "팀원 교시값 (roll/config.py TARGET)",
}

PROMPTS = {
    PLATE: "송곳 끝을 빈 칸 바닥(판 표면)에 살짝 대세요. 판 높이 기록용, 없어도 됨",
}


class Reader:
    """dsr_controller2 서비스로 현재 TCP 이름, 좌표, 관절각을 읽는다."""

    def __init__(self):
        import rclpy
        from dsr_msgs2.srv import GetCurrentPosj, GetCurrentPosx, GetCurrentTcp
        self.rclpy = rclpy
        rclpy.init(args=[])
        self.node = rclpy.create_node("record_roll_targets", namespace=NAMESPACE)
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
            # Discovery Server 에서는 서비스가 보인 직후 응답 경로가 아직 연결되지 않아 첫 응답이 사라질 수 있다.
            time.sleep(1.0)
            self.ready.add(key)
        # 읽기 전용 조회라 응답이 없으면 다시 보내도 안전하다. 최대 3번.
        for _ in range(3):
            future = client.call_async(kind.Request(**kwargs))
            self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            if future.done():
                break
            client.remove_pending_request(future)
        else:
            raise RuntimeError(f"{client.srv_name} 3번 모두 응답 없음 (서비스는 보이는데 답이 안 옴 → bringup PC / Discovery 문제)")
        result = future.result()
        if result is None:
            raise RuntimeError(f"{client.srv_name} 빈 응답")
        if not result.success:
            raise RuntimeError(f"{client.srv_name} 응답은 왔지만 success=False (컨트롤러가 거부, 로봇 상태 확인)")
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
    return {
        "frame": "Base, TCP Skewer, mm / deg (ZYZ)",
        "meaning": "송곳 끝이 공 표면에 닿아 들어가기 직전 자세 (PLATE 는 판 표면)",
        "targets": {"T1-0": T1_0},
    }


def save(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def record(reader, name, data, path):
    """칸 하나를 기록한다. 저장했으면 True."""
    old = data["targets"].get(name)
    print(f"\n[{name}] {PROMPTS.get(name, '송곳 끝을 공 표면에 닿게(들어가기 직전) 맞추세요.')}")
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
        data["targets"][name] = {
            "posx": posx,
            "posj": posj,
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        save(path, data)
        print(f"  저장 posx {posx}")
        print(f"       posj {posj}")
        return True


def main():
    parser = argparse.ArgumentParser(description="step3 뒤집기 칸별 TARGET 좌표 기록 (로봇 이동 없음)")
    parser.add_argument("--out", default=DEFAULT_OUT, help="저장 파일 (기본: 이 스크립트 옆 roll_targets.json)")
    parser.add_argument("--only", nargs="+", metavar="CELL", choices=CELLS + ["T1-0", PLATE],
                        help="이 칸만 기록 (예: --only T2-1 PLATE)")
    parser.add_argument("--no-plate", action="store_true", help="마지막 판 높이 기록 생략")
    args = parser.parse_args()

    names = args.only or (CELLS + ([] if args.no_plate else [PLATE]))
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

    print("\n=== 기록된 값 ===")
    for name, item in data["targets"].items():
        print(f"{name:6s} {item['posx']}")
    missing = [n for n in CELLS if n not in data["targets"]]
    if missing:
        print(f"아직 없음: {', '.join(missing)}  (--only 로 다시 기록)")


if __name__ == "__main__":
    sys.exit(main())
