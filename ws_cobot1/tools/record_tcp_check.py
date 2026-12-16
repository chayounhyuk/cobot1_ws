#!/usr/bin/env python3
"""Skewer TCP 확인 / 보정 기록기 (로봇을 움직이지 않음, 읽기만 함).

방법: 송곳 끝을 테이블 위 한 기준점에 딱 닿게 맞추고 Enter (자세 1).
      TCP 기준 회전 조그로 20~30도 기울인 뒤, 이동 조그만으로 끝을 같은 점에 다시 맞추고 Enter (자세 2).
      더 기울인 자세를 3~4개 더 기록하면 정확해지고, 3개 이상이면 X·Y 어긋남도 계산한다.
펜던트의 Skewer TCP 가 (0, 0, Z, 0, 0, 0) 이라고 보고, 송곳 끝의 실제 위치로 맞는 Z 를 계산한다.

실행 (bringup 과 같은 네트워크 설정 터미널에서):
    source ~/cobot1_ws/ws_dsr/install/setup.bash
    python3 ~/cobot1_ws/ws_cobot1/tools/record_tcp_check.py --tcp-z 320

입력: Enter = 기록 / c = 지금까지로 계산 / u = 마지막 기록 지우기 / q = 계산하고 종료
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from record_roll_targets import Reader  # noqa: E402  (같은 폴더의 좌표 기록기, 읽기 전용)

TCP_NAME = "Skewer"
DEFAULT_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tcp_check.json")


def rot_zyz(a, b, c):
    """두산 posx 의 ZYZ 오일러각(도) → 회전행렬."""
    a, b, c = np.radians([a, b, c])

    def rz(t):
        return np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])

    def ry(t):
        return np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    return rz(a) @ ry(b) @ rz(c)


def solve(poses):
    """송곳 끝이 모든 자세에서 같은 점 P 에 있다고 보고 TCP 오차를 최소제곱으로 구한다.

    z 만: T_i + e * z_i = P  (미지수 P 3개 + e)          → 실제 Z = 현재 Z + e
    전체: T_i + R_i d = P    (미지수 P 3개 + d 3개, 3자세 이상) → 실제 TCP = 현재 + d
    반환: dict(e, z_residual, angle, [d, full_residual])
    """
    T = [np.array(p[:3]) for p in poses]
    R = [rot_zyz(*p[3:]) for p in poses]
    n = len(poses)
    # z 만
    A = np.zeros((3 * n, 4))
    b = np.zeros(3 * n)
    for i in range(n):
        A[3 * i:3 * i + 3, :3] = -np.eye(3)
        A[3 * i:3 * i + 3, 3] = R[i][:, 2]
        b[3 * i:3 * i + 3] = -T[i]
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = A @ x - b
    angles = [math.degrees(math.acos(np.clip(R[0][:, 2] @ R[i][:, 2], -1, 1))) for i in range(1, n)]
    out = {"e": float(x[3]), "z_residual": float(np.sqrt(np.mean(res.reshape(-1, 3) ** 2 * 3))),
           "point": [float(v) for v in x[:3]], "angle": max(angles) if angles else 0.0}
    if n >= 3:
        A = np.zeros((3 * n, 6))
        for i in range(n):
            A[3 * i:3 * i + 3, :3] = -np.eye(3)
            A[3 * i:3 * i + 3, 3:] = R[i]
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        res = A @ x - b
        out["d"] = [float(v) for v in x[3:]]
        out["full_residual"] = float(np.sqrt(np.mean(res.reshape(-1, 3) ** 2 * 3)))
    return out


def report(poses, tcp_z):
    if len(poses) < 2:
        print("  계산하려면 자세가 2개 이상 필요합니다.")
        return None
    r = solve(poses)
    print(f"\n=== 계산 ({len(poses)}자세, 최대 기울기 {r['angle']:.1f}도) ===")
    if r["angle"] < 10:
        print("  ! 기울기가 10도보다 작아 오차가 큽니다. 20~30도 기울인 자세를 더 기록하세요.")
    print(f"  펜던트 Z {tcp_z:g} → 계산한 송곳 끝 Z {tcp_z + r['e']:.1f} mm  (차이 {r['e']:+.1f} mm)")
    print(f"  기준점 위치(Base) {[round(v, 1) for v in r['point']]},  맞춤 잔차 {r['z_residual']:.2f} mm")
    if "d" in r:
        dx, dy, dz = r["d"]
        print(f"  (3자세 이상) 전체 TCP 추정: x {dx:+.1f}, y {dy:+.1f}, z {tcp_z + dz:.1f}  잔차 {r['full_residual']:.2f} mm")
        if math.hypot(dx, dy) > 2:
            print("  ! 송곳이 그리퍼 축에서 2 mm 넘게 어긋나 있습니다 (x, y).")
        print(f"  → 펜던트에 넣을 Z (추천, x·y 어긋남까지 고려): {tcp_z + dz:.1f}")
    else:
        print("  (2자세는 x·y 어긋남을 모르므로 Z 가 1~2 mm 틀릴 수 있음. 기울인 자세를 방향 바꿔 1~2개 더 기록 추천)")
    if r["z_residual"] > 2:
        print("  ! 잔차가 2 mm 넘음: 끝을 같은 점에 정확히 맞췄는지 확인하세요.")
    return r


def main():
    parser = argparse.ArgumentParser(description="Skewer TCP Z 확인 (로봇 이동 없음)")
    parser.add_argument("--tcp-z", type=float, default=320.0, help="펜던트에 넣은 Skewer TCP Z (기본 320)")
    parser.add_argument("--out", default=DEFAULT_OUT)
    args = parser.parse_args()

    print(f"펜던트 Skewer TCP = (0, 0, {args.tcp_z:g}, 0, 0, 0) 으로 계산합니다. 로봇은 움직이지 않습니다.")
    print("자세 1: 송곳 수직, 끝을 기준점에 딱 닿게. 자세 2~: 20~30도 기울여 같은 점에 다시 맞춤.")
    reader = Reader()
    poses, result = [], None
    try:
        while True:
            key = input(f"\n[자세 {len(poses) + 1}] Enter=기록 / c=계산 / u=마지막 지우기 / q=종료 > ").strip().lower()
            if key == "q":
                break
            if key == "c":
                result = report(poses, args.tcp_z)
                continue
            if key == "u":
                if poses:
                    poses.pop()
                    print(f"  마지막 기록 지움 (남은 {len(poses)}개)")
                continue
            if key:
                continue
            try:
                tcp, posx, _ = reader.read()
            except RuntimeError as error:
                print(f"  읽기 실패: {error}")
                continue
            if tcp != TCP_NAME:
                print(f"  활성 TCP 가 {tcp!r} 입니다. 펜던트에서 {TCP_NAME} 로 바꾼 뒤 다시 Enter.")
                continue
            poses.append(posx)
            print(f"  기록 {posx}")
            if len(poses) >= 2:
                result = report(poses, args.tcp_z)
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        reader.close()
    if len(poses) >= 2:
        result = report(poses, args.tcp_z)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "tcp_z": args.tcp_z,
                   "poses": poses, "result": result}, f, ensure_ascii=False, indent=2)
    print(f"저장 {args.out}")


if __name__ == "__main__":
    sys.exit(main())
