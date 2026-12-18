# step4_pack_to_box · 포장과 송곳 반납

송곳을 쥔 채(뒤집기 단계가 끝난 자세) 판 T1 의 공을 하나씩 찍어 포장 상자로 옮겨 빼고, 끝나면 송곳을 거치대에 반납합니다.
TCP `Skewer` (0, 0, 337.5) / Tool `Skewer_Weight`. 뒤집기 단계(`step3_flip_with_awl`)의 로봇 연결·검사 코드를 다시 씁니다.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step4_pack_to_box pack_to_box                # 칸마다 / 포장대 하강 전 / 반납 전 Enter
ros2 run step4_pack_to_box pack_to_box --no-step      # 연속
ros2 run step4_pack_to_box pack_to_box --cells T1-0 T1-1
ros2 run step4_pack_to_box pack_to_box --preview      # 로봇 연결 없이 DRL 미리보기
ros2 run step4_pack_to_box pack_to_box --check        # 로봇 이동 없이 MID_J 기준 전체 경로 검사
ros2 run step4_pack_to_box pack_to_box --no-return    # 송곳 반납 안 함
ros2 run step4_pack_to_box pack_to_box --return-only  # 송곳 반납만
ros2 run step4_pack_to_box record_pack_poses          # 좌표 기록 (로봇 이동 없음)
```

시작 조건: 펜던트 자동 모드, 송곳을 쥔 상태, 송곳 끝 Z 250 mm 이상. 기본 시작 자세는 뒤집기 단계가 끝난 `MID_J`.

## 동작

**공 하나**

```
칸 위 Z 270 → 찍기 직전 자세로 수직 하강 → 송곳 축 +10 mm 꽂기 (5 mm/s, |ΔF| ≥ 10 N 이면 정지하고 그대로 들고 감)
→ 꽂은 높이 +90 mm → 그 높이로 포장 상자 위 → BOX 자세까지 수직 하강 → Z −10 mm
→ 송곳 축 −30 mm 고정 후퇴 (상자 벽이 공을 막아 송곳만 빠짐) → Z 270 상승 → 다음 칸
```

`--no-step` 이면 공 하나(꽂기~빼기)를 DRL 하나로 보내 포장대 위에서 멈추지 않습니다.
후퇴하는 동안 PC 가 읽은 힘을 `logs/force_*.json` 에 기록하고 요약을 터미널에 보여 줍니다 (펜던트 로그 `pull force peak`).

**송곳 반납**

```
Z 270 으로 거치대 위 → 수직 보호 하강 (15 mm/s, 10 N 이면 그 자리에서 멈추고 그리퍼를 엶) → 45 mm 열기
→ 수직 상승 → TCP GripperDA_v1 / Tool Weight → 홈
```

거치대 좌표는 뒤집기 단계의 `P_GRIP`(송곳 잡는 자세)을 송곳 끝 기준으로 바꿔 씁니다.

## 경로 검사

제어기 역기구학으로 관절 한계·급변·특이점을 검사합니다. 경로를 구간(칸으로 가기 · 칸 안 · 반납)으로 나눠,
구간 자세와 팔 자세 해, 검사 설정을 이름표로 `config/preflight_cache.json` 에 저장합니다.
같은 구간이면 칸 조합이나 순서가 달라도 다시 검사하지 않고, 좌표·동작 값이 바뀐 구간만 다시 검사합니다.

## 좌표 / 설정

| 파일 | 내용 |
|---|---|
| `config/pack_poses.json` | T1-0~3 (송곳이 공에 들어가기 직전, 송곳 수직), BOX (공을 꽂은 채 상자 위, 송곳 50° 기울임) |
| `step4_pack_to_box/config.py` | 꽂기·상승·후퇴 거리, 힘 기준, 속도 |

## 오프라인 테스트

```bash
cd ~/cobot1_ws/ws_cobot1/src/step4_pack_to_box && python3 -m pytest -q test   # URDF 모델로 MID_J 에서 4칸 + 반납 전체 검사 포함
```
