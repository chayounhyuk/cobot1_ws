# step6_turn_gas_on_off · 가스 켜기 / 끄기

가스레인지 손잡이를 그리퍼로 쥐고 툴 Z(J6 축)로 ±90° 돌려 불을 켜고 끕니다. 전체 공정의 처음(켜기)과 마지막(끄기)에 실행됩니다.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step6_turn_gas_on_off gas_knob on          # 켜기 (전체 속도 기본 60%)
ros2 run step6_turn_gas_on_off gas_knob off 60      # 끄기, 전체 속도 60%
python3 -m step6_turn_gas_on_off.gas_knob --preview # 로봇 연결 없이 좌표만 출력
```

시작 조건: 자동 모드, 빈 그리퍼. 켜기는 손잡이가 꺼진 상태, 끄기는 켜진 상태여야 합니다.
실패하면 종료 코드 1, 팔을 움직이기 전 통신 실패면 종료 코드 3.

## 동작

홈 → 이동 높이(손잡이 Z + 80 mm)로 수직 상승 → 손잡이 위로 수평 이동 → 45 mm 로 벌린 채 수직 하강 → 10 mm 목표 / 20 N 으로 쥐기
→ 순응제어 ON → 툴 Z ±90° → 열기 → 순응제어 OFF → 수직 상승 → 홈

- **손목 감김 방지**: 홈과 켜진 자세는 툴 Z 로 약 180° 차이라 바로 직선 이동하면 제어기가 더 도는 쪽을 골라
  손목이 360° 감깁니다. 그래서 항상 꺼진 손잡이 방향(홈에서 약 90°)을 거쳐 가서 돌린 만큼만 되돌아옵니다 (`route()`).
- **순응제어**: 손잡이 축과 TCP 가 약 1.3 mm 어긋나 있어 그대로 돌리면 옆으로 밉니다. 돌리는 동안 X·Y 를 부드럽게(300 N/m) 해서 따라가게 합니다.
- 각 이동은 목표 도착을 확인하고, 이동이 거부되면 그 자리에서 중단합니다.

## 좌표·설정 (`gas_knob.py` 위쪽)

| 값 | 의미 |
|---|---|
| `TAUGHT_OFF` / `TAUGHT_ON` | 교시 기록 (꺼짐 / 켜짐, 참고용) |
| `KNOB_OFF` | 꺼진 손잡이를 쥐는 자세. 교시가 수직에서 4° 기울어 있어 B = 180 으로 맞춤 (손가락 방향 유지) |
| `TURN_DEG` | 90° (켜기 +, 끄기 −) |
| `GRIP_CMD`, `FORCE_STEPS` | 쥐기 10 mm 목표 (손잡이에 닿으면 힘 한계에서 멈춤), 힘 2.5 N × 8 = 20 N |
| `COMPLIANCE_STX` | 돌리는 동안 순응제어 강성 |
| `OP_SPEED` (60) | 전체 속도 % (실행 인자로 덮어씀) |
| `VEL_MOVE`, `VEL_KNOB`, `VEL_TURN`, `VEL_WRIST` | 이동 / 손잡이로 마지막 80 mm 하강 / 돌리기 / 공중에서 손목만 돌리기 |

## 오프라인 테스트

```bash
cd ~/cobot1_ws/ws_cobot1/src/step6_turn_gas_on_off && python3 -m pytest -q test
```
