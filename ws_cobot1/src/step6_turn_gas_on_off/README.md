# step6_turn_gas_on_off

가스레인지 손잡이를 그리퍼로 쥐고 툴 Z(J6 축)로 ±90° 돌려 불을 켜고 끈다.

```bash
ros2 run step6_turn_gas_on_off gas_knob on        # 켜기 (전체 속도 기본 60%)
ros2 run step6_turn_gas_on_off gas_knob off 60    # 끄기, 전체 속도 60%
ros2 run step6_turn_gas_on_off gas_knob --preview # 로봇 연결 없이 좌표만
```
시작 조건: 자동 모드, 빈 그리퍼. 켜기는 손잡이가 꺼진 상태, 끄기는 켜진 상태. 실패하면 종료 코드 1.

## 동작
홈 → 이동 높이(손잡이 Z + 80)로 수직 상승 → 손잡이 위로 수평 이동 → 45 mm 로 벌린 채 수직 하강 → 10 mm 목표 / 20 N 으로 쥐기
→ 순응제어 ON → 툴 Z ±90° → 열기 → 순응제어 OFF → 수직 상승 → 홈.
손목은 항상 꺼진 손잡이 방향(홈에서 약 90°)을 거쳐 가서 돌린 만큼만 되돌아온다 (`route()`, 360° 감김 방지).

## 좌표·설정 (`gas_knob.py` 위쪽)
| 값 | 의미 |
|---|---|
| `TAUGHT_OFF` / `TAUGHT_ON` | 교시 기록 (꺼짐 / 켜짐) |
| `KNOB_OFF` | 꺼진 손잡이를 쥐는 자세. 교시가 수직에서 4° 기울어 B = 180 으로 맞춤 (손가락 방향 유지) |
| `TURN_DEG` | 90° (켜기 +, 끄기 −) |
| `COMPLIANCE_STX` | 돌리는 동안 순응제어 (X·Y 300 N/m: 손잡이 축과 TCP 어긋남 따라감) |
| `OP_SPEED` (60), `VEL_KNOB`, `VEL_TURN` | 전체 속도. 손잡이로 마지막 80 mm 하강과 돌리기는 실제 속도가 예전(30%) 과 같게 값을 낮춤 |
