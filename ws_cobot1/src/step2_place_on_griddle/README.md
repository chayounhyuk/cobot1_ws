# step2_place_on_griddle

바닥에 놓인 타코야끼(아이클레이 모형)를 그리퍼로 집어 판 칸에 놓는다. 좌표는 직접교시 값 (TCP `GripperDA_v1`).

```bash
ros2 run step2_place_on_griddle takoyaki_pick_and_place            # 개수를 물어봄 (1~8)
ros2 run step2_place_on_griddle takoyaki_pick_and_place 50 --count 4   # 전체 속도 50%, 4개, 묻지 않음 (시나리오 launch 용)
```
실패하면 종료 코드 1 (연속 실행에서 다음 단계를 막음).

## 동작 (pick i → place i)
- 시작: Tool `Tool Weight` / TCP `GripperDA_v1` 설정 (수동 → 자동), 그리퍼 45 mm 열기 + 힘 2.5 N, 전체 속도, 홈
- 수평 이동은 이동 높이(좌표 중 최고 Z + 60 mm)에서만. 홈에서도 수직으로 올라갔다 내려옴
- Pick: 45 mm 로 벌린 채 공 80 mm 위에서 수직으로 천천히 내려가 28 mm / 2.5 N 으로 쥐고 수직으로 올라옴
- Place: 판 40 mm 위부터 순응제어로 천천히 내려가 놓기
- 이동 명령이 거부되면(도달 불가 등) 그 자리에서 중단

## 좌표 (`config/takoyaki_taught_poses.json`)
- pick 0~3: 바닥 첫 줄 (x ≈ 566), pick 4~7: 둘째 줄 (x ≈ 630)
- place 0~3 = 판 T1 (= step3·4 의 T1-0~3), place 4~7 = 판 T2
- 베이스에서 수평 약 650 mm 를 넘으면 이동 높이에서 팔이 닿지 않음
- 다른 파일을 쓰려면 `export TAKOYAKI_POSES=경로`

## 설정 (`takoyaki_pick_and_place.py` 위쪽)
| 값 | 의미 |
|---|---|
| `OP_SPEED` (50) | 전체 속도 % (실행 인자로 덮어씀) |
| `VEL_MOVE`, `VEL_SLOW`, `VEL_PLACE`, `VEL_J` | 이동 / 잡으러 내려가기·들어 올리기 / 순응 내려놓기 / 홈 관절 |
| `PICK_APPROACH_DZ` / `PLACE_APPROACH_DZ` | 잡기 80 mm / 놓기 40 mm 위에서부터 수직으로 천천히 |
| `TRAVEL_DZ` | 이동 높이 = 좌표 중 최고 Z + 이 값 (60 mm) |
| `GRIP_CMD` / `OPEN_CMD` | 쥐기 28 mm (`"280"`) / 열기 45 mm (`"450"`) |
| `COMPLIANCE_STX` | 놓을 때 순응제어 강성 |
