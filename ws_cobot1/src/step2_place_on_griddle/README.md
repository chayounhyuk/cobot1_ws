# step2_place_on_griddle · 공 놓기

바닥에 놓인 타코야끼(아이클레이 모형, 지름 약 30 mm)를 그리퍼로 하나씩 집어 판의 칸에 놓습니다.
좌표는 직접교시 값이고 TCP 는 `GripperDA_v1` 입니다. 두산 `DSR_ROBOT2` Python API 로 움직입니다.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step2_place_on_griddle takoyaki_pick_and_place               # 개수를 물어봄 (1~8), 전체 속도 50%
ros2 run step2_place_on_griddle takoyaki_pick_and_place 50 --count 4  # 전체 속도 50%, 4개, 묻지 않음 (시나리오 launch 용)
```

시작 조건: 펜던트 자동 모드, 빈 그리퍼. 실패하면 종료 코드 1, 팔을 움직이기 전 통신 실패면 종료 코드 3.

## 동작 (pick i → place i)

1. Tool `Tool Weight` / TCP `GripperDA_v1` 설정 (수동 → 설정 → 자동), 그리퍼 45 mm 열기 + 힘 2.5 N, 전체 속도 설정, 홈
2. **집기**: 이동 높이로 공 위까지 → 45 mm 로 벌린 채 공 80 mm 위에서 수직으로 천천히 하강 → 28 mm 로 쥐기 → 수직 상승
3. **놓기**: 이동 높이로 칸 위까지 → 칸 40 mm 위부터 순응제어로 천천히 하강 → 45 mm 로 열기 → 수직 상승
4. 다음 공. 끝나면 홈

- 수평 이동은 이동 높이(교시 좌표 중 최고 Z + 60 mm)에서만 합니다. 홈에서도 수직으로 올라갔다 내려옵니다.
- 이동 명령이 거부되면(팔이 닿지 않는 위치 등) 다음 명령으로 넘어가지 않고 그 자리에서 중단합니다.
- 각 이동은 목표에 실제로 도착했는지 확인합니다. HMI STOP 으로 멈추면 START 까지 기다렸다가 이어서 진행합니다.
- 잡기 확인: 못 잡거나 옮기다 떨어뜨리면 그리퍼를 열고 HMI 답(다시 잡기 / 공정 중단)을 기다립니다 (`robot_common/grip_guard.py`).

## 좌표 (`config/takoyaki_taught_poses.json`)

- pick 0~3: 바닥 첫 줄 (X ≈ 566), pick 4~7: 둘째 줄 (X ≈ 630)
- place 0~3 = 판 T1 (= 뒤집기·포장 단계의 T1-0~3), place 4~7 = 판 T2
- 베이스에서 수평 약 650 mm 를 넘으면 이동 높이에서 팔이 닿지 않습니다.
- 다른 파일을 쓰려면 `export TAKOYAKI_POSES=<경로>`

## 설정 (`takoyaki_pick_and_place.py` 위쪽)

| 값 | 의미 |
|---|---|
| `OP_SPEED` (50) | 전체 속도 % (실행 인자로 덮어씀) |
| `VEL_MOVE`, `VEL_SLOW`, `VEL_PLACE`, `VEL_J` | 이동 / 잡으러 내려가기·들어 올리기 / 순응 내려놓기 / 홈 관절 이동 |
| `PICK_APPROACH_DZ` / `PLACE_APPROACH_DZ` | 잡기 80 mm / 놓기 40 mm 위에서부터 수직으로 천천히 |
| `TRAVEL_DZ` | 이동 높이 = 교시 좌표 중 최고 Z + 이 값 (60 mm) |
| `GRIP_CMD` / `OPEN_CMD` | 쥐기 28 mm (`"280"`) / 열기 45 mm (`"450"`) |
| `FORCE_DOWN_STEPS` / `FORCE_UP_STEPS` | 힘 0 N 으로 내린 뒤 2.5 N 으로 (공이 말랑해서 최소 힘) |
| `COMPLIANCE_STX` | 놓을 때 순응제어 강성 (Z 를 낮게 해 닿아도 세게 누르지 않음) |
