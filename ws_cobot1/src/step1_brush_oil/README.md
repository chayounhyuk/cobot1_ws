# step1_brush_oil · 붓 기름칠

거치대의 붓을 집어 판(2판) 구멍을 공 개수만큼 기름칠하고, 붓을 거치대에 돌려놓은 뒤 홈으로 돌아옵니다.
붓을 든 동안은 붓 끝 TCP(`Brush`)로 움직입니다.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial              # 오프라인: 실행 단계와 DRL 만 출력
python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial --check      # 실물 상태 조회만, 이동 없음
ros2 run step1_brush_oil brush_oil --execute                              # 실물 실행: GO 한 번 입력 뒤 끝까지 연속
ros2 run step1_brush_oil brush_oil --execute --yes --count 2              # GO 없이, 2칸 (시나리오 launch 용)
```

시작 조건: 자동 모드, 대기 상태, 빈 그리퍼, 붓은 거치대에 세워 둠. 펜던트에 TCP `GripperDA_v1`·`Brush` 와 Tool `Tool Weight`·`Brush_Weight` 등록.
RG2 명령 서비스 `/onrobot/sendCommand` 와 상태 서비스 `/dsr01/rg2/status` 필요. 시작 자세는 어디든 되며, 첫 동작으로 붓 앞 접근점까지 관절 이동합니다
(화면에 표시되는 "가장 크게 도는 관절" 을 보고 걸리는 것이 없는지 확인한 뒤 GO).

## 동작

1. **붓 집기** (TCP `GripperDA_v1`): 붓 앞 50 mm 접근점 → 30 mm 로 열고 진입 → 12 mm / 30 N 으로 잡기
   → 빼내기: Z +10 → X +20 → Z −5 → −Y 100 (거치대 걸림을 피하는 순서)
2. **붓칠** (TCP `Brush`, Tool `Brush_Weight`): 구멍마다 위에서 수직으로 내려가 10 mm 더 넣고, J6 를 +각도 → −각도 → 0 으로 흔듦
   (④ 구멍 3°, 나머지 5°). 칠하는 순서는 공 놓기 단계가 공을 놓는 순서(A → B → C → D)
3. **반납** (TCP `GripperDA_v1`): 빼내기를 거꾸로 하고 거치대 10 mm 위에서 그리퍼를 열어 놓음 → 홈

- 그리퍼 명령 앞뒤로 DRL 을 나눠 보내고, 각 DRL 이 끝나면 도착을 확인한 뒤에만 다음으로 넘어갑니다.
- 잡은 직후와 붓칠이 끝난 뒤(반납 전) RG2 잡음 신호를 확인해, 붓을 놓쳤으면 HMI 답을 기다립니다.
- 오류가 나면 명령을 다시 보내지 않고 그 자리에서 멈춥니다.

## 다른 코드에서 부르기

```python
from step1_brush_oil.brush_oil import cycle, robot_link

node, robot = robot_link.connect("my_node")
try:
    cycle.run_brush_oil(robot)          # 점검 → GO 한 번 → 집기·붓칠·반납·홈. 상위에서 확인했으면 confirm=False
finally:
    robot_link.disconnect(node)
```

## 코드 구조 (`step1_brush_oil/brush_oil/`)

| 파일 | 역할 |
|---|---|
| `config.py` | 모든 설정값: 교시점, 빼내기 거리, 구멍 좌표(`HOLES`), 칠 순서, J6 흔들기 각도, 그리퍼 폭·힘, 속도, 허용 오차 |
| `frames.py` | 그리퍼 TCP(`GripperDA_v1`) ↔ 붓 끝 TCP(`Brush`) 좌표 변환 |
| `pick.py` / `paint.py` / `put_back.py` | 붓 집기·빼내기 / 붓칠 / 반납·홈 경로 계산 |
| `drl.py` | DRL 문장 생성 |
| `stages.py` | 실행 단계 묶기 (그리퍼 명령 사이로 DRL 프로그램을 나눔) |
| `gripper.py` | RG2 폭·힘 맞추기 (`robot_common.gripper` 사용) |
| `robot_link.py` | 로봇·그리퍼 통신 (`robot_common` 기능을 모음), 도착 확인 |
| `cycle.py` | 전체 실행 순서. 다른 코드에서 부르는 입구 `run_brush_oil()` |

## 오프라인 테스트

```bash
cd ~/cobot1_ws/ws_cobot1/src/step1_brush_oil && python3 -m pytest -q test
```

`test/verified_snapshot.json` 은 실물에서 검증한 붓 공정의 단계·DRL·설정값입니다. 테스트가 지금 코드가 만드는 DRL 이 이것과 글자까지 같은지 확인합니다.
