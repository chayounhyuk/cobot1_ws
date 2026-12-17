# 1단계 · 열판 기름칠 (붓 집기 → 2판 붓칠 → 붓 반납 → 홈)

Doosan M0609와 OnRobot RG2로 거치대의 붓을 집고, 2판 네 구멍을 붓으로 칠한 뒤, 붓을 거치대에 꽂고 홈으로 돌아오는 ROS 2 Jazzy 패키지입니다.
2026-12-16 실물에서 전체 공정 성공(옛 코드 `brush_cycle_real_trial.py`, 속도 30%). 지금 코드(brush_oil)는 그와 같은 명령을 보낸다.

## 실행

새 Bash 터미널에서 팀 환경을 불러온 뒤 `ws_cobot1` 폴더에서 실행합니다.

```bash
# 오프라인: 실행 단계와 DRL만 출력 (로봇 연결 없음)
python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial

# 실물 (teamreal): 상태 조회만 → 실행 (시작 전 GO 한 번 입력 뒤 끝까지 연속)
python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial --check
python3 -m step1_brush_oil.manual_tests.brush_oil_real_trial --execute
ros2 run step1_brush_oil brush_oil --execute --yes    # GO 입력 없이 (시나리오 launch 용, 2026-12-16 cha)

# 가상 (teamsod + teamsodvir): 경로 검사 → 재생
python3 -m step1_brush_oil.manual_tests.brush_oil_virtual_trial --check
python3 -m step1_brush_oil.manual_tests.brush_oil_virtual_trial --run

# 자동 테스트 (패키지 폴더 ws_cobot1/src/step1_brush_oil에서)
python3 -m pytest -q test
```

실물 실행 전 각 시험 파일 상단의 준비 조건(자동 모드, 빈 그리퍼, 펜던트 TCP·툴 무게 등록, 비상정지 준비)을 확인합니다.
Ctrl+C는 로봇을 멈추지 않습니다.

## 다른 공정에서 부르기

```python
from step1_brush_oil.brush_oil import cycle, robot_link

node, robot = robot_link.connect("my_node")
try:
    cycle.run_brush_oil(robot)          # 점검 → GO 한 번 → 집기·붓칠·반납·홈. 상위에서 확인했으면 confirm=False
finally:
    robot_link.disconnect(node)
```

## 코드 위치 (`step1_brush_oil/brush_oil/`, 정리본)

| 파일 | 역할 |
|---|---|
| `config.py` | 모든 설정값: 교시점, 빼내기 거리, 구멍 좌표, J6 흔들기 각도, 그리퍼 폭·힘, 속도, 허용 오차 |
| `frames.py` | 그리퍼 TCP(GripperDA_v1) ↔ 붓 끝 TCP(Brush) 좌표 변환 |
| `pick.py` / `paint.py` / `put_back.py` | 붓 집기·빼내기 / 2판 붓칠 / 반납·홈 경로 계산 |
| `drl.py` | DRL 문장 생성 |
| `stages.py` | 실행 단계 묶기 (그리퍼 명령에서 DRL 프로그램을 나눔) |
| `gripper.py` | RG2 폭·힘 맞추기, 멈춤 대기, 덜 열리면 재전송 |
| `robot_link.py` | 로봇·그리퍼 통신. robot_common(연결, 상태·모드 검사, TCP 조회, RG2)에서 빌려 쓰는 기능을 이 파일에 모음 |
| `cycle.py` | 전체 실행 순서. 통합용 입구 `run_brush_oil()` |

기존 코드(`brush_pick/`, `brush_paint/`, `brush_return/`, `brush_cycle/`, `tcp_frames.py`, `brush_cycle_real_trial.py`)는
2026-12-17 삭제했다 (cha, 팀원이 정리본 단독 시험 완료). 기존 코드가 만든 DRL·설정·가상 경로는 `test/verified_snapshot.json` 에
저장해 두었고 `test/test_brush_oil.py` 가 정리본이 그것과 같은지 확인한다.
