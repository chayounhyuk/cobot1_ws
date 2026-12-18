# robot_common · 공용 기능

여러 단계가 함께 쓰는 로봇 연결, 그리퍼, 검사 기능을 모은 Python 라이브러리 패키지입니다. 실행 명령(노드)은 없습니다.
붓(step1)·소스(step5) 단계가 주로 쓰고, 잡기 확인(`grip_guard`)은 붓·공 놓기·송곳 집기에서, 전체 속도(`speed`)는 붓·뒤집기·포장에서 씁니다.
불러오기만으로는 ROS 에 연결하거나 로봇을 움직이지 않습니다 (ROS 관련 import 는 함수 안에서 함).

## 모듈

| 모듈 | 내용 |
|---|---|
| `config.py` | TCP 이름, 두산 운전 모드 번호, RG2 서비스 이름·폭·힘 기준, DRL 대기 시간 |
| `poses.py` | 홈 관절각 `HOME` 과 홈 자세 `P_HOME` |
| `connection.py` | `RobotLink`: ROS 노드 연결, 서비스 호출(첫 요청 전 대기, 읽기 전용 조회 재시도), DRL 전송과 종료 대기, `run_safely`(팔 이동 전 실패면 종료 코드 3) |
| `robot_mode.py` | 실물 제어기·대기 상태·자동 모드 확인, 모드 전환 |
| `tcp.py` | 현재 TCP 확인, 등록된 TCP 로 전환 (`prepare_tcp`) |
| `rg2.py` | RG2 서비스 통신: 명령 서비스 확인, 명령 보내기, 상태 읽기 |
| `gripper.py` | RG2 동작: 열기(덜 열리면 다시 보냄), 잡기, 힘 맞추기, 멈출 때까지 기다리기 |
| `grip_guard.py` | 잡기 확인: RG2 잡음 신호를 보고, 못 잡았으면 HMI 에 알리고 답(다시 잡기 / 공정 중단)을 기다림 |
| `speed.py` | 시나리오 전체 속도 (`TAKOYAKI_SPEED` 환경변수가 있으면 각 단계 기본값 대신 사용) |
| `checks.py` | ROS 환경 검사, 좌표·관절각 값 검사, 관절 한계 |
| `geometry.py` | 자세 회전 계산, 툴/베이스 방향 이동, 직선 보간 |
| `motion_settings.py` | 경로 검사 간격, 관절 한계 여유, 기본 속도 |
| `m0609_model.py` | M0609 URDF 정기구학 (오프라인 경로 검사 테스트용) |

## 그리퍼 (RG2, Modbus)

- 명령 서비스 `/onrobot/sendCommand` (onrobot_rg_msgs/SetCommand): 숫자 문자열 = 목표 폭(0.1 mm 단위), `"i"` / `"d"` = 힘 ±2.5 N
- 상태 서비스 `/dsr01/rg2/status` (std_srvs/Trigger): 동작 중·잡음 신호·폭(mm)을 JSON 으로 돌려줌
- 힘은 명령에 직접 넣을 수 없어서 `set_force` 가 `"d"` 16번(0 N) 뒤 `"i"` 를 필요한 만큼 보냅니다.
- 열기는 폭이 목표에서 2 mm 넘게 모자라면 같은 명령을 최대 2번 다시 보내고, 잡기는 물체 때문에 넓게 멈추는 것이 정상이라 다시 보내지 않습니다.

## 잡기 확인 (`grip_guard`)

| 토픽 / 서비스 | 형식 | 용도 |
|---|---|---|
| `/dsr01/rg2/status` | std_srvs/Trigger | RG2 잡음 신호(flags bit 1) 읽기 |
| `/kitchen/grip_alarm` | std_msgs/String (JSON) | 못 잡았음 / 떨어뜨림 알림 (답을 기다리는 동안 1초마다 다시 보냄) |
| `/kitchen/grip_answer` | std_srvs/Trigger | HMI 의 답 `retry` / `abort` |

반죽(공)은 말랑해서 폭으로는 잡았는지 구분되지 않아 신호만 봅니다. ROS 가 돌고 있지 않으면(오프라인 실행) 확인하지 않습니다.

## 사용 예

```python
from robot_common.tcp import prepare_tcp

# 현재 TCP 가 공정 목표와 다르면 중단한다. allow_change=True 면 수동 → TCP 선택 → 자동 순으로 바꾼다.
prepare_tcp(robot, allow_change=False)
```

`robot` 은 `tcp`, `srv`, `call`, `check_idle`, `get_mode`, `set_mode` 를 제공해야 합니다 (`connection.RobotLink` 가 제공).

## 오프라인 테스트

```bash
cd ~/cobot1_ws/ws_cobot1/src/robot_common && python3 -m pytest -q test
```
