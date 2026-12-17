# 3단계 · 송곳 집기와 뒤집기 (`step3_flip_with_awl`)

Doosan M0609 + OnRobot RG2, ROS 2 Jazzy. 송곳을 집어 판 T1 의 타꼬야끼 4개(T1-0 ~ T1-3)를 차례로 뒤집습니다.
2026-12-16 실물에서 4칸 전체 확인.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step3_flip_with_awl step3_run                  # 송곳 집기 → 4칸 뒤집기, 칸마다 Enter (추천)
ros2 run step3_flip_with_awl step3_run --no-step        # Enter 없이 연속
ros2 run step3_flip_with_awl roll_flip --run --step --cells T1-2 T1-3   # 송곳을 이미 쥔 상태에서 일부 칸만 다시
```

시작 전: bringup(그리퍼 드라이버 포함)이 떠 있을 것, 펜던트 **자동 모드**, 그리퍼는 빈 상태, 송곳은 거치대.
`roll_flip` 만 실행할 때는 송곳을 쥔 채 송곳 끝을 Z 250 mm 이상으로 올려 두세요 (홈 자세는 송곳 끝이 낮아 검사에서 막힘).
**Ctrl+C 는 로봇을 멈추지 않습니다.** 멈출 때는 펜던트 / 비상정지.

## 동작

**1. 송곳 집기** (TCP `GripperDA_v1`, Tool `Tool Weight`)
홈 → (PC) 그리퍼 45 mm 열기 + 힘 0 → 40 N → 송곳 위 → 수직 하강 (`P_GRIP` Z 62.02) → (PC) 24 mm 닫기 → Z 366.45 상승
→ TCP `Skewer`(0, 0, 337.5) / Tool `Skewer_Weight` 로 전환 (수동 → 설정 → 자동). 실패하면 뒤집기는 하지 않습니다.

그리퍼는 **Modbus 방식**입니다: `/onrobot/sendCommand` 서비스 → bringup 의 `OnRobotRGControllerServer` → Modbus TCP → Compute Box(192.168.1.1).
bringup PC 에 `pymodbus==3.9.2` 필요. 그리퍼 동작 앞뒤로 DRL 을 나눠 보내고, 각 DRL 이 끝나면 홈/파지점 도착(1 mm)을 확인한 뒤에만 그리퍼를 움직입니다.

**2. 뒤집기** (칸마다, TCP `Skewer`)
경유 관절각 `MID_J`(송곳 아래 방향) → 칸 위 Z 270 접근(관절 이동) → 찍기 직전 기록 자세로 하강 → 송곳 축 +10 mm 꽂기 → −8 mm
→ 그 각도로 Z +90 mm → J6 +180° → 찌른 높이 +20 mm 까지 하강 → 찌른 높이 −3 mm 까지 5 mm/s 보호 하강 (|ΔFz| ≥ 6 N 이면 안전 정지)
→ 송곳 축 −25 mm 후퇴 → Z 270 → `MID_J`

- 칸 사이는 `MID_J` 를 거쳐 이동합니다 (T1-0·1 과 T1-2·3 은 J1 약 140° 차이).
- 실행 전 검사(칸마다, 제어기 IK/FK): 관절 이동 중 송곳 끝 Z ≥ 180 mm, 직선 구간 관절 급변 10°, 관절 한계(J3 은 펜던트 범위 135°), J5 특이점, J6 회전 중 송곳 끝 고정, 정지 높이별 후퇴 경로.
- 터미널과 펜던트 로그(`ROLL <칸>: reached / SAFETY STOP`)에 칸마다 정상 도착 / 안전 정지를 표시합니다.
- T1-2·T1-3 은 J3 135° 를 피하려고 공 중심 기준으로 송곳 수평 방향을 −7° / −5° 돌렸습니다 (`roll/config.py` 주석에 원래 기록값).

## 좌표 / 설정

| 파일 | 내용 |
| --- | --- |
| `pick/config.py` | 홈, `P_GRIP`(송곳 잡는 자세), 그리퍼 폭·힘, 속도 |
| `roll/config.py` | 칸별 찍기 직전 자세(`CELLS`: target + 기록 관절각), `MID_J`, 꽂기·후퇴·상승 거리, 안전 힘 |
| `common/settings.py` | 관절 한계, 검사 간격, 기본 속도 |

칸 좌표는 `ros2 run step3_flip_with_awl record_roll_targets` 로 (결과 `config/roll_targets.json`) 기록합니다 (TCP `Skewer`, 송곳 끝이 공 표면에 닿기 직전, Enter 로 저장).
송곳을 바꾸면 TCP 를 `ros2 run step3_flip_with_awl record_tcp_check --tcp-z <펜던트 값>` 로 확인합니다 (끝을 한 점에 대고 여러 각도로 기울여 기록 → Z 계산).

## 코드 구조

| 경로 | 역할 |
| --- | --- |
| `run_all.py` | `step3_run` (집기 → 뒤집기) |
| `skewer_pick.py` | 송곳 집기 실행 단계 조립 (`build_steps`) |
| `pick/drl.py`, `pick/runner.py` | 집기 DRL 조각, 실물 상태·TCP 확인, 단계 실행(`run_steps`) |
| `pick/timing.py` | 집기 센서 기록(선택) |
| `roll/drl.py`, `roll/path.py`, `roll/runner.py` | 칸 하나의 DRL, 직선 구간, 팔 자세 선택·경로 검사 |
| `manual_tests/roll_trial.py` | `roll_flip` |
| `common/` | 팀 환경·상태 검사, 좌표 변환 |

```bash
python3 -m step3_flip_with_awl.roll                        # 오프라인 뒤집기 DRL 미리보기 (로봇 연결 없음)
python3 -m step3_flip_with_awl.roll --check --cells T1-0   # 조회와 경로 검사만 (TCP Skewer)
cd ws_cobot1/src/step3_flip_with_awl && python3 -m pytest -q test   # 오프라인 테스트 (URDF 모델로 4칸 경로 검사 포함)
```
