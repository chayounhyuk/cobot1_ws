# step3_flip_with_awl · 송곳으로 뒤집기

송곳을 거치대에서 집은 뒤, 판 T1 의 타코야끼 4개(T1-0 ~ T1-3)를 차례로 찍어 180° 돌려 뒤집습니다.
송곳을 쥔 채 경유 자세(`MID_J`)에서 끝나고, 다음 단계(포장)가 송곳을 이어서 씁니다.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step3_flip_with_awl step3_run                  # 송곳 집기 → 4칸 뒤집기, 칸마다 Enter (처음 실행 때 추천)
ros2 run step3_flip_with_awl step3_run --no-step        # Enter 없이 연속
ros2 run step3_flip_with_awl roll_flip --run --step --cells T1-2 T1-3   # 송곳을 이미 쥔 상태에서 일부 칸만
```

시작 조건: bringup(그리퍼 드라이버 포함), 펜던트 **자동 모드**, 빈 그리퍼, 송곳은 거치대.
`roll_flip` 만 실행할 때는 송곳을 쥔 채 송곳 끝을 Z 250 mm 이상으로 올려 두세요 (홈 자세는 송곳 끝이 낮아 검사에서 막힘).
송곳 집기에 실패하면 뒤집기는 하지 않습니다.

## 동작

**1. 송곳 집기** (TCP `GripperDA_v1`, Tool `Tool Weight`)

홈 → 그리퍼 45 mm 열기 + 힘 40 N → 송곳 위 → 수직 하강 → 24 mm 로 닫기 → Z 366.45 까지 상승
→ TCP `Skewer`(0, 0, 337.5) / Tool `Skewer_Weight` 로 전환 (수동 → 설정 → 자동)

그리퍼 명령 앞뒤로 DRL 을 나눠 보내고, 각 DRL 이 끝나면 홈·파지점 도착(1 mm 이내)을 확인한 뒤에만 그리퍼를 움직입니다.
닫은 직후와 상승 뒤 RG2 잡음 신호를 확인해 못 잡았으면 HMI 답을 기다린 뒤 그 자리에서 다시 잡습니다.

**2. 뒤집기** (칸마다, TCP `Skewer`)

```
경유 자세 MID_J → 칸 위 Z 270 (관절 이동) → 찍기 직전 자세로 하강 → 송곳 축 +10 mm 꽂기 → −8 mm 되돌아 나옴
→ Z +90 mm 상승 → J6 +180° → 찌른 높이 +20 mm 까지 하강 → 찌른 높이 −3 mm 까지 5 mm/s 보호 하강
   (|ΔFz| ≥ 6 N 이면 그 자리에서 정지) → 송곳 축 −25 mm 후퇴 → Z 270 → MID_J
```

- **경유 자세**: T1-0·1 과 T1-2·3 은 송곳 방향이 반대라 J1 이 약 140° 다릅니다. 바로 관절 이동하면 송곳 끝이 판까지 내려가므로
  송곳이 아래를 향하고 끝이 Z 약 318 mm 인 `MID_J` 를 거칩니다.
- **실행 전 경로 검사** (제어기 IK/FK): 관절 이동 중 송곳 끝 Z ≥ 180 mm, 직선 구간 관절 급변 10° 이하, 관절 한계(J3 은 펜던트 범위 135°),
  J5 특이점, J6 회전 중 송곳 끝 고정, 정지 높이마다 후퇴 경로. 검사 결과는 `config/roll_preflight_cache.json` 에 저장해 다음 실행에서 다시 씁니다.
- **J3 한계 보정**: T1-2·T1-3 은 기록 자세 그대로면 J3 가 135° 에 걸려, 공 중심을 기준으로 송곳의 수평 방향만 −7° / −5° 돌렸습니다
  (`roll/config.py` 주석에 원래 기록값).
- 터미널과 펜던트 로그(`ROLL <칸>: reached / SAFETY STOP`)에 칸마다 정상 도착 / 안전 정지를 표시합니다.
- 칸마다 끝난 뒤 송곳을 쥐고 있는지 확인하고, 떨어뜨렸으면 HMI 답을 기다린 뒤 송곳 집기부터 다시 해 그 칸부터 이어 갑니다.

## 좌표 / 설정

| 파일 | 내용 |
| --- | --- |
| `pick/config.py` | 홈, `P_GRIP`(송곳 잡는 자세), 그리퍼 폭·힘, 집기 속도 |
| `roll/config.py` | 칸별 찍기 직전 자세(`CELLS`: target + 기준 관절각), `MID_J`, 꽂기·후퇴·상승 거리, 안전 힘 |
| `common/settings.py` | 관절 한계, 검사 간격, 기본 속도, 전체 속도(50%) |

**좌표 다시 기록하기** (로봇은 움직이지 않음, 펜던트로 직접교시)

```bash
ros2 run step3_flip_with_awl record_roll_targets --only T1-0 T1-1 T1-2 T1-3              # 결과 config/roll_targets.json
ros2 run step3_flip_with_awl record_tcp_check --tcp-z <펜던트 값>                         # 송곳 TCP 길이 확인
```

- 칸 좌표: 활성 TCP 가 `Skewer` 일 때, 송곳 끝이 공 표면에 닿기 직전 자세에서 Enter 로 저장합니다. 결과를 `roll/config.py` 의 `CELLS` 에 옮겨 적습니다.
- 송곳 TCP: 송곳 끝을 한 점에 대고 여러 각도로 기울여 기록하면 끝 길이(Z)를 계산합니다. 송곳을 바꾸면 다시 측정하세요.

## 코드 구조

| 경로 | 역할 |
| --- | --- |
| `run_all.py` | `step3_run` (집기 → 뒤집기) |
| `skewer_pick.py` | 송곳 집기 실행 단계 조립 (`build_steps`) |
| `pick/drl.py`, `pick/runner.py` | 집기 DRL 조각, 로봇 연결(`PickRobot`), 상태·TCP 확인, 단계 실행(`run_steps`) |
| `roll/drl.py`, `roll/path.py`, `roll/runner.py` | 칸 하나의 DRL, 직선 구간, 팔 자세 선택·경로 검사 |
| `manual_tests/roll_trial.py` | `roll_flip` (뒤집기만) |
| `common/` | ROS 환경·상태 검사, 좌표 변환, 공통 설정 |
| `tools/` | 칸 좌표·송곳 TCP 기록기 |

```bash
python3 -m step3_flip_with_awl.roll                        # 오프라인 뒤집기 DRL 미리보기 (로봇 연결 없음)
python3 -m step3_flip_with_awl.roll --check --cells T1-0   # 조회와 경로 검사만 (TCP Skewer)
cd ~/cobot1_ws/ws_cobot1/src/step3_flip_with_awl && python3 -m pytest -q test   # 오프라인 테스트 (URDF 모델로 4칸 경로 검사 포함)
```
