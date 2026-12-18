# step5_apply_sauce · 소스와 가쓰오부시

포장 상자(140 × 70 mm)에 담긴 타코야끼 위로 소스를 짜고 가쓰오부시를 뿌립니다.
소스통을 집어 상자 위에서 뒤집고 사인파 경로로 움직이며 그리퍼로 조금씩 조여 짜고, 통을 제자리에 돌려놓은 뒤
가쓰오부시 통을 집어 뒤집어 흔들어 뿌리고 돌려놓습니다. 두 통 모두 TCP `GripperDA_v1` 로 다룹니다.

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
python3 -m step5_apply_sauce.manual_tests.no_grip_trial            # 오프라인: 경로만 출력
python3 -m step5_apply_sauce.manual_tests.no_grip_trial --check    # 상태와 경로 조회만, 이동 없음
ros2 run step5_apply_sauce sauce --run                             # 실물 1회 실행
ros2 run step5_apply_sauce sauce --run --speed 50 --force 40       # 시작 전 전체 속도 50%·RG2 힘 40 N 으로 맞추고 실행 (시나리오 launch 용)
```

시작 조건:

- Discovery Server 를 쓰는 ROS 설정 (도메인 30 또는 31 + `ROS_DISCOVERY_SERVER`). 로컬 전용 설정에서는 실행하지 않습니다.
- 홈 자세 (J1~J6 = 0, 0, 90, 0, 90, 0). TCP 가 홈에서 1 mm·1° 이내인데 관절각이 0.2° 넘게 다르면 시작하지 않습니다.
- TCP `GripperDA_v1`. 다르면 `--run --change-tcp` 로 등록된 TCP 로 바꿉니다.
- 빈 RG2, RG2 명령·상태 서비스가 각각 하나씩 있음. 소스통·가쓰오부시 통은 제자리.

고무 소스통은 RG2 잡음 신호가 켜지지 않고 눌리며 버텨서 조임 목표 폭에 닿지 않습니다. 그래서 실물 실행은 그리퍼가 **멈췄는지만**
확인합니다 (`grip_hands.NoGripHand`). 통이 빠지거나 그리퍼가 열리지 않아도 멈추지 않으므로 작업자가 지켜보세요.

## 동작

**소스**

```
홈 → 소스통 앞 → 잡기 → 상자 높이로 들어 올려 상자 위로 → J6 −180° (통 뒤집기)
→ 사인파 도포: X = 20·sin(6πt), Y = −70t (경유점 49개를 movesx 한 줄로, 멈춤 없이)
   도포하는 동안 진행 거리에 따라 RG2 폭을 조금씩 좁혀 짬
→ J6 +180° (되돌리기) → 소스통 제자리에 놓기 → 후퇴
```

- 도포 중 TCP 가 경유점을 이은 선에서 3 mm 넘게 벗어나면 조이기를 멈춥니다 (`sauce/progressive_width.py`).
- 상자 끝까지 다 뿌리면 넘치므로 진행 거리는 상자 길이보다 40 mm 짧은 70 mm 입니다.

**공정 연결 (소스 → 가쓰오부시)**

1. 소스통을 놓고 그리퍼를 연 뒤 후퇴 명령의 실행과 정지를 확인하고 두 번 측정합니다.
2. 교시한 후퇴점과 위치 1 mm, 방향 1°, 관절각 1° 이내면 그대로 진행합니다.
3. 후퇴가 덜 끝났으면 남은 직선 구간을 계산해 경로를 검사한 뒤 한 번만 다시 접근합니다.
4. 통 쪽으로 직선을 벗어났거나 그리퍼 개방, 측정 안정성, TCP, 팔 배치, 경로가 확인되지 않으면 다음 이동을 막습니다.

**가쓰오부시**

```
후퇴점에서 65 mm 로 열기 → 통에 수평 진입 → 잡기 → 들어 올려 상자 위로 → J6 회전(통 뒤집기)
→ 흔들며 뿌리기 → 통 세우기(TCP 위치 고정, 자세만 복원) → 통 제자리에 놓기 → 홈
```

## 경로 검사 저장

실행 전 경로 검사에 쓰는 제어기 역기구학·정기구학·팔 배치 답을 `config/kinematics_preflight_cache.json` 에 저장해
다음 실행에서 다시 씁니다 (`kinematics_cache.py`). 실행할 때마다 홈 정기구학을 한 번 실제로 물어 저장값과 0.01 넘게 다르면 전부 버립니다.

## 코드 구조

`manual_tests/` 에는 실행 파일만 두고, 나머지는 실행 파일이 불러 쓰는 부품입니다.

| 파일 | 설명 |
| --- | --- |
| `manual_tests/no_grip_trial.py` | 실물 실행 파일 (`sauce`). `NoGripHand` 판정, 홈 복귀 뒤 재계산 생략 |
| `runner.py` | 명령행 옵션(`--check`, `--run`, `--change-tcp`, `--speed`, `--force`), ROS 노드 시작과 종료 |
| `execution.py` | 전체 순서 `cycle()`: 시작 조건 확인, 경로 계산, 소스 도포·반납, 공정 연결, 가쓰오부시, 홈 확인 |
| `planning.py` | 경로 생성, 초기 계산과 도착 후 경로 재검사 |
| `handoff.py` | 소스 → 가쓰오부시 공정 연결: 그리퍼 개방과 정지 확인, 후퇴점 오차 판정과 조건부 재접근 |
| `grip_hands.py` | RG2 판정: `NoGripHand`(정지 여부만, 실물용), `InitialHand`(폭·잡음 신호까지, 테스트용) |
| `rg2_connection.py` | RG2 명령·상태 서비스가 각각 하나씩 있는지 탐색 |
| `kinematics_cache.py` | 기구학 답 저장·재사용 |
| `sauce/` | 소스통 좌표·경로(`box_140_*`, `real_path`), 사인파 도포, RG2 조이기(`progressive_width`), 설정(`real_config` 등) |
| `katsuobushi/` | 가쓰오부시 통 접근점·흔들기(`points`), 동작 계획(`motion`), 로봇 연결·DRL(`real`), 도착 확인(`arrival`) |

## 오프라인 테스트

```bash
cd ~/cobot1_ws/ws_cobot1/src/step5_apply_sauce
env -u ROS_DISCOVERY_SERVER -u ROS_SUPER_CLIENT ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -m pytest -q test
```

URDF 모형(`test/conftest.py`)으로 제어기 응답을 흉내 내 전체 경로 계획, 기구학 답 저장 재사용, 도달 범위를 검사합니다.
같은 작업공간에 `step3_flip_with_awl`, `robot_common` 과 `ws_dsr` 의 M0609 URDF 가 있어야 합니다.
