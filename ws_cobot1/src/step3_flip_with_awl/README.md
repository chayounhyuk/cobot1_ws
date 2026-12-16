# 3단계 · 송곳 집기와 뒤집기

Doosan M0609와 OnRobot RG2를 사용하는 ROS 2 Jazzy 패키지입니다. 기존 코드에서 꼬치와 송곳은 같은 도구를 가리킵니다. 집기와 뒤집기는 각각 실행하며 4단계에서 송곳을 반납합니다.

## 1. 로봇 없이 먼저 확인하기

팀 저장소 루트에서 시작합니다. 다음 명령은 집기 경로를 출력하고 관련 테스트를 실행합니다.

아래 괄호 안의 명령은 패키지 폴더에서 실행되고, 끝나면 저장소 루트로 돌아옵니다. 미리보기에는 Python 3만 필요합니다. 테스트에는 pytest와 SciPy도 필요합니다.

```bash
(
  cd ws_cobot1/src/step3_flip_with_awl || exit 1
  python3 -m step3_flip_with_awl.skewer_pick --speed 1 --lift-mm 0
  python3 -m pytest -q test/test_pick.py test/test_pick_virtual.py
)
```

첫 줄에 `미리보기 (로봇 연결 없음)`이 표시되고 두산 로봇 언어(DRL) 코드가 출력됩니다. 테스트는 로봇에 연결하지 않습니다. 뒤집기를 포함한 전체 검사는 패키지 루트에서 `python3 -m pytest -q test`로 실행합니다.

## 2. ROS 2에서 빌드하기

새 Bash 터미널에서 저장소 루트로 이동합니다. 팀에서 별도로 설치한 `ws_dsr` 경로를 확인하세요. 드라이버 환경에 `dsr_common2`, `dsr_msgs2`, `onrobot_rg_msgs`가 필요합니다. 가상 시험에는 `m0609_rg2_bringup`과 에뮬레이터도 필요합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/team_project/ws_dsr/install/local_setup.bash
cd ws_cobot1
colcon build --packages-select step3_flip_with_awl --symlink-install
source install/local_setup.bash
ros2 pkg prefix step3_flip_with_awl
ros2 pkg executables step3_flip_with_awl
ros2 run step3_flip_with_awl skewer_pick --speed 1 --lift-mm 0
```

패키지 경로가 방금 빌드한 작업 공간을 가리키고 실행 목록에 `step3_flip_with_awl skewer_pick`이 나타나야 합니다. 마지막 명령도 미리보기입니다. 다른 작업 공간이 표시되면 새 터미널에서 환경을 다시 불러오세요.

## 3. 가상 로봇으로 확인하기

터미널 두 개에서 각각 이 저장소의 `ws_cobot1` 폴더로 이동하고 아래 설정을 실행합니다. 개인 워크스페이스를 불러오지 않은 새 터미널을 사용하세요.

```bash
source /opt/ros/jazzy/setup.bash
source ~/team_project/ws_dsr/install/local_setup.bash
source install/local_setup.bash
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export ROS_DOMAIN_ID=30
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "$ROS_DOMAIN_ID"
```

터미널 A에서 로컬 가상 로봇을 시작합니다. 이미 같은 가상 환경을 실행 중이면 중복 실행하지 마세요.

```bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=virtual host:=127.0.0.1 port:=12345
```

터미널 B에서 먼저 가상 상태와 목표점을 검사합니다. 가상 시스템, 대기 상태, 자동 모드, 기본 플랜지 TCP와 가상 그리퍼 서비스가 확인되어야 합니다.

```bash
python3 -m step3_flip_with_awl.pick.virtual --speed 1 --lift-mm 30
```

검사가 통과하고 빈 가상 장면을 확인한 후에만 아래 명령으로 한 번 움직입니다.

```bash
python3 -m step3_flip_with_awl.pick.virtual --speed 1 --lift-mm 30 --run
```

홈 이동 → 그리퍼 열기 → XY 접근 → 방향 정렬 → 하강 → 닫기 → 30mm 상승 순서입니다. 가상 도착 확인만으로 실제 파지나 충돌 여유를 판단할 수 없습니다.

## 4. 옵션과 실물 실행 주의사항

| 옵션 | 동작 |
| --- | --- |
| `--speed` | 1, 1.5, 3, 4, 5 중 선택. 기본값은 5이며 구간별 제한이 있습니다. |
| `--lift-mm` | 일반 skewer_pick의 기본값은 304.43 mm입니다. GripperDA_v1 기준 Base Z 62.02 → 366.45 mm 도착과 정지를 확인한 뒤 GripperDA_v1을 유지합니다. 기존 0~154.43 mm 지정 시 GripperDA_v1을 유지합니다. 0은 닫고 종료합니다. 가상 시험 기본값은 100 mm입니다. |
| `--clearance-speed` | 실물에서 거치대를 최초 이탈할 때 10, 15, 20mm/s 중 선택합니다. 기본값은 15이며 20은 실기 미검증입니다. |
| `--timing` | 실물 실행과 함께 사용하면 센서 기록을 `~/pick_timings/`에 저장합니다. |

**실물 제어 옵션은 현장 담당자만 사용하세요.** 기본 `skewer_pick --execute GripperDA_v1`은 실물 제어기, 정지 및 자동 모드를 먼저 확인합니다. 활성 TCP가 다르면 이동 전에 등록된 GripperDA_v1을 선택하고 자동 모드 복귀를 확인합니다. 후속 검사에서 이동이 취소돼도 변경된 TCP는 유지됩니다. 시작할 때 Tool(무게)도 `Tool Weight`로 맞추고, 정식 PICK 도착 확인 후 TCP `Skewer`, Tool `Skewer_Weight`로 자동 전환합니다(수동 → 설정 → 자동). TCP가 바뀌면 표시 좌표가 달라집니다. 전환 실패 시 다시 집지 말고 펜던트에서 상태를 확인하세요. `--tcp-only`와 단거리 옵션은 기존처럼 이동 전에 GripperDA_v1을 설정할 수 있습니다.

**그리퍼는 Modbus 방식입니다 (DO/WebLogic 사용 안 함).** 실물 PICK 은 그리퍼를 `/onrobot/sendCommand` 서비스로 움직입니다(bringup 의 `OnRobotRGControllerServer` → Modbus TCP → Compute Box). 그래서 DRL 을 그리퍼 동작 앞뒤로 나눠 보냅니다: 홈 복귀 DRL → (PC) `450` 45 mm 열기 + 힘 0 N(`d`×16) → 40 N(`i`×16) → 접근·정렬·하강 DRL → (PC) `240` 24 mm 닫기, 1초 대기 → 상승 DRL. 각 DRL 이 끝나면 홈/파지점 도착(1 mm)을 확인하고 틀리면 그리퍼를 움직이지 않고 중단합니다. 이미 홈이면 홈 DRL 은 건너뜁니다. bringup PC 에 `pymodbus==3.9.2` 가 필요합니다. 예전 DO 방식 수동 시험(`grip_trial`, `grip_drl_trial`, `pick_high_trial`)은 2026-12-16 삭제했습니다. 그립 높이 확인은 `ros2 run step3_flip_with_awl grip_height_test` (송곳 위에서 Enter 로 하강·파지, Modbus).

강의실에서는 새 터미널에서 아래 환경을 설정합니다. `teamsod`를 다시 실행하면 로컬 도메인 30으로 돌아갑니다.

```bash
teamsod
unset ROS_AUTOMATIC_DISCOVERY_RANGE
export ROS_DOMAIN_ID=31 ROS_DISCOVERY_SERVER=172.24.3.240:11811 ROS_SUPER_CLIENT=TRUE
ros2 run step3_flip_with_awl skewer_pick  # 연결 없는 미리보기
```

- 팀 네임스페이스는 `/dsr01/dsr_controller2`입니다. 연결 대상과 등록된 TCP, 교시점, 빈 그리퍼, 시작 자세와 전체 이동 경로를 현장에서 확인하세요. 다른 작업대에 교시값을 그대로 사용하지 마세요.
- **정식 PICK의 `--execute GripperDA_v1`과 굴리기 `manual_tests.roll_trial --run`은 검사 통과 즉시 추가 입력 없이 각각 한 번 실행됩니다.** 명령을 입력하기 전에 PICK은 빈 그리퍼와 경로를, 굴리기는 송곳 고정, 삽입 방향·깊이 및 열판과 손목의 간섭을 확인하세요. 두 동작은 자동으로 이어지지 않습니다.
- `python3 -m step3_flip_with_awl.roll --check`는 상태와 경로만 조회합니다. TCP가 다르면 현재 이름을 표시하고 검사를 중단합니다. 굴리기 `--run`은 TCP부터 조회합니다. 이미 Skewer이면 모드와 TCP를 그대로 두며, 수동 상태에서는 이동이 차단됩니다. 다른 TCP이면 실물 제어기와 정지 상태를 확인하고 수동 모드에서 Skewer를 선택합니다. 선택 성공 후 자동 모드로 전환하고 활성 TCP와 상태를 재확인한 후 경로를 계산합니다. 전환 실패 시 수동 모드로 남을 수 있으므로 펜던트를 확인하세요. 이후 경로 검사가 실패해도 TCP는 Skewer로 유지됩니다.
- 전송 후에는 컨트롤러가 독립 실행됩니다. 터미널의 Ctrl+C나 조회 시간 초과로 로봇 정지를 판단하지 마세요. 상태 확인 전에 재전송하지 마세요.
- 완료 판정은 목표 XYZ에 대한 검사입니다. 실제 파지는 별도로 확인해야 합니다. 종료 시 그리퍼가 닫혀 있으며 자동 반납이나 홈 복귀는 없습니다.

## 5. 수정할 파일 찾기

| 패키지 내 경로 | 역할 |
| --- | --- |
| `step3_flip_with_awl/skewer_pick.py` | 명령행 옵션과 Modbus 그리퍼 실행 단계(`build_steps`) 조립 |
| `step3_flip_with_awl/pick/config.py` | J1~J6 홈 각도(도), Base 기준 TCP 좌표 XYZ(mm)와 방향 ABC(도), 속도 |
| `step3_flip_with_awl/pick/drl.py` | 단계별 DRL 생성 |
| `step3_flip_with_awl/pick/runner.py` | 실물 TCP와 상태 확인, 실행 요청과 결과 검사 |
| `step3_flip_with_awl/pick/virtual.py` | 가상 로봇 전용 검사와 실행 |
| `step3_flip_with_awl/pick/timing.py` | 센서 기록과 시간 분석 |
| `test/test_pick.py`, `test/test_pick_virtual.py` | 오프라인 자동 테스트 |
| `test/compare_pick_timing.py` | 기존 측정 CSV가 있는 PC에서 분석 결과 비교 |

수정 후에는 오프라인 테스트를 먼저 실행하세요. 빌드 결과인 `build/`, `install/`, `log/`는 수정하거나 커밋하지 않습니다.

## 전체 실행 (송곳 집기 → 4칸 뒤집기)

```bash
ros2 run step3_flip_with_awl step3_run            # 칸마다 Enter (추천)
ros2 run step3_flip_with_awl step3_run --no-step  # Enter 없이 연속
```

`skewer_pick --execute GripperDA_v1` 과 `roll_flip --run --step` 을 차례로 실행합니다. 송곳 집기가 실패하면 뒤집기는 하지 않습니다. 시작 전 펜던트는 자동 모드, 그리퍼는 빈 상태, 송곳은 거치대에 있어야 합니다.

## 6. 굴리기(뒤집기) - 칸별

판 T1 의 4칸(T1-0 ~ T1-3)을 차례로 뒤집습니다. 칸 하나의 동작 (TCP Skewer):

경유 관절각 `MID_J`(송곳이 아래를 향함) → 칸 위 Z 270 mm 접근(관절 이동) → 찍기 직전 기록 자세로 수직 하강 → 송곳 축 +10 mm 삽입 → −8 mm → Z +90 mm → J6 +180°
→ 찌른 높이 +20 mm 까지 하강 → **찌른 높이 −3 mm 까지 5 mm/s 보호 하강** (좌표로 돌아옴. |ΔFz| ≥ 6 N 이면 그 자리에서 안전 정지) → 송곳 축 −25 mm 후퇴 → Z 270 mm → `MID_J`

2026-12-16: 송곳 교체(Skewer TCP Z 337.5). 회전 후 내리기를 힘 감지(판에 닿을 때까지)에서 좌표(찌른 높이로 복귀)로 바꾸고, 힘은 좌표가 틀렸을 때 판·공을 누르지 않게 하는 안전 정지로만 씁니다.

- 칸마다 송곳 방향과 팔 자세가 다릅니다(T1-0·1 과 T1-2·3 은 J1 이 약 140° 차이). 그래서 칸 사이는 `MID_J` 를 거쳐 관절 이동하고, 접근 자세는 기록한 관절각(`ref_j`)과 같은 팔 자세 해로 제어기 역기구학을 풀어 정합니다.
- 실행 전 검사(칸마다): 관절 이동 중 송곳 끝 최저 Z ≥ 180 mm, 직선 구간 관절 급변(10°)·관절 한계·J5 특이점, J6 회전 중 송곳 끝 고정, 보호 하강 정지 높이(바로 정지 / 찌른 높이)별 후퇴·상승 경로.
- 힘 감시는 DRL 안(컨트롤러)에서 `amovel` + `get_tool_force` 로 하고 안전값을 넘으면 `stop(DR_SSTOP)`. 펜던트 로그 `ROLL <칸>: reached / SAFETY STOP`, 터미널에도 칸마다 정상 도착 / 안전 정지를 표시합니다.

```bash
python3 -m step3_flip_with_awl.roll                          # 오프라인 미리보기 (4칸)
python3 -m step3_flip_with_awl.roll --check --cells T1-0     # 조회와 경로 검사만 (TCP 가 Skewer 여야 함)
ros2 run step3_flip_with_awl roll_flip --run --cells T1-0 --step   # 실물: 칸마다 Enter 후 전송
ros2 run step3_flip_with_awl roll_flip --run                 # 실물: 4칸 연속 (검사 통과 즉시 진행)
```

칸 좌표는 `ws_cobot1/tools/record_roll_targets.py` 로 기록해 `roll/config.py` 의 `CELLS` 에 넣습니다 (송곳 끝이 공 표면에 닿아 들어가기 직전, Base / Skewer posx 와 posj).

| 파일 | 역할 |
| --- | --- |
| `roll/config.py` | 칸별 교시점(`CELLS`), 경유 자세, 힘 감지·후퇴 값, 속도 |
| `roll/path.py` | 직선 구간과 정지 높이별 후퇴 구간, 검사 표본 |
| `roll/drl.py` | 칸 하나의 DRL (힘 감시 루프 포함) 생성 |
| `roll/runner.py` | 팔 자세 해 선택, 경로 검사, `--check` |
| `manual_tests/roll_trial.py` | 실물 실행 (`roll_flip`) |
| `common/settings.py` | 공통 검사 기준과 기본 속도 |
| `common/geometry.py` | 좌표 변환과 자세 비교 |
| `common/checks.py` | 팀 환경, 제어기 상태, 관절각 검사 |

STEP 5도 공통 검사와 좌표 변환을 사용합니다. 공통 코드를 변경하면 두 패키지의 테스트를 함께 실행하세요.
