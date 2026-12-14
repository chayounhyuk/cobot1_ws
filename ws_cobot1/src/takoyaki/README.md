# 꼬치 집기 · skewer_pick

Doosan M0609와 OnRobot RG2로 꼬치를 집는 ROS 2 Jazzy 패키지입니다. 이 패키지의 실행 항목은 `skewer_pick` 하나입니다. 두산 드라이버는 별도로 준비해야 합니다.

## 1. 로봇 없이 먼저 확인하기

처음 받는 PC에서는 빈 폴더에 다음과 같이 내려받습니다. 이후 명령의 기준 위치는 저장소 루트입니다.

```bash
git clone --single-branch --branch lim https://github.com/chayounhyuk/cobot1_ws.git cobot1-pick
cd cobot1-pick
```

아래 괄호 안의 명령은 패키지 폴더에서 실행되고, 끝나면 저장소 루트로 돌아옵니다. 미리보기에는 Python 3만 필요합니다. 테스트에는 pytest와 SciPy도 필요합니다.

```bash
(
  cd ws_cobot1/src/takoyaki || exit 1
  python3 -m takoyaki.skewer_pick --speed 1 --lift-mm 0
  python3 -m pytest -q test/test_pick.py test/test_pick_virtual.py
)
```

첫 줄에 `미리보기 (로봇 연결 없음)`이 표시되고 두산 로봇 언어(DRL) 코드가 출력됩니다. 테스트는 로봇에 연결하지 않습니다. 배포 전 점검에서는 18개가 통과했습니다.

## 2. ROS 2에서 빌드하기

새 Bash 터미널에서 저장소 루트로 이동합니다. 팀에서 별도로 설치한 `ws_dsr` 경로를 확인하세요. 드라이버 환경에 `dsr_common2`, `dsr_msgs2`, `onrobot_rg_msgs`가 필요합니다. 가상 시험에는 `m0609_rg2_bringup`과 에뮬레이터도 필요합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/team_project/ws_dsr/install/local_setup.bash
cd ws_cobot1
colcon build --packages-select takoyaki --symlink-install
source install/local_setup.bash
ros2 pkg prefix takoyaki
ros2 pkg executables takoyaki
ros2 run takoyaki skewer_pick --speed 1 --lift-mm 0
```

패키지 경로가 방금 빌드한 작업 공간을 가리키고 실행 목록에 `takoyaki skewer_pick`이 나타나야 합니다. 마지막 명령도 미리보기입니다. 다른 작업 공간이 표시되면 새 터미널에서 환경을 다시 불러오세요.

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
python3 -m takoyaki.pick.virtual --speed 1 --lift-mm 30
```

검사가 통과하고 빈 가상 장면을 확인한 후에만 아래 명령으로 한 번 움직입니다.

```bash
python3 -m takoyaki.pick.virtual --speed 1 --lift-mm 30 --run
```

홈 이동 → 그리퍼 열기 → XY 접근 → 방향 정렬 → 하강 → 닫기 → 30mm 상승 순서입니다. 가상 도착 확인만으로 실제 파지나 충돌 여유를 판단할 수 없습니다.

## 4. 옵션과 실물 실행 주의사항

| 옵션 | 동작 |
| --- | --- |
| `--speed` | 1, 1.5, 3, 4, 5 중 선택. 기본값은 5이며 구간별 제한이 있습니다. |
| `--lift-mm` | 0이면 닫고 종료합니다. 생략하면 홈과 같은 높이까지 올라갑니다. 현재 범위는 0~147.11mm입니다. |
| `--clearance-speed` | 실물에서 거치대를 최초 이탈할 때 10, 15, 20mm/s 중 선택합니다. 기본값은 15이며 20은 실기 미검증입니다. |
| `--timing` | 실물 실행과 함께 사용하면 센서 기록을 `~/pick_timings/`에 저장합니다. |

**실물 제어 옵션은 현장 담당자만 사용하세요.** `--tcp-only`는 이동 없이도 컨트롤러 설정을 바꿀 수 있습니다. `--execute GripperDA_v1`은 실제 로봇에 DRL을 전송하는 경로입니다. 두 옵션 모두 등록된 TCP를 선택하면서 운전 모드를 전환할 수 있습니다. TCP 설정은 작업자가 `GO`를 입력하기 전에 진행될 수 있습니다.

- 팀 네임스페이스는 `/dsr01/dsr_controller2`입니다. 연결 대상과 등록된 TCP, 교시점, 빈 그리퍼, 시작 자세와 전체 이동 경로를 현장에서 확인하세요. 다른 작업대에 교시값을 그대로 사용하지 마세요.
- 실물 실행 시 확인 문구에 `GO`를 입력하면 상태를 다시 검사한 뒤 전송합니다. 이미 꼬치를 잡았거나 경로가 다르면 전송하지 마세요.
- 전송 후에는 컨트롤러가 독립 실행됩니다. 터미널의 Ctrl+C나 조회 시간 초과로 로봇 정지를 판단하지 마세요. 상태 확인 전에 재전송하지 마세요.
- 완료 판정은 목표 XYZ에 대한 검사입니다. 실제 파지는 별도로 확인해야 합니다. 종료 시 그리퍼가 닫혀 있으며 자동 반납이나 홈 복귀는 없습니다.

## 5. 수정할 파일 찾기

| 패키지 내 경로 | 역할 |
| --- | --- |
| `takoyaki/skewer_pick.py` | 명령행 옵션과 전체 DRL 조립 |
| `takoyaki/pick/config.py` | J1~J6 홈 각도(도), Base 기준 TCP 좌표 XYZ(mm)와 방향 ABC(도), 속도 |
| `takoyaki/pick/drl.py` | 단계별 DRL 생성 |
| `takoyaki/pick/runner.py` | 실물 TCP와 상태 확인, 실행 요청과 결과 검사 |
| `takoyaki/pick/virtual.py` | 가상 로봇 전용 검사와 실행 |
| `takoyaki/pick/timing.py` | 센서 기록과 시간 분석 |
| `test/test_pick.py`, `test/test_pick_virtual.py` | 오프라인 자동 테스트 |
| `test/compare_pick_timing.py` | 기존 측정 CSV가 있는 PC에서 분석 결과 비교 |

수정 후에는 1단계 테스트를 먼저 실행하세요. 빌드 결과인 `build/`, `install/`, `log/`는 수정하거나 커밋하지 않습니다.
