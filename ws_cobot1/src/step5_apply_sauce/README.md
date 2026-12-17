# Step 5 소스 도포와 가쓰오부시 도포

소스통과 가쓰오부시 통을 차례대로 처리하는 패키지다. 실물 실행과 가상 실행 파일이 함께 있다.
2026-12-16 고무 소스통으로 `no_grip_trial --run` 전체 1회를 실물에서 성공했다(당시 패키지 이름 `step5_integration`).

같은 날 이 성공 경로를 기준으로 정리했다.
- 옛 `step5_apply_sauce` 패키지를 백업 후 삭제하고 `step5_integration`을 `step5_apply_sauce`로 이름을 바꿨다.
  백업: `/home/haji/backups/step5_apply_sauce_before_replace_20261216.tar.gz`
- 실물(`no_grip_trial`)과 가상(`virtual_trial`) 어느 쪽에서도 쓰지 않는 함수, 설정값, 파일을 삭제했다.
- 옛 패키지의 실행 명령(`sauce_real`, `sauce_cycle`, `sauce_virtual`, `sauce_zigzag`)과 다른 시험 파일은 없다.
- 공용 코드인 `step3_flip_with_awl`, `robot_common`은 그대로 불러와 쓴다.
- 정리 후 오프라인 출력과 모의 실행의 DRL·그리퍼 명령은 정리 전과 같다. 실물 재실행은 아직 하지 않았다.

## 실행

```bash
teamreal                     # 실물 강의실 설정 (도메인 31)
cd ~/team_project/ws_cobot1
python3 -m step5_apply_sauce.manual_tests.no_grip_trial            # 오프라인: 경로만 출력
python3 -m step5_apply_sauce.manual_tests.no_grip_trial --check    # 조회: 상태와 경로만, 이동 없음
python3 -m step5_apply_sauce.manual_tests.no_grip_trial --run      # 실물 1회 실행
ros2 run step5_apply_sauce sauce --run --speed 50 --force 40       # 시작 전 전체 속도 50%·RG2 힘 40 N 으로 맞추고 실행 (시나리오 launch 용, 2026-12-16 cha)
```

- 시작 자세는 펜던트 movej로 J1~J6 = 0, 0, 90, 0, 90, 0(도)인 홈에 둔다.
  TCP가 홈에서 1 mm·1도 이내인데 관절각이 0.2도보다 다르면 시작 시 중단된다.
- TCP가 GripperDA_v1이 아니면 `--run --change-tcp`를 쓴다. 실물 TCP 변경 승인 후에만 사용한다.
- 그리퍼는 멈췄는지만 확인한다. 통이 빠지거나 그리퍼가 열리지 않아도 멈추지 않으므로 작업자가 지켜본다.
- 요청 실패나 시간 초과 시 자동으로 명령을 재전송하지 않는다. Ctrl+C 또는 통신 단절 후에도 로봇은 계속 움직일 수 있다.

## 가상 실행 (teamsodvir)

```bash
# 터미널 1
teamsodvir                   # 가상 M0609 에뮬레이터와 RViz (도메인 30)
# 터미널 2
teamsod
cd ~/team_project/ws_cobot1
python3 -m step5_apply_sauce.manual_tests.virtual_trial --full          # 가상 제어기로 경로만 검사
python3 -m step5_apply_sauce.manual_tests.virtual_trial --full --run    # 가상 로봇에서 1회 재생
```

- 실물과 같은 소스 경로 계산을 가상 M0609에서 재생하고 가쓰오부시 반납, 홈 복귀까지 잇는다.
- 실물 도메인(31)에서는 시작 전에 중단한다. 고무통 그리퍼 판정(NoGripHand)과 공정 연결(handoff)은 가상에서 재생하지 않는다.

## 빌드와 테스트

```bash
cd ~/team_project/ws_cobot1
colcon build --symlink-install --packages-select step5_apply_sauce
source install/local_setup.bash
cd src/step5_apply_sauce && python3 -m pytest -q test/
```

같은 작업공간에 `step3_flip_with_awl`, `robot_common`과 `ws_dsr`의 팀 URDF가 있어야 한다.

## 역할

`manual_tests/`에는 실행 파일만 둔다. 나머지는 실행 파일이 불러 쓰는 부품이다.

| 파일 | 설명 |
| --- | --- |
| manual_tests/no_grip_trial.py | 실물 실행 파일. NoGripHand 판정과 홈 복귀 뒤 재계산 생략으로 runner.main을 부른다 |
| manual_tests/virtual_trial.py | 가상 실행 파일. 소스 도포부터 가쓰오부시, 홈 복귀까지 가상 M0609에서 재생 |
| runner.py | 명령행 옵션(--check, --run, --change-tcp) 처리, ROS 노드 시작과 종료 |
| execution.py | 전체 순서 cycle(): 시작 조건 확인, 경로 계산, 소스 도포·반납, 공정 연결, 가쓰오부시 도포, 홈 확인 |
| grip_hands.py | RG2 판정 클래스. NoGripHand(정지 여부만, 실물 사용)와 InitialHand(폭·파지 감지까지, 비교·테스트용) |
| planning.py | 실물용 경로 생성 함수 재사용, 초기 계산과 도착 후 경로 재검사 |
| handoff.py | 그리퍼 개방과 정지 확인, 후퇴점 오차 판정과 조건부 재접근 |
| rg2_connection.py | RG2 제어·상태 서비스가 각각 하나씩 있는지 탐색 |
| katsuobushi/points.py, katsuobushi/motion.py | 가쓰오부시 통 접근점, 흔들기 표본, 반납 경로 계산 |
| katsuobushi/real.py | 실물 로봇 연결(Robot), 가쓰오부시 접근 계획과 DRL 생성, 그리퍼 대기 |
| katsuobushi/arrival.py | 도착·정지 확인과 실행 기록(logs/katsuobushi) |
| sauce/ | 소스통 경로, 설정값(config, real_config 등), RG2 명령과 상태 읽기 |
| virtual/ | 가상 재생 부품(경로 계산 step5_plan, 소스 재생 step5_virtual, 가쓰오부시 재생 katsuobushi_virtual) |

## 공정 연결 판단

1. 반납점에서 소스통을 놓고 그리퍼를 연다. 후퇴 명령의 실행과 정지를 확인한 다음 두 번 측정한다.
2. 교시 후퇴점의 위치 1 mm, 방향 1도, 관절각 차이의 크기 1도 이내면 재접근 없이 진행한다.
3. 후퇴가 덜 끝난 경우 교시 직선의 남은 구간을 계산한다. 통에서 멀어진 쪽의 오차에는 기존 접근 절차를 사용한다. 경로가 검증되면 한 번만 재접근한다.
4. 통 쪽에서 직선을 벗어났거나 그리퍼 개방, 측정 안정성, TCP, 팔 배치와 경로가 확인되지 않으면 다음 이동을 차단한다. 카메라가 없어 실제 통의 분리나 장애물 간격을 판정하지 못한다.
5. 새 실측값으로 가쓰오부시 경로를 재검사한다. 같은 개방 명령은 반복하지 않는다. 도포, 반납, 후퇴와 상승 후 홈 도착을 확인한다.

## 최적화 범위

역기구학은 한 사이클 동안 동일 TCP, 팔 배치, 기준 좌표계와 목표에 대해서만 재사용한다.
정기구학과 그리퍼, TCP, 도착 상태는 새로 확인한다. 가쓰오부시의 변경된 구간만 DRL을 다시 생성한다.
기존 소스 지그재그의 7개 직선과 가쓰오부시 흔들기의 관절 경유점은 각각 한 프로그램으로 보낸다.
도착 및 그리퍼 검사가 있는 구간은 분리한다. 실물 시간 단축과 충돌 여부는 현장 검증이 필요하다.
