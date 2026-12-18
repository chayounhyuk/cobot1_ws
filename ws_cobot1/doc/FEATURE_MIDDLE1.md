# feature/middle1 받아서 실행하기

2026-12-17 실물에서 전체 공정(가스 켜기 → 붓 → 놓기 → 뒤집기 → 포장 → 소스·가쓰오부시 → 가스 끄기)을 끝까지 성공한 코드입니다.
공 1개, 전체 속도 70%, 약 15분. 바뀐 곳은 `ws_cobot1/src` 와 이 문서뿐입니다 (`ws_dsr` 는 그대로).

> **동작 코드를 고치고 싶으면 먼저 차윤혁에게 물어봐 주세요.** 실물에서 확인한 상태로 고정해 둔 코드입니다.

## 1. 받기

```bash
cd ~/cobot1_ws
git status                      # 내가 고친 파일이 있으면 먼저 커밋하거나 git stash
git fetch origin
git switch feature/middle1
git pull
```

## 2. 빌드

`ws_dsr` 를 이미 빌드했다면 아래만 하면 됩니다. 처음이라면 [RUN.md](RUN.md) 1·2번을 먼저 하세요.

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash
cd ~/cobot1_ws/ws_cobot1
colcon build --symlink-install
```

`--symlink-install` 은 꼭 붙이세요. 없으면 포장 단계가 `pack_poses.json` 을 못 찾습니다.

## 3. 실행 전 확인

**PC**
- [ ] 새 터미널을 열고 `env | grep -E "ROS_|RMW_"` 로 팀 Discovery Server 설정 확인 (값은 [RUN.md](RUN.md) 3번). 로봇에 랜선이 연결된 PC와 같아야 합니다.
- [ ] 드라이버(bringup)는 **로봇에 랜선이 연결된 PC 한 대에서만** 켭니다.
- [ ] 로봇을 움직이는 PC도 **한 대만**. HMI PC의 주문 러너가 켜져 있으면 먼저 꺼 달라고 하세요. 동시에 켜면 명령이 겹칩니다.
- [ ] HMI PC에서 PyQt HMI와 정지 브리지가 켜져 있는지 확인 (이유는 5번).

**현장**
- [ ] 펜던트 자동 모드, 비상정지를 바로 누를 수 있는 위치
- [ ] 그리퍼가 비어 있음
- [ ] 가스 손잡이 꺼짐 위치
- [ ] 공은 시작 자리에, 판 T1 과 포장 상자 안은 비어 있음
- [ ] 붓·송곳은 거치대에, 소스통·가쓰오부시 통은 제자리에

## 4. 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash
source ~/cobot1_ws/ws_cobot1/install/setup.bash

ros2 service list | grep -E "rg2/status|get_robot_state"   # 두 개가 보여야 함 (로봇 안 움직임)

ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 speed:=50
```

마지막 줄을 넣으면 **확인 질문 없이 바로 로봇이 움직입니다.** 처음에는 `count:=1 speed:=50` 이하로 시작하세요.

| 옵션 | 뜻 |
|---|---|
| `count:=1` | 공 개수 (1~4) |
| `speed:=50` | 모든 단계의 전체 속도 % (1~100). 안 쓰면 예전처럼 단계마다 기본값 |

**멈출 때:** 급하면 펜던트 비상정지. 터미널의 `Ctrl+C` 는 로봇을 멈추지 않습니다.

## 5. 예전과 달라진 점

| 기능 | 내용 |
|---|---|
| STOP → START | HMI 에서 STOP 을 누르면 멈추고, START 를 누르면 이어서 진행. 가스·놓기 단계는 60초 넘게 멈추면 중단됨 |
| 잡기 실패 확인 | 붓·공·송곳을 못 잡거나 떨어뜨리면 그리퍼를 열고 HMI 팝업의 답(다시 잡기 / 공정 중단)을 기다림 |
| 속도 | `speed:=N` 하나로 전체 속도 설정. 이동만 하는 구간은 약 1.5배 빨라짐 |
| 붓 | 공 개수만큼만 기름칠. 반납할 때 1 cm 위에서 놓음 |
| 포장 | 동작 사이 1초 쉼, 힘 기록 횟수를 줄임 |

**잡기에 실패하면 시간 제한 없이 HMI 답을 기다립니다.** HMI PC의 HMI와 정지 브리지가 꺼져 있으면 계속 기다리기만 합니다.
소스통과 가쓰오부시 통은 잡기 확인을 하지 않으니 눈으로 봐 주세요.

키오스크 주문으로 실행하려면 `ws_cobot1/scripts/kitchen_order_runner.py` 를 씁니다 (2026-12-18 추가). 주문 1건마다 위의 `ros2 launch` 를 대신 켜고, 단계 진행을 HMI 로 보냅니다.

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash
source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 topic list | grep kitchen                                  # HMI PC 릴레이의 /kitchen/order 가 보여야 함
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py         # 연습: 주문이 오면 실행할 명령만 출력, 로봇 안 움직임
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py --run 50  # 실제 실행: 주문마다 count:=<알 수> speed:=50
```

- HMI PC 에서 `KITCHEN_PROGRESS=robot ./run-real-hmi.sh` 와 `scripts/kitchen_order_relay.py` 가 켜져 있어야 주문이 옵니다.
- 러너는 로봇을 움직이는 PC **한 대에서만** 켭니다. 러너를 켠 동안 `ros2 launch` 를 따로 치지 마세요.

## 5-1. 2026-12-18 추가 (차윤혁 PC 에서 주문 러너로 전체 성공. 단, "드라이버 요청 줄이기" 는 그 뒤 수정이라 실물 전)

| 기능 | 내용 |
|---|---|
| 통신 끊김 대응 | 팔을 움직이기 **전** 통신 문제로 실패하면 단계가 종료 코드 3 으로 끝나고, launch 가 `wait_driver` 로 드라이버가 정상(자동 모드·대기·실행 중 DRL 없음)이 될 때까지 최대 180초 기다렸다가 **그 단계를 다시** 실행 (단계마다 최대 3번). 움직이는 도중 실패는 예전처럼 멈춤 |
| 이어하기 | `ros2 launch takoyaki_scenario takoyaki.launch.py count:=2 from:=step4` 처럼 남은 단계만 (gas_on brush step2 step3 step4 sauce gas_off) |
| 드라이버 요청 줄이기 | 드라이버는 요청을 한 줄로 처리해 몰리면 밀림 → 도착·상태 확인 간격 늘림, DRL 끝난 직후 0.5초 쉼, 응답 없을 때 1초 쉬고 다시 물음. 처음 쓰는 서비스는 1초 쉬고 첫 요청, 읽기 전용 조회는 응답 없으면 최대 3번 |
| 소스 도포 | 지그재그 직선 7개 → **사인파** (X = 20·sin(6πt), Y = −70t) 경유점 49개를 `movesx` 한 줄로, 속도·가속도 100/100. 예전 꼭짓점을 그대로 지나고 멈춤 없음. 조이기는 진행 방향(70 mm) 기준, 경로 벗어남 허용 3 mm |
| 통 뒤집기 | 소스통·가쓰오부시 통 뒤집기·되돌리기 120 °/s (가쓰오부시 되돌리기 = 통 세우기 movel 의 회전 속도도 같게) |
| 소스 경로 검사 저장 | 기구학 답을 `step5_apply_sauce/config/kinematics_preflight_cache.json` 에 저장 (git 제외), 다음 주문부터 바로 시작. 실행마다 홈 정기구학 1번 대조, 다르면 버림 |

드라이버가 멈추는 원인을 확인하려면 bringup 을 로그로 남겨 두세요:
`ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609 2>&1 | tee ~/driver_$(date +%H%M).log`

## 6. 아직 남은 문제

**드라이버가 가끔 멈춥니다.** 포장이나 소스 단계에서 동작이 끝나는 순간 드라이버가 응답하지 않은 적이 있습니다. 고친 것이 아니므로 다시 생길 수 있습니다.

- 증상: 터미널에 `get_current_posx 응답 없음`, HMI 에 `제어권 미확인` 이 계속 표시됨
- 이때는 HMI 의 STOP/START 가 듣지 않을 수 있으니 **펜던트**를 쓰세요.
- 유력한 원인: 드라이버의 위치 조회(`get_current_posx`)가 로봇 응답을 시간 제한 없이 기다림. 응답이 왜 빠지는지는 아직 모릅니다.
- 복구: 멈춘 시각과 단계를 적고, 랜선이 연결된 PC 에서 드라이버를 다시 켭니다. 그리퍼가 통이나 도구를 잡고 있으면 손으로 받친 뒤 여세요.

**공을 놓을 때 제어기 경고 1903** 이 나옵니다. 부드럽게 내려놓는 기능(순응제어)이 거절된다는 뜻입니다. 공은 놓이지만 확인이 필요합니다.

**step3 시험 2개가 실패합니다.** `test_drl_force_descent`(속도 40 → 60)와 `test_wait_limit[pick]`(대기 120 → 600초)이 예전 값을 검사해서이고, 새 값은 일부러 바꾼 것입니다.

## 7. 원래 코드로 돌아가기

```bash
cd ~/cobot1_ws && git switch main
cd ws_cobot1 && source ~/cobot1_ws/ws_dsr/install/setup.bash && colcon build --symlink-install
```
