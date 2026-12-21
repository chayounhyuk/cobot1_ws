# 설치 · 실행 · 문제 해결

아래 명령은 모두 저장소가 **`~/cobot1_ws`** 에 있다고 가정합니다.
GitHub에서 ZIP으로 받았다면 압축을 푼 `cobot1_ws-main` 폴더를 `~/cobot1_ws`로 옮기세요 (`mv ~/Downloads/cobot1_ws-main ~/cobot1_ws`).

## 1. 사전 설치 (PC 마다 한 번)

| 항목 | 내용 |
|---|---|
| OS / ROS | Ubuntu 24.04 + ROS 2 Jazzy ([공식 설치 문서](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), `ros-jazzy-desktop`) |
| 빌드·설치 도구 | `sudo apt install git curl python3-pip python3-colcon-common-extensions python3-rosdep` |
| DDS | `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp` |
| apt | `sudo apt install libpoco-dev ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-hardware-interface ros-jazzy-ros2-control ros-jazzy-ros2-controllers` |
| 나머지 ROS 의존성 | `cd ~/cobot1_ws/ws_dsr && rosdep install -r --from-paths src --ignore-src --rosdistro jazzy -y` (rosdep 을 처음 쓰는 PC 는 먼저 `sudo rosdep init && rosdep update`) |
| UDP 포트 권한 (bringup PC) | `echo 'net.ipv4.ip_unprivileged_port_start=0' \| sudo tee /etc/sysctl.d/99-ros2-doosan.conf && sudo sysctl --system` |
| 그리퍼 드라이버 (bringup PC) | `pip install --user --break-system-packages "pymodbus==3.9.2"` (3.10 이상은 드라이버와 맞지 않음) |
| Python 라이브러리 | `sudo apt install python3-numpy python3-scipy` (경로·회전 계산) |
| Node.js (HMI PC) | 22.14 이상. Ubuntu 24.04 apt 기본은 18이라 `curl -fsSL https://deb.nodesource.com/setup_22.x \| sudo -E bash - && sudo apt install -y nodejs` |

## 2. 빌드 (순서: ws_dsr → ws_cobot1)

```bash
cd ~/cobot1_ws/ws_dsr && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
cd ~/cobot1_ws/ws_cobot1 && source ~/cobot1_ws/ws_dsr/install/setup.bash && colcon build --symlink-install
```

`--symlink-install` 을 꼭 붙이세요. 없으면 포장 단계가 `config/pack_poses.json` 을 찾지 못합니다.
Python 파일만 고쳤다면 다시 빌드하지 않아도 됩니다. `setup.py`(실행 이름)를 바꿨다면 다시 빌드합니다.

## 3. ROS 네트워크

**bringup 터미널과 실행 터미널의 설정이 같아야** 서로를 찾습니다. 설정을 바꾼 뒤에는 **새 터미널**을 여세요.
확인: `env | grep -E "ROS_|RMW_"`

| 구성 | 설정 |
|---|---|
| Discovery Server (기본, 전체 공정) | `ROS_DOMAIN_ID=30` (또는 31), `ROS_DISCOVERY_SERVER=172.24.3.240:11811`, `ROS_SUPER_CLIENT=TRUE`, `ROS_AUTOMATIC_DISCOVERY_RANGE` 는 비우거나 SUBNET |
| PC 한 대 로컬 | `ROS_DOMAIN_ID=30`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DISCOVERY_SERVER` / `ROS_SUPER_CLIENT` 없음 |

- 붓·뒤집기·포장 단계는 시작할 때 위 두 구성 중 하나인지 검사하고, 아니면 로봇을 움직이지 않고 끝냅니다.
  소스 단계(step5)는 Discovery Server 구성에서만 실행합니다 (PC 한 대 로컬 구성이면 `sauce:=false`).
- **주문 연동은 Discovery Server 구성에서만 됩니다.** 주문 러너는 `sauce:=false` 없이 실행하므로, 로컬 구성에서는 주문이 소스 단계에서 실패합니다.
- **서버 주소는 코드에 고정되어 있습니다.** 검사하는 주소는 아래 두 파일의 `CLASSROOM_SERVER` 이고, 지금 값은 개발한 강의실 서버
  `172.24.3.240:11811` 입니다. `ROS_DISCOVERY_SERVER` 가 이 값과 글자까지 같지 않으면 단계가 시작하지 않습니다.
  다른 서버를 쓰면 두 값을 같이 바꾸세요 (`--symlink-install` 빌드라면 다시 빌드하지 않아도 됨).
  - `ws_cobot1/src/robot_common/robot_common/checks.py`
  - `ws_cobot1/src/step3_flip_with_awl/step3_flip_with_awl/common/checks.py`
- 강의실 서버가 없으면 한 PC 에서 직접 띄웁니다 (사용하는 동안 터미널을 닫지 않음).
  PC 한 대에서 주문 연동까지 하려면 서버를 그 PC 에 띄우고 주소를 `127.0.0.1:11811` 로 씁니다.

  ```bash
  source /opt/ros/jazzy/setup.bash
  fastdds discovery -i 0 -p 11811      # ROS_DISCOVERY_SERVER=<이 PC IP>:11811
  ```
- bringup 은 **로봇에 랜선이 연결된 PC 한 대에서만** 실행합니다 (컨트롤러 하나에 bringup 하나).
- 로봇을 움직이는 PC 도 **한 대만** 둡니다. 두 PC 에서 동시에 실행하면 명령이 겹칩니다.
- 무선으로 로봇을 움직일 때는 명령이 늦을 수 있으니 비상정지 버튼을 손에 두세요.

연결 확인 (로봇은 움직이지 않음):

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 service list | grep -E "rg2/status|get_robot_state"    # 두 개가 보여야 함
```

## 4. 로봇·그리퍼 설정

| 항목 | 값 |
|---|---|
| 로봇 컨트롤러 | `192.168.1.100`, 포트 12345 (bringup PC 유선 `192.168.1.x`) |
| 그리퍼 Compute Box | `192.168.1.1`. 모든 단계가 Modbus 방식 (`/onrobot/sendCommand`) |
| 그리퍼 상태 서비스 | `/dsr01/rg2/status` (std_srvs/Trigger). 붓·소스 단계와 잡기 확인에 필요 |
| 펜던트 Tool / TCP | `Tool Weight` + `GripperDA_v1` (Z 208.4 mm, 손가락 중간) / `Skewer_Weight` + `Skewer` (Z 337.5 mm, 송곳 끝) / `Brush_Weight` + `Brush` (0, −128, 208.4, −90, 90, 0, 붓 끝). Tool 무게는 각 도구를 쥔 상태에서 펜던트로 측정해 등록 |
| 펜던트 관절 범위 | J3 ±135° (경로 검사도 이 값을 씀) |

- **그리퍼 명령**: 숫자 문자열은 목표 폭(0.1 mm 단위, `"450"` = 45 mm). 힘은 명령에 넣을 수 없고 `"d"`(−2.5 N) / `"i"`(+2.5 N)로만
  바꿉니다. 그래서 각 단계는 시작할 때 `"d"` 16번(0 N) 뒤 `"i"` 를 필요한 만큼 보내 힘을 다시 맞춥니다.
- **Tool / TCP** 는 수동 모드에서만 바뀌므로, 코드가 수동 → 설정 → 자동 순서로 바꿉니다.
- **전체 속도**(펜던트 속도 슬라이더와 같은 값)는 제어기에 남아 다음 프로그램이 따라가므로 각 단계가 시작할 때 다시 정합니다.
- 직접교시가 필요하면 수동 모드로 바꿉니다 (실행하면 코드가 자동 모드로 되돌림):
  `ros2 service call /dsr01/dsr_controller2/system/set_robot_mode dsr_msgs2/srv/SetRobotMode "{robot_mode: 0}"`
- 수동 그리퍼 시험: `ros2 service call /onrobot/sendCommand onrobot_rg_msgs/srv/SetCommand "{command: '450'}"`

## 5. 실행

### 현장 준비

- [ ] 펜던트 자동 모드, 비상정지를 바로 누를 수 있는 위치
- [ ] 그리퍼가 비어 있음
- [ ] 가스 손잡이 꺼짐 위치
- [ ] 공은 바닥 첫 줄(pick 0~)에, 판 T1 과 포장 상자 안은 비어 있음
- [ ] 붓·송곳은 거치대에, 소스통·가쓰오부시 통은 제자리에

### 전체 공정

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 speed:=50
```

| 옵션 | 뜻 |
|---|---|
| `count:=N` | 공 개수 (1~4, 기본 4) |
| `speed:=N` | 모든 단계의 전체 속도 % (1~100). 비우면 단계마다 기본값 |
| `from:=<단계>` | 그 단계부터 이어서 (`gas_on brush step2 step3 step4 sauce gas_off`) |
| `gas_on:=false` 등 | 단계 빼기 (`gas_on`, `brush`, `sauce`, `gas_off`) |

자세한 내용은 [takoyaki_scenario/README.md](../src/takoyaki_scenario/README.md), 단계별 단독 실행은 각 패키지 README 를 보세요.

| 단계 | 패키지 | 단독 실행 |
|---|---|---|
| 가스 켜기·끄기 | `step6_turn_gas_on_off` | `ros2 run step6_turn_gas_on_off gas_knob on\|off` |
| 붓 기름칠 | `step1_brush_oil` | `ros2 run step1_brush_oil brush_oil --execute` |
| 공 놓기 | `step2_place_on_griddle` | `ros2 run step2_place_on_griddle takoyaki_pick_and_place` |
| 송곳 집기 → 뒤집기 | `step3_flip_with_awl` | `ros2 run step3_flip_with_awl step3_run` |
| 포장 → 송곳 반납 | `step4_pack_to_box` | `ros2 run step4_pack_to_box pack_to_box` |
| 소스·가쓰오부시 | `step5_apply_sauce` | `ros2 run step5_apply_sauce sauce --run` |

### 주문으로 실행 (키오스크 · HMI 연동)

주문 러너는 `/kitchen/order` 토픽으로 들어온 주문을 하나씩 받아 주문마다 위의 `ros2 launch` 를 실행하고,
단계별 시작 / 완료 / 실패를 `/kitchen/progress` 와 `/kitchen/step` 으로 보냅니다. 주문 웹·HMI 는 이 저장소의 `hmi/` 에 있고
([hmi/README.md](../../hmi/README.md)), 러너와는 ROS 토픽으로만 연결합니다. 주문 연동은 Discovery Server 구성(3번)에서만 됩니다.

```bash
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py           # 연습: 실행할 명령만 출력, 로봇 안 움직임
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py --run 50  # 실제: 주문마다 count:=<알 수> speed:=50
```

- 러너는 로봇을 움직이는 PC **한 대에서만** 켭니다. 러너를 켠 동안 `ros2 launch` 를 따로 실행하지 마세요.
- 러너는 주문마다 **가스 켜기부터** 시작합니다. 중간에 실패했다면 가스 손잡이를 꺼진 위치로 돌려 놓고 다시 주문하거나,
  `ros2 launch … from:=<단계>` 로 남은 단계만 실행하세요.

### HMI 연동 기능

| 기능 | 동작 |
|---|---|
| STOP / START | HMI 의 STOP 으로 로봇이 멈추면 각 단계는 목표에 도착할 때까지 기다리고, START 로 다시 움직이면 이어서 진행 (가스·놓기 단계는 60초 넘게 멈추면 중단) |
| 잡기 확인 | 붓·공·송곳을 닫은 직후와 옮기는 중에 RG2 "잡음" 신호를 확인. 못 잡았으면 그리퍼를 열고 `/kitchen/grip_alarm` 으로 알린 뒤 `/kitchen/grip_answer` 의 답(다시 잡기 / 공정 중단)을 기다림 (`robot_common/grip_guard.py`) |

잡기 실패 시에는 시간 제한 없이 답을 기다립니다.
소스통과 가쓰오부시 통(고무통)은 RG2 잡음 신호가 켜지지 않아 잡기 확인을 하지 않으니 눈으로 확인하세요.

**멈출 때:** 펜던트 정지 / 비상정지. 터미널의 `Ctrl+C` 는 로봇을 멈추지 않습니다.

## 6. 문제 해결

| 증상 | 원인 / 해결 |
|---|---|
| `The passed service type is invalid` | 터미널에서 `ws_dsr`·`ws_cobot1` 의 `setup.bash` 를 source 하지 않음 |
| `강의실은 도메인 30 또는 31과 ROS_DISCOVERY_SERVER=...가 필요합니다` | `ROS_DISCOVERY_SERVER` 가 코드의 `CLASSROOM_SERVER` 와 다름. 3번의 두 파일 값을 내 서버 주소로 바꾸기 |
| `ROS_DOMAIN_ID=30, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 인 터미널에서 실행하세요` | Discovery Server 없이 실행했는데 로컬 구성도 아님. 3번 표의 두 구성 중 하나로 맞추고 새 터미널 열기 |
| 소스 단계만 시작하지 않음 / 주문이 소스 단계에서 실패 | PC 한 대 로컬 구성. `sauce:=false` 로 실행하거나 Discovery Server 구성으로 바꾸기 |
| `cobot1_ws/ws_dsr/install/setup.bash: No such file` | 저장소가 `~/cobot1_ws` 가 아님 (ZIP 이면 `cobot1_ws-main`). 폴더를 옮기거나 `DSR_WORKSPACE=<경로>/ws_dsr` 지정 |
| 서비스 호출이 멈춤 / 아무 응답 없음 | bringup 터미널과 실행 터미널의 ROS 설정이 다름 (`env \| grep ROS_` 비교) |
| 첫 요청만 응답 없음 | Discovery Server 에서 서비스가 보인 직후 첫 응답이 사라질 수 있음. 코드는 처음 쓰는 서비스마다 1초 쉬고, 읽기 전용 조회는 최대 3번 다시 물음 |
| 단계가 종료 코드 3 으로 끝남 | 팔을 움직이기 전 통신 실패. launch 가 `wait_driver` 로 드라이버가 정상(자동 모드·대기·실행 중 DRL 없음)이 될 때까지 최대 180초 기다렸다가 그 단계를 다시 실행 (단계마다 최대 3번) |
| `NOT REACHABLE` / 이동 거부 | 팔이 닿지 않는 좌표. 각 단계는 거부되면 다음 명령으로 넘어가지 않고 그 자리에서 중단 |
| 그리퍼가 안 움직임 | bringup PC 의 `pymodbus` 버전(3.9.2), Compute Box 연결 확인 |
| 공을 놓을 때 제어기 경고 1903 | 순응제어 요청이 거절됨. 공은 놓이지만 놓인 상태를 확인 |

**드라이버가 응답하지 않는 경우** (드물게 DRL 이 끝나는 순간): 두산 드라이버는 서비스 요청을 한 줄로 처리하고 제어기 응답을
시간 제한 없이 기다려서, 요청 하나가 막히면 전체가 멈춥니다. 각 단계는 조회 간격을 두어 요청이 몰리지 않게 했습니다.
멈췄다면 HMI STOP 이 듣지 않을 수 있으니 펜던트를 쓰고, 멈춘 시각과 단계를 적은 뒤 bringup 을 다시 켭니다.
그리퍼가 도구를 잡고 있으면 손으로 받친 뒤 여세요. 원인을 보려면 bringup 을 로그로 남겨 둡니다:

```bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609 2>&1 | tee ~/driver_$(date +%H%M).log
```
