# 실행 방법 / 설정 정리

## 1. 사전 설치 (PC 마다 한 번)

| 항목 | 내용 |
|---|---|
| OS / ROS | Ubuntu 24.04 + ROS 2 Jazzy |
| DDS | `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp` |
| apt | `sudo apt install libpoco-dev ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-hardware-interface ros-jazzy-ros2-control ros-jazzy-ros2-controllers` |
| 나머지 ROS 의존성 | `cd ~/cobot1_ws/ws_dsr && rosdep install -r --from-paths src --ignore-src --rosdistro jazzy -y` |
| (가상 모드) 에뮬레이터 | Docker 설치 → `sudo usermod -aG docker $USER` → 재로그인 → `cd ~/cobot1_ws/ws_dsr/src/doosan-robot2 && sudo ./install_emulator.sh` |
| (실물) UDP 포트 권한 | `echo 'net.ipv4.ip_unprivileged_port_start=0' \| sudo tee /etc/sysctl.d/99-ros2-doosan.conf && sudo sysctl --system` |

## 2. 빌드 (순서 중요: ws_dsr → ws_cobot1)

```bash
cd ~/cobot1_ws/ws_dsr && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
cd ~/cobot1_ws/ws_cobot1 && source ~/cobot1_ws/ws_dsr/install/setup.bash && colcon build --symlink-install
```

## 3. ROS 네트워크 설정

**bringup 터미널과 실행 터미널의 값이 같아야** 서로를 찾습니다. 설정을 바꾼 뒤에는 **새 터미널**을 쓰세요
(`source ~/.bashrc` 만으로는 이미 설정된 값이 지워지지 않음). 확인: `env | grep ROS_`

| 방식 | 설정 |
|---|---|
| 팀 Discovery Server (와이파이, 로봇은 팀원 PC 에 랜선) | `ROS_DOMAIN_ID=30`, `ROS_DISCOVERY_SERVER=172.24.3.240:11811`, `ROS_SUPER_CLIENT=TRUE`, `ROS_AUTOMATIC_DISCOVERY_RANGE` 는 LOCALHOST 아님 |
| 혼자 (내 PC 에 랜선) | 각자 다른 `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DISCOVERY_SERVER` / `ROS_SUPER_CLIENT` 없음 |

- bringup 은 **로봇에 랜선이 연결된 PC 한 대에서만** 실행 (컨트롤러 하나에 bringup 하나)
- 와이파이로 로봇을 움직일 때는 명령이 늦을 수 있으니 비상정지 버튼을 손에 들고

## 4. 실물 공통 설정

| 항목 | 값 |
|---|---|
| 로봇 컨트롤러 | `192.168.1.100` (PC 유선 `192.168.1.x`) |
| 그리퍼 Compute Box | `192.168.1.1` (웹 `http://192.168.1.1`, WebLogic 프로그램은 **RUN 상태**여야 DO 로 동작) |
| 로봇 DO | DO1 ON + DO2 OFF = 쥐기 (WebLogic #0), DO1 OFF + DO2 ON = 놓기 (WebLogic #1) |
| 펜던트 Tool / TCP | `Tool Weight` (1.4 kg) + `GripperDA_v1` (z 208.4 mm = 닫았을 때 손가락 중간, 손가락 끝 220 mm) |

**WebLogic 설정 (step2 타꼬야끼)**: #0 쥐기 Width **28 mm / 3 N**, #1 놓기 Width **45 mm**.
다른 단계에서 #0 을 바꿨다면 실행 전에 되돌리세요.

- 직접교시가 필요하면 수동 모드로 (실행하면 코드가 자동 모드로 다시 바꿈):
  `ros2 service call /dsr01/dsr_controller2/system/set_robot_mode dsr_msgs2/srv/SetRobotMode "{robot_mode: 0}"`

## 5. step2 - 타꼬야끼 pick & place (`step2_place_on_griddle`)

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step2_place_on_griddle takoyaki_pick_and_place 30    # 숫자 = 전체 속도 %
```

로그: `RUN_MODE` → `교시 좌표 사용` → `tool / tcp` → `전체 속도` → home → 수직 상승 → 개수 입력(1~8, q=종료)

동작 (pick i → place i)
- 모든 수평 이동은 이동 높이(좌표 중 최고 z + 60 mm)에서만, home 에서도 수직으로 올라갔다 내려옴
- Pick: 45 mm 로 벌린 채 공 80 mm 위에서 수직으로 천천히 내려가 28 mm / 3 N 으로 쥐고 수직으로 올라옴
- Place: 판 40 mm 위부터 순응제어로 천천히 내려가 놓기
- 이동 명령이 거부되면(도달 불가 등) 그 자리에서 중단

배치 (`config/takoyaki_taught_poses.json`, TCP `GripperDA_v1`)
- pick 0~3: 첫 줄 (x ≈ 566), pick 4~7: 두 번째 줄 (x ≈ 630, 첫 줄보다 오른쪽)
- 베이스에서 수평 거리 약 650 mm 를 넘으면 이동 높이에서 팔이 닿지 않음 (2026-12-14 확인)
- place 0~3 = 판 T1, place 4~7 = 판 T2

| 설정 (`takoyaki_pick_and_place.py` 위쪽) | 의미 |
|---|---|
| `RUN_MODE` | `"real"` (DO 그리퍼, 펜던트 Tool/TCP) / `"virtual"` (에뮬레이터) |
| `OP_SPEED` | 전체 속도 % (실행 인자로 덮어씀) |
| `PICK_APPROACH_DZ` / `PLACE_APPROACH_DZ` | 잡기 80 mm / 놓기 40 mm 위에서부터 수직으로 천천히 |
| `TRAVEL_DZ` | 이동 높이 = 좌표 중 최고 z + 이 값 (60 mm) |
| `USE_COMPLIANCE`, `COMPLIANCE_STX` | 놓을 때 순응제어 |
| `AUTO_FINGER_YAW` | 옆 칸 공을 피해 손목 자동 회전 (기본 False) |
| 좌표 파일 | `config/takoyaki_taught_poses.json` (다른 파일: `export TAKOYAKI_POSES=경로`) |

## 6. HMI - 운영자 화면 + ROS 브리지 (`hmi_bridge`, `frontend/`)

구성
- `ws_cobot1/src/hmi_bridge` : 로봇 정지 · HOME · 수동 조그 · 속도 · 상태 수신을 HTTP(127.0.0.1:8768)로 여는 ROS 2 브리지
- `frontend/` : 고객 키오스크 + 운영자 웹 (React/Vite, 주문 SQLite), `frontend/pyqt/` : PyQt 운영자 HMI
- 실행 데이터(주문 DB, 정지 감사 로그)는 `frontend/.data/` (git 제외)

추가 설치 (PC 마다 한 번)

| 항목 | 내용 |
|---|---|
| Node.js | 22.14 이상 → `cd ~/cobot1_ws/frontend && npm ci` |
| PyQt | `sudo apt install python3-pyqt5 python3-pyqt5.qtopengl python3-numpy` |

빌드: 2번의 ws_cobot1 빌드에 포함 (`--symlink-install` 필수, 브리지가 `frontend/pyqt` 모델을 찾음)

실행 (실물, 로봇 bringup 이 떠 있는 상태)
```bash
cd ~/cobot1_ws/frontend && ./run-real-hmi.sh    # 브리지(8768) → 웹 서버(5189) → PyQt 순서로 기동
```
- 웹: 고객 키오스크 `http://127.0.0.1:5189/kiosk`, 운영자 `http://127.0.0.1:5189/admin`
- 모의(로봇 없이): `cd ~/cobot1_ws/frontend && ./run-hmi.sh`
- 브리지만: `ros2 run hmi_bridge real_stop_bridge`

운영자 조작 (PyQt 장비·제어 탭)

| 버튼 | 동작 |
|---|---|
| EMERGENCY STOP | 로봇 MoveStop + RG2 정지, 어느 탭에서든 상단에 표시 |
| STOP / START | 이동 중 일시정지 / 멈춘 동작 이어서 진행 (MoveResume) |
| HOME | 관절 [0, 0, 90, 0, 90, 0]° 로 이동, 속도 50% 고정 (자동 모드) |
| 수동 + / − | 누르는 동안 조그, 떼면 정지 (수동 모드, 0.4 초 신호 끊김·15 초·관절 한계 3° 전 자동 정지) |
| 속도 슬라이더 | 자동: 운전 속도 / 수동: 조그 속도 |
| 수동 / 자동 | 운전 모드 전환 (초록 = 현재 모드, 5 초 안에 두 번 눌러 확인) |

테스트 (로봇 없이)
```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash
cd ~/cobot1_ws/ws_cobot1/src/hmi_bridge && python3 -m pytest -q test
cd ~/cobot1_ws/frontend/pyqt && QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s tests
cd ~/cobot1_ws/frontend && npm run build
```

PC 제어권 토픽: 브리지는 드라이버의 `~/pc_authority` 를 확인한 뒤에만 명령을 받음. 이 토픽을 내는 드라이버 패치와 빌드·점검 스크립트는 `hmi_bridge/driver/` 참고.
