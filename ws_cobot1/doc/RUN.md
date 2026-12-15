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

**step2 는 DO/WebLogic 을 쓰지 않음 (Modbus 방식)**: 코드가 `/onrobot/sendCommand` 서비스로 폭을 보내고,
bringup 의 `OnRobotRGControllerServer` 가 Modbus TCP(`192.168.1.1:502`)로 Compute Box 에 전달합니다.
- bringup 을 띄우는 PC 에 pymodbus 필요: `pip install --user --break-system-packages "pymodbus==3.9.2"` (3.10 이상은 드라이버와 안 맞음)
- 쥐기 28 mm (`"280"`), 놓기 45 mm (`"450"`), 힘 2.5 N (시작할 때 `d` 16번 → 0 N, `i` 1번 → 2.5 N. 서비스로는 2.5 N 단위만 가능)
- step2 실행 중에는 DO1/DO2 로 그리퍼를 움직이는 다른 프로그램을 같이 돌리지 마세요.

- 직접교시가 필요하면 수동 모드로 (실행하면 코드가 자동 모드로 다시 바꿈):
  `ros2 service call /dsr01/dsr_controller2/system/set_robot_mode dsr_msgs2/srv/SetRobotMode "{robot_mode: 0}"`

## 5. step2 - 타꼬야끼 pick & place (`step2_place_on_griddle`)

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step2_place_on_griddle takoyaki_pick_and_place 30    # 숫자 = 전체 속도 %
```

로그: `RUN_MODE` → `교시 좌표 사용` → `tool / tcp` → `그리퍼 준비` → `전체 속도` → home → 수직 상승 → 개수 입력(1~8, q=종료)

동작 (pick i → place i)
- 모든 수평 이동은 이동 높이(좌표 중 최고 z + 60 mm)에서만, home 에서도 수직으로 올라갔다 내려옴
- 시작할 때 그리퍼를 45 mm 로 열고 힘을 2.5 N 으로 맞춤 (`/onrobot/sendCommand` 가 없으면 움직이기 전에 중단)
- Pick: 45 mm 로 벌린 채 공 80 mm 위에서 수직으로 천천히 내려가 28 mm / 2.5 N 으로 쥐고 수직으로 올라옴
- Place: 판 40 mm 위부터 순응제어로 천천히 내려가 놓기
- 이동 명령이 거부되면(도달 불가 등) 그 자리에서 중단

배치 (`config/takoyaki_taught_poses.json`, TCP `GripperDA_v1`)
- pick 0~3: 첫 줄 (x ≈ 566), pick 4~7: 두 번째 줄 (x ≈ 630, 첫 줄보다 오른쪽)
- 베이스에서 수평 거리 약 650 mm 를 넘으면 이동 높이에서 팔이 닿지 않음 (2026-12-14 확인)
- place 0~3 = 판 T1, place 4~7 = 판 T2

| 설정 (`takoyaki_pick_and_place.py` 위쪽) | 의미 |
|---|---|
| `RUN_MODE` | `"real"` (Modbus 그리퍼 서비스, 펜던트 Tool/TCP) / `"virtual"` (에뮬레이터) |
| `OP_SPEED` | 전체 속도 % (실행 인자로 덮어씀) |
| `PICK_APPROACH_DZ` / `PLACE_APPROACH_DZ` | 잡기 80 mm / 놓기 40 mm 위에서부터 수직으로 천천히 |
| `TRAVEL_DZ` | 이동 높이 = 좌표 중 최고 z + 이 값 (60 mm) |
| `USE_COMPLIANCE`, `COMPLIANCE_STX` | 놓을 때 순응제어 |
| `AUTO_FINGER_YAW` | 옆 칸 공을 피해 손목 자동 회전 (기본 False) |
| 좌표 파일 | `config/takoyaki_taught_poses.json` (다른 파일: `export TAKOYAKI_POSES=경로`) |
