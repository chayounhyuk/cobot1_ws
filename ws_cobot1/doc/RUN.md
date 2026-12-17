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
| 그리퍼 Compute Box | `192.168.1.1`. 모든 단계가 Modbus 방식 (`/onrobot/sendCommand`, DO·WebLogic 안 씀) |
| 그리퍼 드라이버 | bringup 의 `OnRobotRGControllerServer`. bringup PC 에 `pip install --user --break-system-packages "pymodbus==3.9.2"` (3.10 이상 안 맞음) |
| 그리퍼 상태 서비스 | 붓(step1)·소스(step5) 는 `/dsr01/rg2/status` (std_srvs/Trigger, bringup PC 패치) 필요 |
| 펜던트 Tool / TCP | `Tool Weight` + `GripperDA_v1` (z 208.4) / `Skewer_Weight` + `Skewer` (z 337.5, 송곳 끝) / `Brush_Weight` + `Brush` |
| 펜던트 관절 범위 | J3 ±135° |

- Tool/TCP 는 수동 모드에서만 바뀌므로 각 단계 코드가 수동 → 설정 → 자동으로 바꾼다
- 전체 속도(펜던트 속도 슬라이더와 같은 값)는 제어기에 남으므로 각 단계가 시작할 때 다시 정한다
- 직접교시가 필요하면 수동 모드로 (실행하면 코드가 자동 모드로 다시 바꿈):
  `ros2 service call /dsr01/dsr_controller2/system/set_robot_mode dsr_msgs2/srv/SetRobotMode "{robot_mode: 0}"`

## 5. 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1     # 전체 시나리오 (가스 켜기 → … → 가스 끄기)
```

단계별 단독 실행과 설정은 각 패키지 README 를 본다.

| 단계 | 패키지 | 단독 실행 |
|---|---|---|
| 가스 켜기·끄기 | `step6_turn_gas_on_off` | `ros2 run step6_turn_gas_on_off gas_knob on\|off` |
| 붓 기름칠 | `step1_brush_oil` | `ros2 run step1_brush_oil brush_oil --execute` |
| 타코야끼 놓기 | `step2_place_on_griddle` | `ros2 run step2_place_on_griddle takoyaki_pick_and_place` |
| 송곳 집기 → 뒤집기 | `step3_flip_with_awl` | `ros2 run step3_flip_with_awl step3_run` |
| 포장 → 송곳 반납 | `step4_pack_to_box` | `ros2 run step4_pack_to_box pack_to_box` |
| 소스·가쓰오부시 | `step5_apply_sauce` | `ros2 run step5_apply_sauce sauce --run` |
| 전체 순서 | `takoyaki_scenario` | `ros2 launch takoyaki_scenario takoyaki.launch.py` |
