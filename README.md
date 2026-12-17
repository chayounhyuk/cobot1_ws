# cobot1_ws - 타꼬야끼 자동화 (Doosan M0609 + OnRobot RG2)

협동로봇으로 타꼬야끼(아이클레이 모형)를 만드는 과정을 단계별 ROS 2 패키지로 개발하는 저장소입니다.

| 순서 | 패키지 | 내용 | 작성 |
|---|---|---|---|
| 1 | `step6_turn_gas_on_off` | 가스 켜기 (손잡이를 쥐고 90° 돌리기) | 우리 |
| 2 | `step1_brush_oil` | 붓으로 판에 기름칠 | 팀원 |
| 3 | `step2_place_on_griddle` | 타코야끼를 그리퍼로 집어 판에 놓기 | 우리 |
| 4 | `step3_flip_with_awl` | 송곳을 집어 판 T1 의 타코야끼 뒤집기 | 우리 |
| 5 | `step4_pack_to_box` | 송곳으로 찍어 포장대로 옮기고 송곳 반납 | 우리 |
| 6 | `step5_apply_sauce` | 소스·가쓰오부시 뿌리기 | 팀원 |
| 7 | `step6_turn_gas_on_off` | 가스 끄기 | 우리 |
| - | `robot_common` | 팀 공용 기능 (연결·그리퍼·환경 검사·좌표 계산) | 팀원 |
| - | `takoyaki_scenario` | 위 1~7 을 순서대로 실행하는 launch | 우리 |

그리퍼(RG2)는 모든 단계가 Modbus 방식입니다 (`/onrobot/sendCommand` 서비스, bringup PC 에 `pymodbus==3.9.2`).

## 디렉토리 구조

```
cobot1_ws/
├── docker/  docs/  frontend/  backend/app/      (예정)
├── ws_cobot1/                                   ROS 2 프로젝트 워크스페이스
│   ├── doc/RUN.md                               설치 · 빌드 · 네트워크 · 실행 정리
│   └── src/                                     패키지마다 README.md (실행 방법·동작·설정)
│       ├── robot_common/                        팀 공용 기능
│       ├── step1_brush_oil/                     brush_oil/ (붓 공정), manual_tests/ (실행 파일)
│       ├── step2_place_on_griddle/              takoyaki_pick_and_place.py + config/ (교시 좌표)
│       ├── step3_flip_with_awl/                 pick/ (송곳 집기), roll/ (뒤집기), common/, tools/ (좌표·TCP 기록기), config/
│       ├── step4_pack_to_box/                   run.py (포장·반납), record_poses.py (좌표 기록기), config/
│       ├── step5_apply_sauce/                   sauce/ (소스), katsuobushi/ (가쓰오부시), virtual/ (가상 시험)
│       ├── step6_turn_gas_on_off/               gas_knob.py (켜기·끄기)
│       └── takoyaki_scenario/                   launch/takoyaki.launch.py (전체 순서)
└── ws_dsr/                                      로봇 실행 환경 (두산 드라이버 + RG2, 실행에 필요한 것만)
    └── src/  doosan-robot2/  onrobot-ros2/  rg2/m0609_rg2_bringup/
```

`ws_dsr` 를 포함하고 있어서 **이 저장소만 clone 해서 빌드하면** 됩니다. ROS 2 와 apt 패키지는 PC 마다 설치해야 합니다.

## 빠른 시작

```bash
git clone https://github.com/chayounhyuk/cobot1_ws.git ~/cobot1_ws

# 1) 로봇 실행 환경 빌드 (처음 한 번, 약 8분)
cd ~/cobot1_ws/ws_dsr && source /opt/ros/jazzy/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install

# 2) 프로젝트 빌드
cd ~/cobot1_ws/ws_cobot1 && source ~/cobot1_ws/ws_dsr/install/setup.bash
colcon build --symlink-install
```

```bash
# 터미널 1 - 로봇 bringup (랜선이 로봇에 연결된 PC 하나에서만)
source ~/cobot1_ws/ws_dsr/install/setup.bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609

# 터미널 2 - 전체 시나리오 (가스 켜기 → 붓 → 놓기 → 뒤집기 → 포장 → 소스 → 가스 끄기)
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1
```

설치, 네트워크 설정, 그리퍼 설정은 [ws_cobot1/doc/RUN.md](ws_cobot1/doc/RUN.md), 단계별 실행과 설정은 각 패키지 README 참고.
