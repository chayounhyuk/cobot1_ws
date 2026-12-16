# cobot1_ws - 타꼬야끼 자동화 (Doosan M0609 + OnRobot RG2)

협동로봇으로 타꼬야끼(아이클레이 모형)를 만드는 과정을 단계별 ROS 2 패키지로 개발하는 저장소입니다.

| 단계 | 패키지 | 내용 | 상태 |
|---|---|---|---|
| 2 | `step2_place_on_griddle` | 바닥 4x2 타꼬야끼 중 N 개를 그리퍼로 집어 열판(2x2 판 2개, 8칸)에 놓기 | 실물 8개 완료 |
| 3 | `step3_flip_with_awl` | 송곳을 집어 판 T1 의 타꼬야끼 4개 뒤집기 | 실물 4개 완료 |
| 6 | `step6_turn_gas_on_off` | 가스레인지 손잡이를 쥐고 90° 돌려 켜기 / 끄기 | 실물 완료 |

그리퍼(RG2)는 모든 단계가 Modbus 방식입니다 (`/onrobot/sendCommand` 서비스, bringup PC 에 `pymodbus==3.9.2`).

## 디렉토리 구조

```
cobot1_ws/
├── docker/  docs/  frontend/  backend/app/      (예정)
├── ws_cobot1/                                   ROS 2 프로젝트 워크스페이스
│   ├── doc/RUN.md                               설치 · 빌드 · 실행 · 설정 정리
│   ├── tools/                                   step3 좌표 · TCP 기록기 (로봇 이동 없음)
│   └── src/
│       ├── step2_place_on_griddle/
│       │   ├── step2_place_on_griddle/takoyaki_pick_and_place.py   메인 (실행: takoyaki_pick_and_place)
│       │   └── config/takoyaki_taught_poses.json                   직접교시 좌표 (pick 8 + place 8)
│       ├── step3_flip_with_awl/                 실행: step3_run, roll_flip (README.md 참고)
│       └── step6_turn_gas_on_off/               실행: gas_knob on|off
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

# 터미널 2 - 실행 (숫자 = 전체 속도 %)
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step2_place_on_griddle takoyaki_pick_and_place 30
```

설치, 네트워크 설정, 그리퍼(Compute Box) 설정, 동작과 설정값은 [ws_cobot1/doc/RUN.md](ws_cobot1/doc/RUN.md) 참고.
