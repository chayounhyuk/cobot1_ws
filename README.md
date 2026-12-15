# cobot1_ws - 타꼬야끼 자동화 (Doosan M0609 + OnRobot RG2)

협동로봇으로 타꼬야끼(아이클레이 모형)를 만드는 과정을 단계별 ROS 2 패키지로 개발하는 저장소입니다.

| 단계 | 패키지 | 내용 | 상태 |
|---|---|---|---|
| 2 | `step2_place_on_griddle` | 바닥 4x2 타꼬야끼 중 N 개를 그리퍼로 집어 열판(2x2 판 2개, 8칸)에 놓기 | 실물 8개 완료 |
| HMI | `hmi_bridge` + `frontend/` | 고객 키오스크 · 운영자 HMI(웹, PyQt) · 정지/HOME/조그 ROS 브리지 | 실물 기능 테스트 통과 |

## 디렉토리 구조

```
cobot1_ws/
├── docker/  backend/app/                       (예정)
├── frontend/                                    HMI 웹 (고객 키오스크 + 운영자) · React/Vite
│   ├── src/  server/  mock/                     화면 · 주문 API(SQLite) · 공정 데이터
│   ├── pyqt/                                    PyQt 운영자 HMI (tests/ 포함)
│   └── run-real-hmi.sh  run-hmi.sh              실물 / 모의 실행
├── docs/hmi/                                    HMI 개발계획 · 버튼 가이드 · 테스트 기록
├── ws_cobot1/                                   ROS 2 프로젝트 워크스페이스
│   ├── doc/RUN.md                               설치 · 빌드 · 실행 · 설정 정리
│   └── src/
│       ├── hmi_bridge/                          HMI ROS 브리지 (실행: real_stop_bridge)
│       │   ├── hmi_bridge/                      정지 · HOME · 조그 · 속도 · 상태 수신
│       │   ├── test/  launch/                   단위 테스트 · 가상 bringup
│       │   └── driver/                          PC 제어권 토픽 드라이버 패치 · 점검 스크립트
│       └── step2_place_on_griddle/
│           ├── step2_place_on_griddle/takoyaki_pick_and_place.py   메인 (실행: takoyaki_pick_and_place)
│           ├── step2_place_on_griddle/takoyaki_rviz_markers.py     RViz 에 pick/place 자리와 공 표시
│           ├── config/takoyaki_taught_poses.json                   직접교시 좌표 (pick 8 + place 8)
│           └── rviz/takoyaki_pick_and_place.rviz                   RViz 설정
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
HMI 실행은 RUN.md 6번 참고.
