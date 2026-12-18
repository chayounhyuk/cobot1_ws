# 협동로봇 타코야끼 자동 조리 (Doosan M0609 + OnRobot RG2)

협동로봇 한 대가 가스 켜기부터 기름칠, 반죽(공) 놓기, 뒤집기, 포장, 소스·가쓰오부시 뿌리기, 가스 끄기까지
타코야끼 조리 과정 전체를 이어서 수행하는 ROS 2 프로젝트입니다. 반죽은 지름 약 30 mm 의 아이클레이 모형을 사용했습니다.

<!-- 시연 영상 / GIF, 작업대 사진은 여기에 넣는다 -->

## 주요 기능

- **7단계 전체 공정 자동 실행**: launch 하나로 모든 단계를 순서대로 실행하고, 앞 단계가 성공해야 다음 단계를 시작합니다.
- **도구 4종 사용**: 그리퍼로 공을 직접 집고, 붓·송곳·소스통·가쓰오부시 통을 집어 쓰고 제자리에 돌려놓습니다.
- **힘 감시 동작**: 송곳 꽂기, 판 쪽으로 내리기, 거치대 반납은 힘 센서로 감시하다가 기준을 넘으면 그 자리에서 멈춥니다.
- **실행 전 경로 검사**: 제어기 역기구학으로 관절 한계, 특이점, 관절 급변, 송곳 끝 최저 높이를 미리 검사하고,
  검사 결과를 저장해 다음 실행부터 바로 시작합니다.
- **통신 끊김 복구**: 팔을 움직이기 전에 드라이버 응답이 끊기면 드라이버가 돌아올 때까지 기다렸다가 그 단계를 다시 실행합니다.
- **주문 연동**: 키오스크 주문(`/kitchen/order`)을 받아 주문마다 전체 공정을 실행하고 진행 상황을 HMI 로 보냅니다.

## 공정 순서

```mermaid
flowchart LR
    A[가스 켜기] --> B[붓 기름칠] --> C[공 놓기] --> D[송곳 뒤집기] --> E[포장·송곳 반납] --> F[소스·가쓰오부시] --> G[가스 끄기]
```

| 순서 | 단계 | 패키지 | 내용 |
|---|---|---|---|
| 1 | 가스 켜기 | [`step6_turn_gas_on_off`](ws_cobot1/src/step6_turn_gas_on_off) | 손잡이를 쥐고 툴 Z 로 +90° 돌림 |
| 2 | 붓 기름칠 | [`step1_brush_oil`](ws_cobot1/src/step1_brush_oil) | 붓을 집어 판 구멍마다 기름칠, 붓 반납 |
| 3 | 공 놓기 | [`step2_place_on_griddle`](ws_cobot1/src/step2_place_on_griddle) | 바닥의 공을 그리퍼로 집어 판 칸에 놓기 |
| 4 | 뒤집기 | [`step3_flip_with_awl`](ws_cobot1/src/step3_flip_with_awl) | 송곳을 집어 공을 찍고 180° 돌려 뒤집기 |
| 5 | 포장 | [`step4_pack_to_box`](ws_cobot1/src/step4_pack_to_box) | 송곳으로 공을 찍어 포장 상자로 옮기고 송곳 반납 |
| 6 | 소스·가쓰오부시 | [`step5_apply_sauce`](ws_cobot1/src/step5_apply_sauce) | 소스통을 뒤집어 사인파로 짜고, 가쓰오부시 통을 흔들어 뿌리기 |
| 7 | 가스 끄기 | [`step6_turn_gas_on_off`](ws_cobot1/src/step6_turn_gas_on_off) | 손잡이를 −90° 돌림 |
| - | 공용 기능 | [`robot_common`](ws_cobot1/src/robot_common) | 로봇 연결, 그리퍼, 환경·좌표 검사, 잡기 확인 |
| - | 전체 실행 | [`takoyaki_scenario`](ws_cobot1/src/takoyaki_scenario) | 1~7 을 순서대로 실행하는 launch, 재시도 |
| - | 주문 러너 | [`ws_cobot1/scripts/kitchen_order_runner.py`](ws_cobot1/scripts/kitchen_order_runner.py) | 주문마다 전체 launch 실행, 진행 상황 전송 |

패키지 이름의 step 번호는 개발 단계 번호이고 실행 순서와 다릅니다. 가스 단계(step6)는 처음과 마지막에 두 번 실행됩니다.

## 시스템 구성

| 구분 | 내용 |
|---|---|
| 로봇 | Doosan Robotics M0609 (컨트롤러 `192.168.1.100`) |
| 그리퍼 | OnRobot RG2 + Compute Box (`192.168.1.1`), Modbus TCP 로 폭·힘 제어 |
| 도구 | 송곳, 붓, 소스통, 가쓰오부시 통 (각 거치대·제자리에서 집어 씀) |
| 소프트웨어 | Ubuntu 24.04, ROS 2 Jazzy, `doosan-robot2` 드라이버, Python 3 |
| 로봇 프로그램 | 동작은 DRL(두산 로봇 언어)로 만들어 제어기에서 실행, PC 는 순서·검사·그리퍼를 맡음 |

```mermaid
flowchart LR
    subgraph PC["실행 PC (ws_cobot1)"]
        S[takoyaki_scenario<br/>launch] --> P[step 패키지들]
    end
    subgraph BR["bringup PC (ws_dsr)"]
        D[dsr_controller2<br/>두산 드라이버]
        G[OnRobotRGControllerServer<br/>그리퍼 드라이버]
    end
    P -- "ROS 2 서비스<br/>(DRL 실행·상태 조회)" --> D
    P -- "/onrobot/sendCommand" --> G
    D -- TCP/IP --> R[M0609 컨트롤러]
    G -- Modbus TCP --> C[RG2 Compute Box]
```

드라이버(bringup)는 로봇에 랜선이 연결된 PC 한 대에서만 실행합니다. 동작 코드는 같은 PC 에서 실행해도 되고,
ROS 2 네트워크(Discovery Server)로 연결된 다른 PC 에서 실행해도 됩니다.

## 저장소 구조

```
cobot1_ws/
├── ws_dsr/                    로봇 실행 환경 (두산 드라이버, RG2 드라이버, M0609+RG2 bringup)
│   └── src/  doosan-robot2/  onrobot-ros2/  rg2/m0609_rg2_bringup/
└── ws_cobot1/                 이 프로젝트의 ROS 2 워크스페이스
    ├── doc/RUN.md             설치 · 빌드 · 네트워크 · 실행 · 문제 해결
    ├── scripts/               주문 러너
    └── src/                   패키지마다 README.md (동작 · 실행 · 설정)
        ├── robot_common/
        ├── step1_brush_oil/
        ├── step2_place_on_griddle/
        ├── step3_flip_with_awl/
        ├── step4_pack_to_box/
        ├── step5_apply_sauce/
        ├── step6_turn_gas_on_off/
        └── takoyaki_scenario/
```

`ws_dsr` 를 함께 넣어 두어서 이 저장소만 받으면 빌드할 수 있습니다. ROS 2 와 apt 패키지는 PC 마다 설치해야 합니다.

## 빠른 시작

```bash
git clone https://github.com/chayounhyuk/cobot1_ws.git ~/cobot1_ws

# 1) 로봇 실행 환경 빌드 (처음 한 번)
cd ~/cobot1_ws/ws_dsr && source /opt/ros/jazzy/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install

# 2) 프로젝트 빌드
cd ~/cobot1_ws/ws_cobot1 && source ~/cobot1_ws/ws_dsr/install/setup.bash
colcon build --symlink-install
```

```bash
# 터미널 1 - 로봇 bringup (로봇에 랜선이 연결된 PC)
source ~/cobot1_ws/ws_dsr/install/setup.bash
ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609

# 터미널 2 - 전체 공정 (공 1개, 전체 속도 50%)
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 speed:=50
```

설치 조건, 네트워크, 펜던트 설정, 현장 준비, 문제 해결은 [ws_cobot1/doc/RUN.md](ws_cobot1/doc/RUN.md) 를 보세요.

## 안전

- 실행하면 확인 질문 없이 바로 로봇이 움직입니다. 처음에는 `count:=1 speed:=50` 이하로 시작하세요.
- 터미널의 `Ctrl+C` 는 로봇을 멈추지 않습니다. 멈출 때는 펜던트 정지 또는 비상정지 버튼을 쓰세요.
- 좌표는 이 작업대에서 직접교시한 값입니다. 작업대 배치가 다르면 각 패키지 README 의 좌표 기록 방법으로 다시 기록해야 합니다.

<!-- 팀원·역할, 프로젝트 기간, 과정명은 여기에 넣는다 -->
