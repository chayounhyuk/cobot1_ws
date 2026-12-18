# ROBOT KITCHEN · HMI · 키오스크 · 주문 DB

두산 M0609 + OnRobot RG2 타코야키 조리 셀의 **운영자 HMI(PyQt5)**, **고객 키오스크 웹(React)**, **주문 DB(SQLite)** 입니다.
로봇 동작 코드(`ws_cobot1/`)와 두산 드라이버(`ws_dsr/`)는 로봇팀 담당이며 이 폴더는 그 코드를 바꾸지 않습니다.

- 이 폴더만으로 HMI PC 쪽 전체가 동작합니다. 로봇을 움직이는 공정 코드와 주문 러너는 `ws_cobot1/`(로봇팀)에 있습니다.
- 2026-12-18 실기(REAL)에서 키오스크 주문 → 로봇 전체 공정 → HMI·주문 화면 진행 표시까지 두 PC 구성으로 확인했습니다.

## 1. 시스템 구성

```
 ┌──────────────────────── HMI PC (로봇과 LAN 연결) ────────────────────────┐        ┌──── 로봇 PC ────┐
 │                                                                         │        │                 │
 │  고객 키오스크 / 주문 진행 (브라우저)                                    │        │ kitchen_order_  │
 │        │  http://127.0.0.1:5189                                          │        │ runner.py       │
 │        ▼                                                                 │  ROS 2 │                 │
 │  웹 서버 + 주문 DB  (Vite · server/demo-api.ts · SQLite)  ◀── 릴레이 ────┼────────┤                 │
 │        ▲                     /api/doosan-real-stop 프록시   kitchen_order│/kitchen│      │          │
 │        │                              │                     _relay.py    │ /order │      ▼          │
 │  PyQt 운영자 HMI (desktop/hmi.py) ──▶ 정지 브리지 :8768 ──┐              │/progress  ros2 launch   │
 │                                      (doosan-real-       │              │        │ takoyaki_       │
 │                                       stop-bridge.py)    ▼              │        │ scenario        │
 │                                   두산 드라이버 (dsr01) ── LAN ── M0609  │◀───────┤ (DSR 서비스)    │
 └─────────────────────────────────────────────────────────────────────────┘        └─────────────────┘
```

| 구성 | 실행 위치 | 역할 |
|---|---|---|
| 두산 드라이버 | HMI PC | 로봇과 LAN으로 직접 통신. **팀 전체에서 한 대만** 실행 |
| 정지 브리지 `scripts/doosan-real-stop-bridge.py` | HMI PC, `127.0.0.1:8768` | PyQt·웹 → ROS 2. 정지(MoveStop)·서보 OFF·HOME·속도·그리퍼 정지, 상태·센서 수집, 잡기 실패 팝업 중계 |
| 웹 서버 + 주문 DB `server/demo-api.ts` | HMI PC, `127.0.0.1:5189` | 키오스크·주문 진행 화면, 주문·이벤트·알람 SQLite 저장, 공정 일정 계산 |
| PyQt HMI `desktop/hmi.py` | HMI PC | 운영자 화면 (관제·간트·장비 제어·센서·알람·3D) |
| 주문 릴레이 `scripts/kitchen_order_relay.py` | HMI PC | 새 주문 → ROS `/kitchen/order`, 로봇 진행 보고 → 주문 DB |
| 주문 러너 `ws_cobot1/scripts/kitchen_order_runner.py` | 로봇 PC | 주문 1건마다 `ros2 launch takoyaki_scenario takoyaki.launch.py count:=<알> speed:=<속도>` 실행, 단계 시작·완료·실패 보고 |

주문 DB·웹 서버·브리지는 `127.0.0.1`에서만 열립니다. PC 간 통신은 ROS 2 토픽뿐입니다.

## 2. 폴더 구조

```
hmi/
├── run-real-driver.sh        두산 드라이버 점검·기동 (제어권 발행 빌드 사용)
├── run-real-hmi.sh           브리지 → 웹 서버 → PyQt 순서로 기동 (REAL)
├── run-hmi.sh                PyQt 실행. 인자 없으면 모의 모드(웹 서버 5173 함께 기동), real 은 run-real-hmi.sh 가 호출
├── desktop/                  PyQt5 운영자 HMI
│   ├── hmi.py                메인 창 (탭: 통합 관제 · 통신·센서 · 알람·이력 · 장비·제어)
│   ├── equipment_panel.py    장비·제어 탭 (HOME, STOP/RESTART, 속도, 모드, 그리퍼)
│   ├── mesh_view.py ...      3D 셀 표시 (M0609·RG2·작업대 소품)
│   ├── workcell.yaml         셀 배치 (판·상자·도구 위치, mm, 로봇 베이스 기준)
│   ├── tools.yaml            TCP 3종 (GripperDA_v1 · Brush · Skewer)과 단계별 사용 도구
│   └── hmi.qss               다크 네이비 테마
├── scripts/
│   ├── doosan-real-stop-bridge.py   정지 브리지 (HTTP 8768 ↔ ROS 2)
│   ├── equipment.py · robot_telemetry.py · rg2.py   장비 명령 · 상태/센서 수집 · RG2(Modbus) 상태
│   ├── grip_alarm.py         잡기 실패 팝업 중계 (/kitchen/grip_alarm ↔ /kitchen/grip_answer)
│   ├── step_watch.py         공정 단계 감시 → 주문 DB 보고
│   ├── kitchen_order_relay.py       주문 DB ↔ ROS 릴레이
│   ├── check-pc-authority.sh        제어권·브리지 상태 점검 (읽기 전용)
│   ├── build-authority-overlay.sh   제어권 발행 드라이버 빌드
│   └── doosan-pc-authority.patch    위 빌드에 적용하는 패치
├── server/                   주문 DB API (Vite 서버 플러그인)
├── src/                      React 웹 (키오스크 /kiosk, 주문 진행 /orders)
│   ├── styles.css            키오스크·주문 화면 스타일 (CSS 프레임워크 없이 직접 작성)
│   └── domain/simulation.ts  주문·공정 일정 계산 (단일 로봇팔 동작이 겹치지 않게 배치)
├── mock/
│   ├── demo.json             메뉴·가격·레시피 7단계와 단계별 예상 시간
│   └── robot-steps.json      로봇 단계 이름 → 화면 단계 이름 연결표
└── docs/
    └── M0609_INTERFACES.md   사용하는 두산 ROS 2 서비스·토픽 정리
```

## 3. 준비 (HMI PC, 처음 한 번)

| 항목 | 버전 · 설치 |
|---|---|
| OS · ROS | Ubuntu 24.04, ROS 2 Jazzy |
| 두산 드라이버 | 이 저장소 `ws_dsr` 빌드 (`ws_cobot1/doc/RUN.md` 1·2번) |
| Node.js | 22.14 이상 (주문 DB가 내장 `node:sqlite` 사용). Ubuntu 24.04 apt 기본은 18이라 `curl -fsSL https://deb.nodesource.com/setup_22.x \| sudo -E bash - && sudo apt install -y nodejs` |
| Python 패키지 | `sudo apt install python3-pyqt5 python3-numpy python3-yaml` |

```bash
cd ~/cobot1_ws/hmi
npm ci                                   # 웹 의존성
bash scripts/build-authority-overlay.sh  # 제어권 발행 드라이버 빌드 → .data/authority-overlay/
```

- 두산 워크스페이스가 `~/cobot1_ws/ws_dsr`가 아니면 모든 스크립트 앞에 `DSR_WORKSPACE=<경로>`를 붙입니다.
- **제어권 발행 빌드**: `dsr_hardware2`·`dsr_controller2` 두 패키지를 `.data/authority-overlay/`에 복사해 패치한 뒤 빌드합니다. 원본 `ws_dsr`는 건드리지 않습니다. 패치 내용은 두 가지입니다.
  1. `~/pc_authority` 토픽(Int8, 1 보유 · 0 상실 · −1 미확인) 발행. 원본 드라이버는 "이 PC가 제어권을 가졌는지"를 ROS로 알려 주지 않습니다.
  2. `system/get_robot_system` 서비스를 별도 콜백 그룹으로 분리. 로봇이 동기 이동 중일 때도 브리지가 상태를 읽고 정지를 판단할 수 있게 합니다.

  원본 드라이버로 띄워도 다른 기능은 동작하지만, HMI의 제어권은 "미확인"으로 표시되고 장비·제어 탭의 HOME·모드 전환·안전 복구 같은 조작이 잠깁니다.

ROS 네트워크는 팀 공통 설정을 사용합니다 (HMI PC와 로봇 PC가 같아야 함).

```bash
export ROS_DOMAIN_ID=30
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=<Discovery Server IP>:11811   # 팀 Discovery Server (우리 셀은 HMI PC)
export ROS_SUPER_CLIENT=TRUE
```

로봇 IP는 `192.168.1.100`(컨트롤러), RG2 제어 박스는 `192.168.1.1`(`RG2_HOST`로 변경)입니다.

## 4. 실행 순서

로봇 컨트롤러 전원, LAN, **비상정지 해제**, 펜던트 자동 모드를 먼저 확인합니다. 아래 명령은 각각 **새 터미널**에서 실행하고 사용하는 동안 닫지 않습니다.

### HMI PC

```bash
# 터미널 1 · 두산 드라이버 (팀에서 한 대만)
cd ~/cobot1_ws/hmi
./run-real-driver.sh            # 점검만. "제어권 빌드 선택 확인"이 나오면 OK
./run-real-driver.sh --start    # 기동. 로그에 "Connected RT control stream" 확인

# 터미널 2 · 브리지 + 웹 서버 + PyQt (드라이버가 뜬 뒤)
cd ~/cobot1_ws/hmi
KITCHEN_PROGRESS=robot ./run-real-hmi.sh

# 터미널 3 · 주문 릴레이
source /opt/ros/jazzy/setup.bash
cd ~/cobot1_ws/hmi && python3 scripts/kitchen_order_relay.py
```

| 화면 | 주소 |
|---|---|
| 고객 키오스크 | http://127.0.0.1:5189/kiosk |
| 주문 진행 | http://127.0.0.1:5189/orders |
| 운영자 HMI | PyQt 창 |

`KITCHEN_PROGRESS=robot`이면 주문 단계가 **로봇 보고**로만 진행됩니다. 빼면 `mock/demo.json`의 예상 시간으로 진행되므로 실기에서는 반드시 붙입니다.

### 로봇 PC

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash
cd ~/cobot1_ws/ws_cobot1 && colcon build --symlink-install && source install/setup.bash
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py          # 연습: 실행할 명령만 출력
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py --run 50 # 실제 실행, 전체 속도 50 %
```

로봇 PC에서는 드라이버를 켜지 않습니다. 러너는 한 대에서만 실행합니다.

### 정상 확인

```bash
cd ~/cobot1_ws/hmi && bash scripts/check-pc-authority.sh
```

`제어권 발행 빌드 확인` 2줄과 `pc_authority = 1`이 보이고, PyQt 상단에 **제어권 PC 보유**와 관절값이 표시되면 정상입니다.
키오스크에서 1알을 주문하면 릴레이 터미널에 `→ /kitchen/order 전송`, 러너 터미널에 실행 명령이 나옵니다.

### 종료

PyQt 창 닫기 → 터미널 2·3 `Ctrl+C` → 드라이버 `Ctrl+C`. 드라이버는 창 닫기나 `kill`이 아니라 반드시 `Ctrl+C`로 끕니다.

### 로봇 없이 화면 확인 (모의 모드)

ROS·드라이버·로봇 없이 키오스크와 PyQt 화면을 확인하거나 발표를 연습할 때 씁니다. 로봇에는 아무 명령도 보내지 않습니다.

```bash
cd ~/cobot1_ws/hmi
./run-hmi.sh        # 웹 서버(5173)를 띄운 뒤 PyQt 모의 모드 실행. 이 스크립트가 띄운 웹 서버는 PyQt 창을 닫으면 함께 종료
```

| 화면 | 주소 |
|---|---|
| 고객 키오스크 | http://127.0.0.1:5173/kiosk (버튼 문구 "모의 주문하기") |
| 주문 진행 | http://127.0.0.1:5173/orders |

- 주문 단계는 `mock/demo.json`의 예상 시간으로 진행됩니다.
- PyQt의 **모의 설정** 탭에서 모의 비상정지·충돌·속도 제한·통신 장애·시간 배속(1·2·4×)을 걸어 볼 수 있고, 장비·제어 탭에서 모의 조그·TCP 이동을 해 볼 수 있습니다.
- 주문 DB는 실기와 다른 `.data/robot-kitchen.sqlite`를 씁니다. **모의 주문과 이력 초기화** 버튼은 이 모의 DB만 지웁니다.

## 5. 화면

### 고객 키오스크 (웹, 1920×1080 기준)

- `/kiosk`: 타코야키 수량(1~4알) 선택 → 주문 접수 → 주문번호(`A-012` 형식) 발급
- `/orders`, `/orders/:id`: 주문번호 조회, 단계별 상태·진행률·예상 남은 시간, 픽업 안내

### PyQt 운영자 HMI (2360×1640, DPR 2 기준)

| 탭 | 내용 |
|---|---|
| 통합 관제 | 주문 대기열, 공정 간트차트, 로봇 상태·모드·제어권, 3D 셀(현재 도구·잡은 물체), 최근 이벤트 |
| 통신 · 센서 | 드라이버·브리지 연결, 관절값, TCP 좌표, 관절 토크·외력, RG2 폭·힘·잡음 상태 (실기 수신값이 없으면 "미확인") |
| 알람 · 이력 | 공정 알람·정지·명령 이력, 심각도별 표시, 운영자 확인 |
| 장비 · 제어 | **EMERGENCY STOP**(로봇 Quick Stop + 그리퍼 정지), STOP / RESTART, HOME, 속도, 수동·자동 모드, 안전 복구·서보 ON |
| 모의 설정 | 모의 모드에서만 보임. 모의 비상정지·충돌·속도 제한·장애·시간 배속, 모의 주문 초기화 |

- **STOP → START**: 공정 중 STOP을 누르면 로봇이 멈추고, START를 누르면 이어서 진행합니다 (가스·놓기 단계는 60초 넘게 멈추면 공정 쪽에서 중단).
- **잡기 실패 팝업**: 공정 코드가 붓·공·송곳을 놓치면 그리퍼를 열고 기다립니다. PyQt 팝업에서 **다시 잡기 / 공정 중단**을 고르면 로봇 PC로 전달됩니다. HMI가 꺼져 있으면 공정은 답을 계속 기다립니다.
- 협동로봇 HMI 교안 4~7쪽의 1(상태), 2(제어), 3(통신), 4(센서), 6(안전), 7(로그) 항목에 맞춰 구성했습니다.

## 6. 주문 DB

SQLite 파일 하나에 저장합니다. `run-real-hmi.sh` 기준 경로는 `hmi/.data/robot-kitchen-real-test.sqlite`(모의 모드는 `hmi/.data/robot-kitchen.sqlite`)이며 `KITCHEN_DB_PATH`로 바꿀 수 있습니다. `.data/`는 git에 올리지 않습니다.

| 테이블 | 내용 |
|---|---|
| `orders` | `id`(주문번호), `created_at`, `amount`(금액), `details`(JSON: 주문 내역·단계 상태) |
| `events` | 주문별 공정·명령·센서 이력 (`severity`, `scope`, `details`) |
| `alarms` | 알람 발생·운영자 확인·해제 시각 |
| `runtime` | 현재 공정 상태 스냅샷 1행 (서버 재시작 후 이어서 진행) |

API (`127.0.0.1:5189`만, 외부 미공개)

| 요청 | 내용 |
|---|---|
| `GET /api/kitchen` | 전체 스냅샷 (주문·단계·알람·이벤트) |
| `POST /api/kitchen` `{"action":"submit", "lines":[...], "requestKey":"..."}` | 주문 접수 (같은 `requestKey`는 한 번만) |
| `POST /api/kitchen` `{"action":"robot", "event":{"order","step","event","reason"}}` | 로봇 진행 보고 (`start`/`done`/`fail`) |
| `POST /api/kitchen` `{"action":"command", "command":{...}}` | 운영자 명령 (정지·재개·알람 확인 등) |
| `GET /api/kitchen/operator` | PyQt용 요약 |
| `/api/doosan-real-stop/*` | 브리지(8768) 프록시 |

## 7. ROS 2 인터페이스 (팀 공정 코드와의 약속)

| 이름 | 형식 | 방향 | 내용 |
|---|---|---|---|
| `/kitchen/order` | `std_msgs/String` JSON `{"id":"A-012","balls":3}` | 릴레이 → 러너 | 새 주문 (TRANSIENT_LOCAL, 주문당 1회) |
| `/kitchen/order_status` | `std_msgs/String` | 러너 → 릴레이 | `A-012 · 3알 · 접수 / 조리 시작 / 조리 완료 / 중단 · 이유` |
| `/kitchen/progress` | `std_msgs/String` JSON `{"order","step","event","reason"}` | 러너 → 릴레이 | 단계 시작·완료·실패 → 주문 DB |
| `/kitchen/step` | `std_msgs/String` | 러너 → 브리지 | 현재 단계 (3D 화면의 손에 든 도구) |
| `/kitchen/grip_alarm` | `std_msgs/String` JSON `{id, step, what, text}` | 공정 코드 → 브리지 | 잡기 실패 (대기 중 1초마다) |
| `/kitchen/grip_answer` | `std_srvs/Trigger` 서비스 | 브리지 ← 공정 코드 | 운영자 답 (`retry`/`abort`) 조회 |
| `/dsr01/dsr_controller2/pc_authority` | `std_msgs/Int8` | 드라이버 → 브리지 | 제어권 (1 보유, 0 상실, −1 미확인). 제어권 발행 빌드에서만 |

브리지가 쓰는 두산 서비스: `motion/move_stop`, `motion/check_motion`, `system/get_robot_system`, `system/get_robot_state`, `system/servo_off`, `aux_control/get_current_posj` 등 (`docs/M0609_INTERFACES.md`).

로봇 단계 이름과 화면 단계는 `mock/robot-steps.json`에서 연결합니다.

| 로봇 (`takoyaki.launch.py`) | 화면 |
|---|---|
| `gas_on` | 가스레인지 켜기 |
| `brush` | 기름 바르기 |
| `step2` | 타코야키 로딩 |
| `step3` | 타코야키 뒤집기 |
| `step4` | 플레이팅 |
| `sauce` | 소스 바르기 |
| `gas_off` | 가스레인지 끄기 |

레시피 단계나 예상 시간을 바꿀 때는 `mock/demo.json`과 `mock/robot-steps.json`을 함께 고칩니다.

## 8. 문제 해결

| 증상 | 할 일 |
|---|---|
| HMI 제어권 "미확인", 점검 결과 `별도 제어권 빌드 미적용` | 드라이버가 원본 빌드로 뜸 → 드라이버 `Ctrl+C` → `./run-real-driver.sh --start` → 브리지 재시작 |
| 빌드는 정상인데 상태·모드 "미확인" | 티치펜던트가 제어권을 가져감 → 펜던트 작업이 끝난 뒤 드라이버 재시작 → 브리지 재시작 |
| 비상정지 해제·리셋 후에도 "미확인" | 드라이버 상태 조회가 멈춘 상태 → 비상정지 해제 + 펜던트 리셋 → 드라이버 재시작 → 브리지 재시작. 비상정지가 눌린 채 기동하면 `INITIAL STATE CALL FAILURE` |
| 빨간 띠 "실기 연결 끊김" | LAN 확인 (`ping 192.168.1.100`) → 드라이버 재시작 → 브리지 재시작 |
| 드라이버 `process has died`, 펜던트 `1.3014 heartbeat` 오류 | 직전 드라이버를 `kill`로 끈 경우 → 펜던트 **확인 → 안전복구 → 서보 ON** → 30초 뒤 드라이버 기동 → 브리지 재시작 |
| `Address already in use` (8768) | 예전 브리지 실행 중 → `pgrep -af real-stop-bridge` 로 찾아 종료 후 `./run-real-hmi.sh` |
| 주문이 로봇 PC로 안 감 | 두 PC의 ROS 설정(3번) 비교, `ros2 topic list --no-daemon --spin-time 5 \| grep kitchen` |

**브리지 재시작** = 터미널 2 `Ctrl+C` → `KITCHEN_PROGRESS=robot ./run-real-hmi.sh`. 재시작하는 몇 초 동안은 HMI 비상정지를 쓸 수 없으니 펜던트 비상정지를 준비합니다.
터미널의 `Ctrl+C`는 로봇을 멈추지 않습니다. 급할 때는 **펜던트 비상정지**를 사용합니다.

## 9. 알려진 제약

- 실제 가열은 없습니다. 가스 손잡이는 로봇이 돌리는 모형이며 굽기 온도 센서는 없습니다.
- 드라이버가 가끔 위치 조회에 응답하지 않아 멈출 수 있습니다 (두산 라이브러리 쪽, 원인 미확인). 이때 HMI STOP/START가 듣지 않을 수 있으니 펜던트를 사용합니다. 로봇 PC 공정 코드는 팔을 움직이기 전의 통신 실패를 자동으로 다시 시도합니다.
- 소스통·가쓰오부시 통은 잡기 확인을 하지 않습니다.

## 10. 출처 · 라이선스

- M0609 3D 모델: [DoosanRobotics/doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2) `dsr_description2` STL을 glTF로 변환 (`src/assets/m0609/LICENSE`)
- RG2 모형: OnRobot RG2 제품 자료를 참고한 단순 모형 (`src/assets/rg2/LICENSE`)
