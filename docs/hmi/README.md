> **cobot1_ws 배치 (feature/hmi)** · 이 문서는 원래 Hmi_ws 기준으로 작성됐습니다. 팀 저장소에서는 아래처럼 나뉘어 있습니다.
>
> | Hmi_ws | cobot1_ws |
> |---|---|
> | `src/`, `server/`, `mock/`, `index.html`, `package.json`, Vite 설정, `run-hmi.sh`, `run-real-hmi.sh` | `frontend/` (명령은 `frontend/`에서 실행) |
> | `desktop/` (PyQt) | `frontend/pyqt/` (테스트: `frontend/pyqt/tests/`) |
> | `scripts/` (ROS 브리지, 테스트, 제어권 패치) | ROS 2 패키지 `ws_cobot1/src/hmi_bridge/` (`hmi_bridge/`, `test/`, `launch/`, `driver/`) |
> | `.data/` (DB, 정지 감사 로그, 제어권 overlay 빌드) | `frontend/.data/` (git 제외) |
> | `개발계획.md`, `presentation/` | `docs/hmi/` |
>
> 빌드·실행·테스트: [ws_cobot1/doc/RUN.md](../../ws_cobot1/doc/RUN.md) 6번

# ROBOT KITCHEN HMI

두산 M0609 기반 일식 자동화 조리 시스템의 고객용 키오스크와 관리자용 HMI입니다. 주문은 데모 DB에 저장하고, 장비 상태와 공정 결과는 시뮬레이터에서 생성합니다.

## 실행

SQLite로 주문과 이력을 저장하는 공유 데모는 Node.js 22.14 이상에서 실행합니다.

```bash
npm ci
npm run dev
```

고객 창에 `http://localhost:5173/kiosk`, 운영자 창에 `http://localhost:5173/admin`을 엽니다. 두 창이 같은 주문과 알람을 읽습니다. 데모 DB의 기본 경로는 `.data/robot-kitchen.sqlite`이고, `KITCHEN_DB_PATH`로 파일을 지정할 수 있습니다.

[robot-kitchen-demo.html](robot-kitchen-demo.html)을 Chrome으로 직접 열면 같은 화면을 설치 없이 볼 수 있습니다. 단일 파일 데모의 주문과 이력은 브라우저 저장소에 남습니다. 브라우저가 파일의 저장소 접근을 차단하면 메모리에 저장됩니다. 저장 방식은 운영자 **장비·제어** 화면에서 확인할 수 있습니다.

`npm run build`로 TypeScript 검사와 웹 빌드를 수행합니다. `npm run preview`로 웹 빌드와 SQLite 데모 API를 함께 실행할 수 있고, `npm run build:demo`는 단일 HTML 파일을 다시 만듭니다.

## 화면과 시연

REAL PyQt와 주문을 공유하려면 같은 PC에서 [5189 키오스크](http://127.0.0.1:5189/kiosk)를 사용합니다. 기본 실행 파일 기준으로 5189는 `.data/robot-kitchen-real-test.sqlite`, 5173은 `.data/robot-kitchen.sqlite`를 사용합니다. 독립 HTML은 별도 브라우저 저장소를 사용합니다. 키오스크 주문은 모의 조리 공정에만 반영됩니다.

| 경로 | 기능 |
| --- | --- |
| `/kiosk` | 오리지널 타코야키 수량 선택과 모의 주문 접수 |
| `/orders` | 주문번호 재조회 |
| `/orders/:id` | 주문번호, 예상 남은 시간, 단계별 상태, 진행률 및 픽업 안내 |
| `/admin` | 통합 관제, 주문 대기열, 로봇 상태, 간트차트, 위험 경고와 최근 이벤트 |
| `/admin/schedule` | 통합 관제로 이동 |
| `/admin/monitor` | M0609 3D 수동 조작, 실시간 끝점 좌표와 속도, 모의 통신·센서·안전 상태 |
| `/admin/history` | 주문별 공정·명령·센서 이력, 심각도와 분류 필터, 알람 발생·운영자 확인·해제 시각 |
| `/admin/settings` | 가상 오류와 통신 장애·복구, 충돌·속도 제한, 모의 비상정지 해제, 배속과 데모 초기화 |

1. 키오스크에서 타코야키를 주문하고, 발급된 번호로 새로고침 후 다시 조회합니다. 관리자 대기열에서 번호를 누르면 주문별 공정 이력이 열립니다.
2. 굽기 중 시스템 설정에서 **통신 끊기**를 누릅니다. 가상 로봇팔은 멈추고 굽기 타이머는 진행됩니다. 고객 화면에 지연이 표시되고 알람 확인과 장애 복구가 각각 기록됩니다.
3. 운영자 화면 상단의 **모의 비상정지**는 모든 가상 공정 시간을 멈춥니다. 시스템 설정에서 해제한 뒤 장비 제어의 모의 공정 **재개**를 누르면 진행됩니다.
4. 키오스크에서 타코야키 2개를 주문합니다. 간트차트에서 같은 주문의 1/2, 2/2 행을 비교하면 첫 번째 타코야키가 구워지는 동안 두 번째 조리를 준비하는 것을 볼 수 있습니다. 데모 초기화를 확인하면 해당 데모 저장소의 주문과 이력이 지워집니다.

교안 4–7쪽의 상태·제어·통신·센서·안전·로그 항목을 위 화면에 연결했습니다. 교안에서 협동1 범위에서 제외한 비전 기능에는 별도 화면을 두지 않았습니다.

## M0609 모의 수동 조작

**장비·제어 → 모의 수동 운전**에서 3D 로봇과 로봇 끝점 좌표를 실시간으로 확인합니다. X·Y·Z·RX·RY·RZ 중 한 축을 선택하고 **− / +**를 누르는 동안 이동합니다. 숫자 칸을 편집한 뒤 **목표로 이동**을 누르면 입력한 좌표로 움직입니다. 슬라이더는 이동 중에도 적용되며 바로 아래 그래프에 TCP 선속도와 각속도가 표시됩니다.

좌표 표시와 조그는 모두 베이스 기준입니다. XYZ는 mm, RX·RY·RZ는 고정축 XYZ 회전의 도(°)를 사용합니다. 실연동 시에는 이 회전값을 컨트롤러 설정의 회전 표현으로 변환해야 합니다. 이동은 역기구학과 관절 보간으로 시뮬레이션합니다. [두산 조그 매뉴얼](https://manual.doosanrobotics.com/ko/user-manual/3.7.1/1-m-h-series/jog) · [DRL posx 표현](https://manual.doosanrobotics.com/en/programming-manual/3.7.0/publish/posx-x-0-y-0-z-0-a-0-b-0-c-0)

M0609 시각 모델은 [두산 ROS 2 Jazzy 공식 저장소](https://github.com/DoosanRobotics/doosan-robot2/tree/8a17c43590f30ed21b229fa9beb0047e66def641/dsr_description2/mujoco_models/m0609)의 STL을 브라우저용 glTF로 변환했습니다. 관절 원점과 제한은 같은 커밋의 [M0609 URDF](https://github.com/DoosanRobotics/doosan-robot2/blob/8a17c43590f30ed21b229fa9beb0047e66def641/dsr_description2/urdf/m0609.white.urdf)를 사용했습니다. 그리퍼는 [OnRobot RG2 제품 자료](https://onrobot.com/en/products/rg2-finger-gripper)를 참고해 만든 단순 모형입니다. 모델 라이선스는 `src/assets/m0609/LICENSE`와 화면의 **3D 모델 출처**에서 확인할 수 있습니다.

## 구조와 후속 연동

### 실물 M0609 정지 시험

실기 드라이버가 구동 중인 ROS 2 환경에서 `dsr01`이 시험 대상 M0609인지 먼저 확인합니다. `move.py`를 실행하는 터미널과 같은 ROS 2 워크스페이스와 DDS 환경을 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/local_setup.bash
ros2 run hmi_bridge real_stop_bridge
```

`Hmi_ws`의 다른 터미널에서 실기 정지용 HMI를 실행합니다.

```bash
VITE_DOOSAN_REAL_STOP=1 KITCHEN_DB_PATH=.data/robot-kitchen-real-test.sqlite npm run dev
```

`http://127.0.0.1:5189/admin/monitor` 상단에 **실기 로봇 정지**가 표시됩니다. 브리지는 `dsr01/dsr_controller2`가 하나이고 `GetRobotSystem`이 실기라고 응답할 때만 `MoveStop`의 Quick Stop을 호출합니다. 서비스 성공 후 `CheckMotion`이 IDLE이고 `GetCurrentPosj`로 읽은 관절값이 안정적일 때 **ROS 응답 · 정지값 관측**을 표시합니다. ROS 응답 시각은 HMI에서 응답을 받은 시각입니다. 드라이버가 과거 값을 반환할 수 있어 실물의 연결이나 정지를 보증하지 않습니다. 브리지는 http://127.0.0.1:5189 와 http://localhost:5189 두 Origin의 JSON 요청만 허용합니다. 화면의 요청 번호 앞 8자리로 `.data/real-stop.jsonl`에서 수신, 전달 시도, 서비스 성공, 결과를 찾을 수 있습니다. 시간은 로그에서 UTC, 화면에서 브라우저 현지 시각입니다. 로그는 1 MiB 단위로 이전 2개까지 보관합니다. 브리지 도달 전 실패는 이 파일에 남지 않습니다. [두산 MoveStop](https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services/motion_services.html#movestop)

지정된 물리 비상정지 장치를 사용할 수 있는 상태에서 다른 이동 프로그램을 종료하고, 실기와 같은 ROS 2 환경의 별도 터미널에서 현재 관절값을 조회합니다. [두산 안전 정지 매뉴얼](https://manual.doosanrobotics.com/en/user-manual/3.7.1/1-m-h-series/safety-rated-stop-function)

```bash
ros2 run hmi_bridge stop_test_move
```

현장 담당자가 실물 연결과 운전 조건, 왕복 범위의 충돌 여부를 별도로 확인한 경우에만 실행합니다. 시험 스크립트는 현재 각도에서 J1을 + 방향(위에서 볼 때 반시계)으로 10° 이동한 뒤 시작 각도로 돌아오는 왕복을 3°/s로 한 번 요청합니다. `--joint`, `--delta-deg`(최대 ±10°, 음수는 반대 방향), `--velocity-deg-s`(최대 5°/s)로 바꿀 수 있습니다. 팔이 움직이는 동안 HMI의 **실기 로봇 정지**를 누릅니다. 가는 길에서 목표 전에 멈추면 복귀 이동을 보내지 않습니다. 터미널에는 계획, 각 구간의 최종 각도와 목표 도달 여부가 남습니다. [두산 MoveJoint](https://doosanrobotics.github.io/doosan-robotics-ros-manual/jazzy/services/motion_services.html#movejoint)

```bash
ros2 run hmi_bridge stop_test_move --execute
```

### 코드 구조

- `mock/demo.json`에 타코야키, 기본 소스, 가격과 단계별 모의 시간가 있습니다.
- `src/domain/simulation.ts`에서 주문과 조리 상태, 로봇팔 작업 배정, 위험 경고, 예상 일정을 계산합니다.
- `src/domain/controls.ts`에서 주문 중복 방지, 운전·안전 명령 및 모의 센서값을 처리합니다.
- `src/adapter.tsx`의 `KitchenAdapter`로 화면에서 상태와 조작을 연결합니다. 웹 데모는 서버의 SQLite 상태를 읽고, 단일 HTML 데모는 브라우저 저장소를 사용합니다.
- `server/demo-api.ts`는 Vite 로컬 데모 API와 SQLite 저장을 담당합니다. `orders`, `events`, `alarms`는 주문과 주문번호가 연결된 이력을 담고, `runtime`은 운전·시뮬레이션 상태를 담습니다. 주문은 저장이 완료된 후 번호를 반환하고 같은 요청 키를 재전송하면 기존 번호를 반환합니다.
- `src/pages/`에 고객과 관리자 화면이 있으며 `src/assets/kiosk-background.png`에 제공된 배경 원본이 있습니다.

향후 FastAPI와 WebSocket을 붙일 때는 서버가 보내는 장비·주문 이벤트를 `Snapshot`으로 변환하는 어댑터를 추가합니다. 현재 장비값은 모두 모의이며, 실제 ROS 2 Topic·Serial·비상정지 회로는 화면에 미연동 상태로 표시합니다.

### 실기 정지 경로의 지연과 한계 (2026-12-14)

- 수정한 dsr_controller2는 GetRobotSystem을 이동과 정지 서비스에서 분리된 ROS 2 콜백 그룹에서 처리한다. 드라이버를 다시 띄울 때 수정본이 로드된다. 브리지의 POST는 이 조회를 기다리지 않는다. 동일한 컨트롤러·발행자 식별자와 단일 정지 서비스가 유지되고 최근 10초 내 실기 확인이 있을 때만 정지를 요청한다. 2초 초과 시 조회 지연을 표시한다. 10초 이상 응답이 없으면 요청이 거부된다. 이 시간은 소프트웨어 설정이며 제동 시간과 무관하다.
- 브리지가 장치 연결 해제 이벤트를 받으면 실기 확인을 무효화한다. 복구 후 현장에서 연결을 확인하고 브리지를 다시 시작해야 한다. 요청은 자동 재전송하지 않는다. 시간 초과 시 이미 전달된 요청의 처리 여부는 미확정이다.
- 상단은 /dsr01/dynamic_joint_states의 joint_state_broadcaster에서 이름으로 정렬한 6축 각도다. 0.5초 이상 새 표본이 없으면 수신 대기로 전환한다. 시각은 브라우저 수신 시각이다. DDS 발행자 비교는 현재 환경의 GID 형식에 의존한다. 아래 3D와 TCP는 데모다.
- 정지값 관측 이후 같은 세션에서 기준 대비 한 축이라도 0.1° 초과 변화하면 경고와 motion_after_standstill 로그가 남는다. 나중에 의도한 이동도 포함한다. 외부 이동 발행자를 차단하지 않으며 감시는 브리지 재시작 시 종료된다.
- ROS 환경 로드 후 `cd ws_cobot1/src/hmi_bridge && python3 -m pytest -q test` 로 모의 회귀 검사를 실행한다. 이 검사는 실기 명령을 보내지 않는다.

## PyQt5 운영자 HMI

Ubuntu의 python3-pyqt5, curl, Node 22.14 이상과 프로젝트 npm 의존성(npm ci)을 사용한다. 기본 실행 명령은 프로젝트 루트의 `./run-hmi.sh`다. 모의 서버가 없으면 실행기가 5173 포트에 Vite를 띄우고 앱이 종료될 때 직접 시작한 서버도 종료한다. 별도 서버를 계속 실행하려면 먼저 npm run dev로 시작한다. 웹 고객 화면은 http://127.0.0.1:5173/kiosk 이며 서버를 공유해야 같은 주문이 표시된다. 기존 SQLite 모의 상태가 복원된다. 모의 비상정지 해제는 모의 설정 탭에서, 자동 전환은 장비·제어 탭에서 한다.

| 실행 | 주문 및 공정 | 장비 |
|---|---|---|
| `./run-hmi.sh` | 5173 모의 SQLite | 모의 TCP 입력, 누르는 동안 방향 조작, 홈, 모드, 속도 |
| `./run-hmi.sh virtual` | 기존 5187 서버 | 가상 ROS 2 상태, 가상 목표 이동, J1, 홈, 그립, 정지 |
| `./run-hmi.sh real` | 기존 5189 서버의 모의 주문 | 실기 6축·TCP·속도·힘·토크·운전 상태, 소프트웨어 정지 요청과 재이동 경고 |

가상·실기 모드는 해당 Vite 서버와 브리지를 먼저 실행한 환경에서 사용한다. 장비 탭은 드래그로 시점을 돌린다. Linux 데스크톱 OpenGL 호환 환경에서는 웹과 같은 M0609 GLB를 표시하고, 지원하지 않는 환경에서는 관절 골격도를 사용한다. 그리퍼는 이 모델에 포함하지 않았다. 실기 모드의 상단 버튼은 기존 Quick Stop 요청을 사용한다. 실제 안전 상태 해제, 외부 프로그램의 다음 동작 차단은 현장 제어 계층의 과제다.

| 교안 | 구현과 데이터 출처 |
|---|---|
| 4쪽 상태·제어 | 통합 관제, 주문별 진행률과 예상 잔여 시간, 스케줄, 모의 선속도·각속도, 자동·수동 전환과 공정 조작 |
| 5쪽 통신·센서 | HTTP 응답 지연 그래프 및 조회 실패율, 가상·실기 브리지 관절 수신, 모의 PLC·TCP·Serial 연결, 손실·힘·충돌·거리 |
| 6쪽 안전 | 상단 정지 버튼과 적색 우선 경고, 모의 충돌·속도 제한·통신 장애·로봇 오류 |
| 7쪽 로그 | 공유 SQLite 이벤트·오류·명령·센서와 운영자 확인, 수준·범위 필터. PyQt 실기 이벤트는 SQLite 최근 5,000건 중 250건 표시, 실기 정지 원본은 브리지 JSONL |

실기에서는 장비 · 제어 탭에서 TCP와 최근 오류를, 통신 · 센서 탭에서 공구 힘·모멘트와 토크를 본다. 상단에 컨트롤러 상태, 운전 모드, 속도 모드를 표시한다. 대기 중 실측값과 상태 코드 6 및 충돌 오류의 격리 시험 결과를 [ROS 2 인터페이스 목록](docs/M0609_INTERFACES.md)에 정리했다. HTTP 조회 실패율은 앱 요청 단위 지표다. ROS 패킷 손실률과 별도 거리 센서는 미연동이다.

### PyQt 실기 이력과 경고

- 화면 중앙에 Quick Stop 요청 결과와 컨트롤러 상태 5·6·9를 구분해서 표시한다. 창 닫기는 화면만 닫는다. 통신 단절 시 마지막 안전 정지·비상정지 표시는 현재 상태 미확인으로 구분한다. 재이동 감지는 외부 명령을 차단하지 않는다.
- [이력 모듈](desktop/stop_history.py)은 같은 프로젝트의 브리지 JSONL에서 현재 창의 최근 요청 32개에 해당하는 단계를 읽는다. 알람 · 이력의 robot 필터로 확인한다. 전체 요청 UUID는 .data/pyqt-events.sqlite의 events.request에 저장한다. 250 ms 단위로 일괄 기록하며 비정상 종료 시 미저장분이 있을 수 있다.
- 통신 · 센서의 현재 수신값 기록 버튼, 정지 요청 직후와 HTTP 결과 수신 시점에 화면의 마지막 조회값을 보관한다. 조회 지연으로 요청·응답 시점의 속도가 같을 수 있다. 제동 시간이나 실제 정지 확인 근거로 사용하지 않는다. 브리지의 관절 추적 원본은 .data/real-stop.jsonl에 있다.
- ROS 환경 로드 후 오프라인 회귀 검사는 `ws_cobot1/src/hmi_bridge` 에서 `python3 -m pytest -q test`, `frontend/pyqt` 에서 `python3 -m unittest discover -s tests` 로 실행한다. PyQt 검사는 네트워크 요청을 대체하고 임시 DB를 사용한다.

### PyQt 실기 정지 요청과 RG2

PyQt REAL 창의 **실기 로봇 정지**는 M0609 로봇팔과 RG2 그리퍼에 동시에 정지를 요청한다. 로봇팔은 기존 Doosan Quick Stop 경로를 사용한다. RG2는 OnRobot Modbus 드라이버의 `/onrobot/stop_motion` (`std_srvs/srv/Trigger`)을 사용한다. 양쪽 결과를 요청 번호 하나로 SQLite 이력과 브리지 JSONL에 남긴다. RG2 쓰기 응답은 Modbus 처리 결과다. 실물 정지 관측은 별도 검증 항목이다. 외부 프로그램의 후속 명령을 차단하는 기능은 범위에 포함되지 않았다.

RG2 서비스 구현은 `~/ws_cobot_pjt/ws_dsr/src/onrobot-ros2/onrobot_rg_control/`의 `OnRobotRGControllerServer.py`와 `onrobot_rg_communication/comModbusTcp.py`에 있다. 현재 symlink install은 소스 변경을 참조한다. 이미 실행 중인 드라이버는 기존 코드를 유지하므로 현장 정비 시 OnRobot 노드를 다시 띄워야 한다. 새 드라이버를 읽으면 장비 · 제어 탭에서 **RG2 정지 서비스 · 연결**을 확인할 수 있다. 웹 운영자 화면의 기존 정지 버튼은 로봇팔 경로를 사용한다.
