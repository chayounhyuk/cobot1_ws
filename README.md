# 협동로봇 타코야끼 자동 조리 시스템 (ROBOT KITCHEN)
> **조 이름:** ROBOT KITCHEN
> **팀원:** [차윤혁, 임태준, 우민우, 전유한]

고객이 키오스크에서 타코야끼를 주문하면 협동로봇 한 대가 조리 전 과정을 이어서 수행하는 ROS 2 프로젝트입니다.
과정은 가스 켜기, 기름칠, 반죽(공) 놓기, 뒤집기, 포장, 소스·가쓰오부시 뿌리기, 가스 끄기 순서입니다.
운영자는 PyQt HMI에서 주문 대기열, 공정 진행, 로봇 상태를 보고 비상정지·HOME·그리퍼 같은 장비 조작을 합니다.
반죽은 지름 약 30 mm의 아이클레이 모형을 사용했습니다.

<!-- 시연 영상 / GIF, 작업대 사진은 여기에 넣는다 -->

### 주요 기능
- **주문 → 조리 자동 연동**: 키오스크 주문이 주문 DB에 저장되고, 릴레이와 러너를 거쳐 주문마다 전체 공정을 실행합니다. 로봇이 보고한 진행 상황은 키오스크와 HMI에 표시됩니다.
- **7단계 전체 공정**: launch 하나로 모든 단계를 순서대로 실행합니다. 앞 단계가 성공해야 다음 단계를 시작합니다.
- **도구 4종 사용**: 그리퍼로 공을 직접 집습니다. 붓, 송곳, 소스통, 가쓰오부시 통은 거치대에서 집어 쓰고 제자리에 돌려놓습니다.
- **힘 감시 동작**: 송곳 꽂기, 판 쪽으로 내리기, 거치대 반납은 힘 센서로 감시하다가 기준을 넘으면 그 자리에서 멈춥니다.
- **실행 전 경로 검사**: 제어기 역기구학으로 관절 한계, 특이점, 관절 급변, 송곳 끝 최저 높이를 미리 검사합니다.
- **잡기 확인**: 그리퍼 상태(`/dsr01/rg2/status`)로 도구를 제대로 잡았는지 확인합니다. 놓쳤으면 HMI 팝업으로 작업자에게 알립니다.
- **운영자 HMI**: 통합 관제, 간트차트, 장비 제어(HOME·조그·그리퍼·속도), 센서, 알람, 3D 작업셀 화면을 제공합니다.
- **비상정지**: HMI 비상정지 버튼은 로봇 정지 → 서보 OFF와 그리퍼 정지를 함께 보냅니다.

---

## 1. 🎨 시스템 설계 및 플로우 차트
프로젝트의 전체적인 구조와 소프트웨어 흐름도입니다.

### 1-1. 시스템 설계도 (System Architecture)
<img src="./images/system_design.png" width="100%">

* *설명: 고객 화면, 주문 DB, 운영자 HMI, 두산·그리퍼 드라이버는 로봇과 LAN으로 연결된 HMI PC에서 실행합니다.
  로봇 동작 코드와 주문 러너는 ROS 2 네트워크로 연결된 로봇 PC에서 실행하며, 한 PC에서 모두 실행해도 됩니다.
  주문 DB, 웹 서버, 정지 브리지는 `127.0.0.1`에서만 열리고, PC 사이 통신은 ROS 2 토픽·서비스만 사용합니다.*

| 구성 | 위치 | 역할 |
|---|---|---|
| 두산 드라이버 (`ws_dsr`) | HMI PC | 로봇과 LAN으로 직접 통신. 제어권 발행 빌드(`hmi/.data/authority-overlay`)로 실행. **전체 PC 중 한 대만** 실행 |
| RG2 그리퍼 드라이버 (`ws_dsr`) | HMI PC | Modbus TCP로 그리퍼 폭·힘 제어, 그리퍼 상태 서비스 제공 |
| 정지 브리지 `hmi/scripts/doosan-real-stop-bridge.py` | HMI PC | HMI·웹 → ROS 2. 정지·서보 OFF·HOME·속도·그리퍼 정지, 상태·센서 수집 |
| 웹 서버 + 주문 DB `hmi/server/` | HMI PC | 키오스크·주문 진행 화면, 주문·이벤트·알람 저장, 공정 일정 계산 |
| 운영자 HMI `hmi/desktop/hmi.py` | HMI PC | 관제·간트·장비 제어·센서·알람·3D 화면 |
| 주문 릴레이 `hmi/scripts/kitchen_order_relay.py` | HMI PC | 새 주문 → ROS `/kitchen/order`, 로봇 진행 보고 → 주문 DB |
| 주문 러너 `ws_cobot1/scripts/kitchen_order_runner.py` | 로봇 PC | 주문 1건마다 전체 공정 launch 실행, 단계 시작·완료·실패 보고 |
| 공정 패키지 `ws_cobot1/src/` | 로봇 PC | 단계별 로봇 동작. 동작은 DRL(두산 로봇 언어)로 만들어 제어기에서 실행 |

### 1-2. 플로우 차트 (Flow Chart)
<img src="./images/flow_chart.png" width="700">

* *설명: 주문 한 건이 키오스크에서 로봇 공정까지 가는 흐름입니다. 각 단계는 앞 단계가 성공해야 시작하고,
  실패하면 그 자리에서 멈춘 뒤 HMI에 알람을 띄웁니다. 진행 상황은 로봇 보고 기준(`KITCHEN_PROGRESS=robot`)으로 화면에 표시됩니다.*

| 순서 | 단계 | 패키지 | 내용 |
|---|---|---|---|
| 1 | 가스 켜기 | [`step6_turn_gas_on_off`](ws_cobot1/src/step6_turn_gas_on_off) | 손잡이를 쥐고 툴 Z로 +90° 돌림 |
| 2 | 붓 기름칠 | [`step1_brush_oil`](ws_cobot1/src/step1_brush_oil) | 붓을 집어 판 구멍마다 기름칠, 붓 반납 |
| 3 | 공 놓기 | [`step2_place_on_griddle`](ws_cobot1/src/step2_place_on_griddle) | 바닥의 공을 그리퍼로 집어 판 칸에 놓기 |
| 4 | 뒤집기 | [`step3_flip_with_awl`](ws_cobot1/src/step3_flip_with_awl) | 송곳을 집어 공을 찍고 180° 돌려 뒤집기 |
| 5 | 포장 | [`step4_pack_to_box`](ws_cobot1/src/step4_pack_to_box) | 송곳으로 공을 찍어 포장 상자로 옮기고 송곳 반납 |
| 6 | 소스·가쓰오부시 | [`step5_apply_sauce`](ws_cobot1/src/step5_apply_sauce) | 소스통을 뒤집어 사인파로 짜고, 가쓰오부시 통을 흔들어 뿌리기 |
| 7 | 가스 끄기 | [`step6_turn_gas_on_off`](ws_cobot1/src/step6_turn_gas_on_off) | 손잡이를 −90° 돌림 |
| - | 공용 기능 | [`robot_common`](ws_cobot1/src/robot_common) | 로봇 연결, 그리퍼, 환경·좌표 검사, 잡기 확인 |
| - | 전체 실행 | [`takoyaki_scenario`](ws_cobot1/src/takoyaki_scenario) | 1~7을 순서대로 실행하는 launch, 통신 끊김 시 재시도 |

패키지 이름의 step 번호는 개발 순서이고 실행 순서와 다릅니다. 가스 단계(step6)는 처음과 마지막에 두 번 실행됩니다.

---

## 2. 🖥️ 운영체제 환경 (OS Environment)
이 프로젝트는 다음 환경에서 개발하였습니다.

* **OS:** Ubuntu 24.04 LTS
* **ROS Version:** ROS 2 Jazzy (DDS: `rmw_fastrtps_cpp`)
* **Language:** Python 3.12 (로봇 공정·HMI·브리지), TypeScript / React (키오스크·주문 DB 서버), DRL (두산 로봇 언어)
* **Runtime:** Node.js 22.14 이상 (주문 DB가 내장 `node:sqlite` 사용. Ubuntu 24.04 `apt` 기본 Node는 18이라 따로 설치, 5번 Step 0)
* **IDE:** Visual Studio Code

---

## 3. 🛠️ 사용 장비 목록 (Hardware List)
프로젝트에 사용된 주요 하드웨어 장비입니다.

| 장비명 (Model) | 수량 | 비고 |
|:---:|:---:|:---|
| Doosan Robotics M0609 | 1 | 6축 협동로봇. 컨트롤러 `192.168.1.100`, 포트 12345 |
| OnRobot RG2 그리퍼 | 1 | 폭 0~110 mm, 힘 조절 가능 |
| OnRobot Compute Box | 1 | 그리퍼 제어 박스 `192.168.1.1`, Modbus TCP |
| 티치 펜던트 | 1 | 자동 모드, Tool·TCP 등록 (등록할 이름과 값은 5번 Step 1) |
| HMI PC (노트북) | 1 | 로봇과 유선 LAN `192.168.1.x`. 드라이버·HMI·키오스크 실행 |
| 로봇 PC | 0~1 | 공정 코드·주문 러너 실행. HMI PC 한 대로 대신할 수 있음 |
| 타코야끼 판 + 가스레인지 | 1 | 판 칸 T1-0~T1-3, 가스 손잡이를 로봇이 돌림 |
| 도구 | 각 1 | 송곳, 붓, 소스통, 가쓰오부시 통 (각 거치대·제자리) |
| 포장 상자 | 1 | 완성된 공을 담는 상자 |
| 반죽(공) 모형 | 1~4 | 지름 약 30 mm 아이클레이 |

---

## 4. 📦 의존성 (Dependencies)
프로젝트 실행에 필요한 라이브러리입니다. ROS 2와 apt 패키지는 PC마다 설치해야 합니다.

**ROS 2 (apt)**
* ROS 2 Jazzy 본체 `ros-jazzy-desktop`: [공식 설치 문서](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)를 따라 먼저 설치
* 빌드·설치 도구: `git`, `curl`, `python3-pip`, `python3-colcon-common-extensions`, `python3-rosdep`
* `libpoco-dev`, `ros-jazzy-xacro`, `ros-jazzy-joint-state-publisher-gui`
* `ros-jazzy-hardware-interface`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`
* 나머지는 `rosdep install`로 설치 (아래 5번 Step 0)

**Python (`requirements.txt`)**
```text
# 경로·회전 계산
numpy
scipy

# RG2 그리퍼 드라이버 (3.10 이상은 드라이버와 맞지 않음)
pymodbus==3.9.2

# 운영자 HMI
PyQt5
PyYAML
```
* 5번 Step 0의 명령으로 모두 설치됩니다. 한 번에 설치하려면 아래 apt 패키지를 먼저 설치하고, 위 내용을 `requirements.txt`로 저장한 뒤 `pip install --user --break-system-packages -r requirements.txt`
* `numpy`, `scipy`: 경로·회전 계산 (`sudo apt install python3-numpy python3-scipy`)
* `pymodbus==3.9.2`: 그리퍼 드라이버 (3.10 이상은 드라이버와 맞지 않음)
* `PyQt5`, `PyYAML`: 운영자 HMI (`sudo apt install python3-pyqt5 python3-yaml`)

**Node.js (`hmi/package.json`, `npm ci`로 설치)**
* `react` 18, `react-dom`, `react-router-dom` 6: 키오스크·주문 진행 화면
* `three`: 3D 표시
* `vite` 6, `typescript` 5.7: 웹 서버·빌드

**포함된 소스 (`ws_dsr/`, 이 저장소만 받으면 빌드 가능)**
* `doosan-robot2`: 두산 ROS 2 드라이버 (`dsr_controller2`, `dsr_hardware2`, `dsr_msgs2` 등)
* `onrobot-ros2`: RG2 그리퍼 드라이버. 그리퍼 상태 서비스 `/dsr01/rg2/status` 추가
* `rg2/m0609_rg2_bringup`: M0609 + RG2 bringup launch

---

## 5. ▶️ 실행 순서 (Usage Guide)
프로젝트를 실행하기 위한 순서입니다. 아래 명령은 모두 저장소가 **`~/cobot1_ws`** 에 있다고 가정합니다.

> **GitHub에서 ZIP으로 받았다면** 압축을 풀면 `cobot1_ws-main` 폴더가 생깁니다. 먼저 이름을 바꿔 홈으로 옮기세요.
> `mv ~/Downloads/cobot1_ws-main ~/cobot1_ws` (받은 위치에 맞게)
> 다른 경로를 꼭 써야 한다면 HMI 스크립트 앞에 `DSR_WORKSPACE=<경로>/ws_dsr`를 붙이고, 아래 명령의 `~/cobot1_ws`도 직접 바꿔야 합니다.

### 로봇 없이 먼저 해 보기 (모의 모드)
로봇, ROS 2, 드라이버 없이 키오스크와 운영자 HMI 화면만 확인합니다. 로봇에는 아무 명령도 보내지 않습니다.
처음 받은 사람은 여기부터 해 보는 것을 권합니다. 저장소 받기와 Node.js 22.14 이상 설치는 아래 Step 0의 해당 부분을 먼저 하세요.
ROS 2 설치와 빌드는 필요하지 않습니다.
```bash
sudo apt install curl python3-pyqt5 python3-numpy python3-yaml
cd ~/cobot1_ws/hmi
npm ci
./run-hmi.sh        # 웹 서버(5173)를 띄운 뒤 PyQt 모의 모드 실행
```
키오스크는 http://127.0.0.1:5173/kiosk, 주문 진행은 http://127.0.0.1:5173/orders 입니다. 자세한 내용은 [hmi/README.md](hmi/README.md) 4번을 보세요.

아래 Step 0부터는 **실제 로봇(M0609 + RG2)과 같은 배치의 작업대**가 있을 때의 순서입니다.

### Step 0. 설치와 빌드 (PC마다 처음 한 번)
**ROS 2 Jazzy가 없다면** [공식 설치 문서](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)를 따라 `ros-jazzy-desktop`을 먼저 설치하세요. ROS apt 저장소가 등록되어 있어야 아래 명령이 동작합니다.
```bash
sudo apt update && sudo apt install git curl python3-pip python3-colcon-common-extensions python3-rosdep
git clone https://github.com/chayounhyuk/cobot1_ws.git ~/cobot1_ws   # ZIP으로 받았다면 위 안내대로 옮기기

# apt 패키지
sudo apt install libpoco-dev ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-hardware-interface ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    python3-numpy python3-scipy python3-pyqt5 python3-yaml

# Node.js 22 (HMI PC). Ubuntu 24.04 apt 기본은 Node 18이라 주문 DB가 뜨지 않음
curl -fsSL https://deb.nodesource.com/setup_22.x | sudo -E bash -
sudo apt install -y nodejs
node --version                           # v22.14 이상이면 OK

# UDP 포트 권한 (드라이버 PC)
echo 'net.ipv4.ip_unprivileged_port_start=0' | sudo tee /etc/sysctl.d/99-ros2-doosan.conf && sudo sysctl --system
pip install --user --break-system-packages "pymodbus==3.9.2"

# 1) 두산·그리퍼 드라이버 빌드
cd ~/cobot1_ws/ws_dsr && source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null; rosdep update   # rosdep을 처음 쓰는 PC만 필요
rosdep install -r --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install

# 2) 로봇 공정 빌드
cd ~/cobot1_ws/ws_cobot1 && source ~/cobot1_ws/ws_dsr/install/setup.bash
colcon build --symlink-install

# 3) HMI·키오스크 준비
cd ~/cobot1_ws/hmi
npm ci                                   # 웹 의존성
bash scripts/build-authority-overlay.sh  # 제어권 발행 드라이버 빌드 → .data/authority-overlay/
```

`--symlink-install`을 꼭 붙이세요. 없으면 포장 단계가 설정 파일을 찾지 못합니다.

#### ROS 네트워크 설정
ROS 네트워크 설정은 모든 터미널(두 PC 모두)에서 같아야 합니다. `~/.bashrc`에 넣어 두고, 바꾼 뒤에는 **새 터미널**을 여세요.
공정 코드는 시작할 때 아래 두 구성 중 하나인지 검사하고, 아니면 로봇을 움직이지 않고 끝냅니다.

| 구성 | 쓰는 경우 | 제약 |
|---|---|---|
| **A. Discovery Server** | 주문 연동(키오스크 → 로봇), 두 PC 구성, 소스 단계 포함 전체 공정 | 서버 주소가 코드에 고정되어 있음 (아래 참고) |
| **B. PC 한 대 로컬** | PC 한 대로 `ros2 launch`만 실행할 때 | 소스 단계(step5)가 실행되지 않음 → `sauce:=false` 필요. 주문 러너는 소스 단계를 항상 넣으므로 **주문 연동은 A 구성에서만** 됨 |

**A. Discovery Server 구성**
```bash
export ROS_DOMAIN_ID=30
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=172.24.3.240:11811   # 코드의 CLASSROOM_SERVER 값과 글자까지 같아야 함
export ROS_SUPER_CLIENT=TRUE
```
- 코드가 허용하는 서버 주소는 개발한 강의실 서버 `172.24.3.240:11811` 하나뿐입니다.
  다른 곳에서 쓰려면 아래 두 파일의 `CLASSROOM_SERVER` 값을 내 서버 주소로 바꾸세요 (`--symlink-install`로 빌드했다면 다시 빌드하지 않아도 됩니다).
  - `ws_cobot1/src/robot_common/robot_common/checks.py`
  - `ws_cobot1/src/step3_flip_with_awl/step3_flip_with_awl/common/checks.py`
- 강의실 서버가 없으면 PC 한 대에서 직접 띄웁니다. 이 터미널은 사용하는 동안 닫지 않습니다.
  ```bash
  source /opt/ros/jazzy/setup.bash
  fastdds discovery -i 0 -p 11811      # 서버 PC의 IP:11811 이 ROS_DISCOVERY_SERVER 값 (PC 한 대면 127.0.0.1:11811)
  ```

**B. PC 한 대 로컬 구성**
```bash
export ROS_DOMAIN_ID=30
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
```

HMI 스크립트(`run-real-driver.sh`, `run-real-hmi.sh`, `check-pc-authority.sh`)는 안에서 `ROS_DOMAIN_ID=30`을 다시 지정합니다. 다른 도메인을 쓰려면 스크립트도 함께 고쳐야 합니다.
네트워크 문제 해결은 [ws_cobot1/doc/RUN.md](ws_cobot1/doc/RUN.md) 3번과 6번을 보세요.

### Step 1. 로봇 드라이버 실행 (HMI PC · 터미널 1)
로봇 컨트롤러 전원, LAN, **비상정지 해제**, 펜던트 자동 모드를 먼저 확인합니다.

처음 한 번은 펜던트에 아래 Tool·TCP를 등록합니다. 코드가 이름으로 찾으므로 **이름은 글자까지 같아야** 합니다.

| TCP 이름 | 값 (X, Y, Z mm, A, B, C °) | 기준점 |
|---|---|---|
| `GripperDA_v1` | 0, 0, 208.4, 0, 0, 0 | 그리퍼를 닫았을 때 손가락 가운데 |
| `Skewer` | 0, 0, 337.5, 0, 0, 0 | 송곳 끝 |
| `Brush` | 0, −128, 208.4, −90, 90, 0 | 붓 끝 |

| Tool 이름 | 측정할 때 상태 |
|---|---|
| `Tool Weight` | 빈 그리퍼 |
| `Skewer_Weight` | 송곳을 쥔 그리퍼 |
| `Brush_Weight` | 붓을 쥔 그리퍼 |

Tool 무게와 무게중심은 표의 상태로 만든 뒤 펜던트에서 직접 측정해 등록하세요. TCP 값은 개발에 쓴 송곳·붓 기준이라 도구가 다르면 다시 측정해야 합니다.
펜던트 관절 범위는 J3 ±135° 기준입니다 (경로 검사도 이 값을 씀).

아래 명령은 각각 **새 터미널**에서 실행하고, 사용하는 동안 닫지 않습니다.
```bash
cd ~/cobot1_ws/hmi
./run-real-driver.sh            # 점검만: "제어권 빌드 선택 확인"이 나오면 OK
./run-real-driver.sh --start    # 기동: 로그에 "Connected RT control stream" 확인
```

### Step 2. HMI · 키오스크 실행 (HMI PC · 터미널 2)
```bash
cd ~/cobot1_ws/hmi
KITCHEN_PROGRESS=robot ./run-real-hmi.sh    # 정지 브리지 → 웹 서버 → PyQt HMI 순서로 기동
```

| 화면 | 주소 |
|---|---|
| 고객 키오스크 | http://127.0.0.1:5189/kiosk |
| 주문 진행 | http://127.0.0.1:5189/orders |
| 운영자 HMI | PyQt 창 (자동으로 열림) |

### Step 3. 주문 릴레이 실행 (HMI PC · 터미널 3)
```bash
source /opt/ros/jazzy/setup.bash
cd ~/cobot1_ws/hmi && python3 scripts/kitchen_order_relay.py
```
릴레이는 **켠 뒤에 들어온 주문만** 로봇으로 보냅니다.

### Step 4. 주문 러너 실행 (로봇 PC · 터미널 4)
```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py           # 연습: 실행할 명령만 출력, 로봇 안 움직임
python3 ~/cobot1_ws/ws_cobot1/scripts/kitchen_order_runner.py --run 50  # 실제 조리, 전체 속도 50 %
```
러너는 한 대에서만 실행합니다. `새 주문 대기 · 전체 시나리오 · 실행 모드`가 나오면 준비 완료입니다.

### Step 5. 주문하기
현장을 준비합니다. 공은 바닥 첫 줄에 두고, 판과 포장 상자는 비웁니다. 붓, 송곳, 소스통, 가쓰오부시 통은 제자리에, 가스 손잡이는 꺼짐에 두고, 그리퍼는 비워 둡니다.
그다음 키오스크에서 타코야끼를 주문하면 로봇이 가스 켜기부터 조리를 시작합니다.

정상 확인 (새 터미널에서, 로봇은 움직이지 않음):
```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
cd ~/cobot1_ws/hmi && bash scripts/check-pc-authority.sh    # pc_authority = 1 이면 정상
ros2 service list | grep -E "rg2/status|get_robot_state"    # 두 서비스가 보여야 함
```

### 종료
PyQt 창 닫기 → 터미널 4·3·2 `Ctrl+C` → 마지막으로 터미널 1(드라이버) `Ctrl+C`.
드라이버는 창 닫기나 `kill`이 아니라 반드시 `Ctrl+C`로 끕니다.

### 그 밖의 실행 방법
주문 러너를 켜 둔 동안에는 아래 `ros2 launch`를 따로 실행하지 마세요.
```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash

# 주문 없이 전체 공정만 실행 (터미널 1 드라이버가 떠 있는 상태)
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 speed:=50
# PC 한 대 로컬 구성(B)이면 소스 단계를 뺌
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 speed:=50 sauce:=false
# 중간 단계부터 이어서 실행 (예: 뒤집기 성공 후 포장부터)
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 from:=step4 speed:=50
```
로봇 없이 화면만 확인하는 모의 모드는 이 절 맨 앞의 "로봇 없이 먼저 해 보기"를 보세요.

---

## ⚠️ 안전
- 러너를 `--run`으로 켜면 주문할 때 확인 질문 없이 바로 로봇이 움직입니다. 처음에는 1알, 속도 50 % 이하로 시작하세요.
- 터미널의 `Ctrl+C`는 로봇을 멈추지 않습니다. 멈출 때는 HMI 비상정지, 펜던트 정지 또는 비상정지 버튼을 쓰세요.
- HMI 장비·제어 탭의 HOME, 조그, 그리퍼 버튼은 실제 로봇을 움직입니다.
- 좌표는 이 작업대에서 직접교시한 값입니다. 작업대 배치가 다르면 각 패키지 README의 좌표 기록 방법으로 다시 기록해야 합니다.

---

## 📁 저장소 구조
```
cobot1_ws/
├── hmi/                       운영자 HMI(PyQt5) · 고객 키오스크(React) · 주문 DB(SQLite) · 정지 브리지 · 주문 릴레이
│   ├── run-real-driver.sh     두산 드라이버 점검·기동 (제어권 발행 빌드)
│   ├── run-real-hmi.sh        정지 브리지 → 웹 서버 → PyQt HMI 기동
│   ├── desktop/  scripts/  server/  src/  mock/
│   └── README.md              HMI 상세 (화면 구성, 비상정지, 문제 해결)
├── ws_cobot1/                 로봇 공정 ROS 2 워크스페이스
│   ├── doc/RUN.md             설치 · 네트워크 · 펜던트 설정 · 현장 준비 · 문제 해결
│   ├── scripts/               주문 러너
│   └── src/                   패키지마다 README.md (동작 · 실행 · 설정)
│       ├── robot_common/  takoyaki_scenario/
│       └── step1_brush_oil/ … step6_turn_gas_on_off/
└── ws_dsr/                    로봇 실행 환경 (두산 드라이버, RG2 드라이버, M0609+RG2 bringup)
    └── src/  doosan-robot2/  onrobot-ros2/  rg2/m0609_rg2_bringup/
```

## 📚 상세 문서
- [hmi/README.md](hmi/README.md): HMI·키오스크 구성, 화면, 비상정지 동작, 문제 해결
- [ws_cobot1/doc/RUN.md](ws_cobot1/doc/RUN.md): 로봇 공정 설치, 네트워크, 펜던트 설정, 현장 준비, 문제 해결
- 각 패키지 `README.md`: 단계별 동작, 좌표, 설정값
- 라이선스: 패키지마다 다르며 각 패키지의 `package.xml`에 적혀 있습니다 (MIT 또는 Apache-2.0)

<!-- 2026년 12월 7일 ~ 2026년 12월 21일 로봇팔 타코야끼 제작 -->
