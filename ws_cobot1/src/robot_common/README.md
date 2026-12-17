# 로봇 공통 준비 기능

Step 3과 Step 5가 같은 방법으로 운전 모드와 등록 TCP를 확인하기 위한 ROS 2 Python 패키지입니다.
현재 공정 실행 파일은 기존 절차를 사용합니다. 이 패키지는 노드나 실행 명령을 등록하지 않습니다.

## 빌드와 모의 검사

ROS 2 Jazzy와 팀 드라이버가 준비된 환경에서 실행합니다. 저장소에서 `ws_dsr` 내용은
Git 관리 대상에서 제외되어 있습니다. 두산 메시지 패키지 `dsr_msgs2`를 별도로 빌드해야 합니다.

```bash
cd ~/team_project/ws_cobot1
source /opt/ros/jazzy/setup.bash
source ../ws_dsr/install/local_setup.bash
colcon build --symlink-install --packages-select robot_common
source install/local_setup.bash
colcon test --packages-select robot_common --return-code-on-test-failure
colcon test-result --test-result-base build/robot_common
```

## 공정에 연결하는 방법

- `config.py`에 TCP 이름과 두산 모드 번호가 있습니다.
- `robot_mode.py`는 실물 여부와 대기 상태를 확인하고 기존 로봇 객체의 모드 전환 기능을 사용합니다.
- `tcp.py`의 `prepare_tcp`가 현재 이름과 공정의 목표 이름을 비교합니다.

호출자는 팀 환경과 연결 대상을 먼저 확인합니다. `robot`은 `tcp`, `srv`, `call`,
`check_idle`, `get_mode`, `set_mode`를 제공해야 합니다. 서비스 실패와 시간 초과는
`call`에서 예외로 전달합니다. 공통 패키지에서는 개별 공정을 가져오지 않습니다.

```python
from robot_common.tcp import prepare_tcp

# 기존 연결에서 조회만 한다. 현재 TCP와 공정 목표가 다르면 여기서 중단한다.
prepare_tcp(robot)
```

`--check`에서는 기본값을 유지합니다. 실물 TCP 변경 승인을 따로 받은 실행 경로에서만
`allow_change=True`를 전달합니다. 등록된 GripperDA_v1 또는 Skewer를 선택하며
새 TCP를 생성하거나 오프셋을 덮어쓰지 않습니다. 처음부터 수동인 경우에는 중단합니다.

자동 대기 상태에서 이름이 일치하면 False를 반환합니다. 이름이 다르고 전환이 허용되면
수동 전환, TCP 선택 및 확인, 자동 복귀, TCP 재확인 순으로 진행하고 True를 반환합니다.
변경 후에는 이전 좌표와 경로를 폐기하고 현재 자세를 다시 읽어야 합니다.
오류가 나면 변경을 반복하지 않습니다. 운전 모드와 TCP는 현장에서 확인합니다.

기존 공정에 반영할 때에는 해당 공정의 package.xml에 robot_common 실행 의존성을 추가하고,
공정 시작과 도착 검사, 그리퍼 확인, 실행 승인 절차를 유지합니다.
