"""붓 공정 전체 실행 순서. 통합할 때는 run_brush_oil(robot)만 부르면 된다.

  run_brush_oil(robot) 순서:
    1) 설정 확인 → 2) 로봇·그리퍼 상태 확인과 첫 관절 이동량 미리보기 → 3) 작업자 GO 한 번
    → 4) 붓 집기 → 빼내기·2판 붓칠 → 반납·홈 복귀를 멈춤 없이 실행
  오류(그리퍼 덜 열림, DRL 실패, 시간 초과, 도착 위치 불일치)가 나면 그 자리에서 멈추고(SystemExit) 재전송하지 않는다.
robot은 robot_link.connect()가 돌려준 로봇 통신 객체다. 이 파일을 불러오는 것만으로는 로봇이 움직이지 않는다.
"""
from . import config, gripper, pick, robot_link, stages


def check_settings():
    """실행에 필요한 설정이 모두 있는지 확인한다. 빠진 값이 있으면 중단한다. 로봇과 통신하지 않는다."""
    missing = config.missing_settings()
    if missing:
        raise SystemExit(f"설정 미정 · {missing}")


def print_plan():
    """로봇 연결 없이 실행 단계와 각 DRL 프로그램을 화면에 출력한다."""
    print(f"전체 속도 {config.SPEED_PERCENT}% · 시작: 현재 자세에서 붓 앞 접근점으로 관절 이동 (홈 확인 없음)")
    for name, actions in stages.stages():
        print(f"===== {name} =====")
        for action in actions:
            if action[0] == "drl":
                _, label, code, goal, tcp = action
                rounded = []
                for value in goal:
                    rounded.append(round(value, 2))
                print(f"[DRL] {label} · 끝 목표({tcp}) {rounded}")
                print(code, end="")
            else:
                print(f"[그리퍼 서비스] {action[1]}")


def show_start(robot):
    """현재 관절각과 붓 앞 접근점의 관절각을 출력하고, 관절별 이동량 중 가장 큰 값(도)을 반환한다. 움직이지 않는다.

    첫 동작은 현재 자세에서 접근점까지 관절 이동이므로, 작업자가 GO 전에 얼마나 크게 도는지 보게 한다.
    관절각 계산은 현재 TCP 기준이라, 현재 TCP가 그리퍼 TCP가 아니면 참고값이다.
    """
    joints = robot_link.read_joints(robot)
    tcp = robot_link.current_tcp(robot)
    target = robot_link.solve_joints(robot, pick.approach_pose())
    largest = 0.0
    for index in range(6):
        change = abs(target[index] - joints[index])
        if change > largest:
            largest = change
    print("현재 관절각", [round(v, 2) for v in joints], "· 현재 TCP", tcp)
    print("접근점 관절각", [round(v, 2) for v in target], f"· 가장 크게 도는 관절 {largest:.1f}도")
    if tcp != config.GRIP_TCP:
        print(f"  (현재 TCP가 {config.GRIP_TCP}가 아니라 위 관절각은 참고값입니다)")
    return largest


def check_robot(robot):
    """실행 전 점검: 로봇 대기 상태, 첫 관절 이동량 미리보기, 그리퍼 상태. 로봇과 그리퍼를 움직이지 않는다."""
    robot_link.check_ready(robot)
    show_start(robot)
    gripper.show_status(robot)


def ask_go():
    """작업자가 GO를 입력하면 True, 다른 입력이면 False를 반환한다."""
    answer = input("\n>>> [전체 공정] 관절 이동량과 주변을 확인했으면 GO 입력 (그 밖에는 중단) > ").strip()
    return answer == "GO"


def run_action(robot, action):
    """동작 하나를 실행한다. "drl"은 DRL 프로그램, "gripper"는 폭, "force"는 파지 힘이다. 로봇이나 그리퍼가 움직인다."""
    kind = action[0]
    if kind == "gripper":
        gripper.set_width(robot, action[1], action[2])
    elif kind == "force":
        gripper.set_force(robot, action[1], action[2])
    else:
        robot_link.run_drl(robot, action[1], action[2], action[3], action[4])


def run_stages(robot):
    """모든 단계를 순서대로 멈춤 없이 실행한다. 로봇이 움직인다."""
    for name, actions in stages.stages():
        print(f"\n===== {name} =====")
        for action in actions:
            run_action(robot, action)


def run_brush_oil(robot, confirm=True):
    """붓 공정 한 번(붓 집기 → 2판 붓칠 → 반납 → 홈)을 실행한다. 통합용 입구 함수다.

    confirm=True면 점검 뒤 작업자 GO를 한 번 받는다. 상위 공정이 따로 확인했다면 False로 넘길 수 있다.
    반환값: 끝까지 실행하면 True, 작업자가 GO를 입력하지 않으면 False(로봇은 움직이지 않음).
    """
    check_settings()
    check_robot(robot)
    if confirm and not ask_go():
        print("작업자 중단. 로봇은 움직이지 않았습니다.")
        return False
    run_stages(robot)
    print("\n붓 집기 · 2판 붓칠 · 반납 · 홈 복귀 완료. 붓이 거치대에 섰는지, 칠 상태는 직접 확인하세요.")
    return True
