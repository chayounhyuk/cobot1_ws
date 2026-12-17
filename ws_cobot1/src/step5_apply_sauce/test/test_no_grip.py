"""고무통 시험에서 RG2 파지 감지와 폭 없이 정지 여부만으로 판정하는지 실물 연결 없이 검사한다.
teamsod 후 패키지 루트에서 python3 -m pytest -q test/test_no_grip.py 실행.
test_integration의 모의 장치를 사용한다. 센서가 항상 파지 미감지(False)이고 폭이 목표와
달라도 두 공정이 끝까지 진행되고, 그리퍼가 계속 동작 중이면 멈춰야 한다.
"""
import pytest
from test_integration import commands, rig
from step5_apply_sauce.sauce import progressive_width, real_config, real_rg2
from step5_apply_sauce import execution as run, grip_hands


def rubber_sensor(monkeypatch, original, offset):
    """모의 장치 폭에 offset(mm)을 더하고 파지 감지는 항상 False로 바꾼다(고무통 가정)."""
    def status(arm):
        """동작 중 값은 모의 장치 값을 그대로 돌려준다."""
        busy, _, width = original(arm)
        return busy, False, width + offset

    monkeypatch.setattr(real_rg2, "read_status", status)


@pytest.mark.parametrize("offset", [0.0, 1.5, 4.0, -4.0])
def test_rubber_full_cycle(rig, monkeypatch, offset):
    """감지 False와 폭 차이(mm)가 있어도 두 공정을 기존과 같은 요청 순서로 마친다."""
    rubber_sensor(monkeypatch, real_rg2.read_status, offset)
    run.cycle(rig, True, hand_class=grip_hands.NoGripHand)
    assert rig.start.call_count == 13
    assert commands(rig) == ["650", "350", "340", "330", "320", "310", "300",
                             "350", "650", "350", "650"]


def test_original_still_blocks(rig, monkeypatch):
    """hand_class를 주지 않으면 기존 InitialHand는 파지 미감지에서 계속 멈춘다."""
    rubber_sensor(monkeypatch, real_rg2.read_status, 0.0)
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.3)
    with pytest.raises(SystemExit, match="35.0 mm 동작 완료 미확인"):
        run.cycle(rig, True, hand_class=grip_hands.InitialHand)
    assert commands(rig) == ["650", "350"]


def test_measured_squeeze(rig, monkeypatch, capsys):
    """현장 중단값(조임 30 mm 요청, 실측 31.5 mm)에서 멈추지 않고 실측 폭을 출력한다."""
    hand = grip_hands.NoGripHand(rig)
    hand.holding = True
    hand.target = real_config.profile("squeeze")
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (False, True, 31.5))
    hand.wait()
    assert "RG2 실측 31.5 mm" in capsys.readouterr().out
    assert not commands(rig)


def test_busy_blocks(rig, monkeypatch):
    """그리퍼가 계속 동작 중이면 멈추고 마지막 응답을 설명한다. 재전송은 없다."""
    hand = grip_hands.NoGripHand(rig)
    hand.holding = True
    hand.target = 35.0
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (True, False, 35.0))
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.2)
    with pytest.raises(SystemExit) as error:
        hand.wait()
    message = str(error.value)
    assert "동작 완료 미확인" in message
    assert "그리퍼 동작 중" in message
    assert "센서 파지 감지 False" in message
    assert not commands(rig)


def test_busy_in_full_cycle(rig, monkeypatch):
    """소스통 파지 뒤 그리퍼가 멈추지 않으면 다음 팔 이동을 보내지 않는다."""
    original = real_rg2.read_status

    def status(arm):
        """35 mm 잡기 요청 이후에만 동작 중을 돌려준다."""
        busy, grip, width = original(arm)
        if commands(arm)[-1:] == ["350"]:
            busy = True
        return busy, False, width

    monkeypatch.setattr(real_rg2, "read_status", status)
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.3)
    with pytest.raises(SystemExit, match="35.0 mm 동작 완료 미확인"):
        run.cycle(rig, True, hand_class=grip_hands.NoGripHand)
    assert commands(rig) == ["650", "350"]


def test_no_reading_message(rig, monkeypatch):
    """이번 대기에서 읽은 값이 없으면 이전 응답을 재사용하지 않는다."""
    hand = grip_hands.NoGripHand(rig)
    hand.holding = True
    hand.target = 35.0
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0)
    with pytest.raises(SystemExit, match="판정한 RG2 응답 없음"):
        hand.wait()


def test_squeeze_tracker_has_no_status_check(rig, monkeypatch):
    """도포 중 조임은 상태를 읽지 않고 1 mm 단위 요청만 보낸다."""
    hand = grip_hands.NoGripHand(rig)
    hand.holding = True
    hand.target = real_config.profile("hold")
    tracker = hand.prepare("squeeze", [0, 0, 0], [[50, 0, 0]], None)
    assert type(tracker) is progressive_width.Tracker

    def fail(arm):
        """조임 중 상태 조회가 일어나면 시험을 실패시킨다."""
        raise AssertionError("조임 중 상태 조회")

    monkeypatch.setattr(real_rg2, "read_status", fail)
    tracker.update(10)
    tracker.update(20)
    assert commands(rig) == ["340", "330"]


def test_squeeze_needs_hold_command(rig):
    """잡기 명령을 보내지 않은 상태에서는 도포 단계로 넘어가지 않는다."""
    hand = grip_hands.NoGripHand(rig)
    with pytest.raises(SystemExit, match="도포 전 파지 명령 미확인"):
        hand.prepare("squeeze", [0, 0, 0], [[50, 0, 0]], None)


def test_service_still_required(rig):
    """RG2 제어 서비스가 없거나 중복이면 기존처럼 멈춘다."""
    hand = grip_hands.NoGripHand(rig)
    rig.node.count_services.return_value = 0
    with pytest.raises(SystemExit, match="RG2 제어 서비스"):
        hand.check()


def away_from_home(monkeypatch):
    """시작 자세가 홈이 아닌 상황을 모의하고 전체 경로 계산 횟수를 세는 목록을 돌려준다."""
    from robot_common.poses import HOME, P_HOME
    built = []
    original = run.planning.CyclePlan

    def counted(calc, pose, joints):
        """CyclePlan을 만들 때마다 기록하고 원래 계산을 그대로 수행한다."""
        built.append(list(pose))
        return original(calc, pose, joints)

    monkeypatch.setattr(run.planning, "CyclePlan", counted)
    monkeypatch.setattr(run.controller, "route", lambda joints, pose: [list(P_HOME)])
    monkeypatch.setattr(run.controller, "predict_home", lambda *args: list(HOME))
    return built


def test_single_plan_after_home(rig, monkeypatch, capsys):
    """홈이 아닌 자세에서 시작해도 전체 경로는 이동 전에 한 번만 계산하고 두 공정을 마친다."""
    built = away_from_home(monkeypatch)
    run.cycle(rig, True, hand_class=grip_hands.NoGripHand, replan_after_home=False)
    assert len(built) == 1
    assert rig.start.call_count == 14  # 홈 이동 1회 + 기존 13회
    assert "이동 전 예상 홈에서 계산한 경로 사용" in capsys.readouterr().out


def test_replan_option(rig, monkeypatch):
    """기본값은 재계산 생략(1회)이고 replan_after_home=True를 주면 홈 도착 뒤 다시 계산(2회)한다."""
    built = away_from_home(monkeypatch)
    run.cycle(rig, True)
    assert len(built) == 1
    built.clear()
    rig.start.reset_mock()
    rig.first = True
    run.cycle(rig, True, replan_after_home=True)
    assert len(built) == 2


def test_wrong_home_still_blocks(rig, monkeypatch):
    """재계산을 생략해도 홈 도착 좌표가 다르면 소스 공정으로 넘어가지 않는다."""
    from robot_common.poses import HOME, P_HOME
    away_from_home(monkeypatch)
    wrong = list(P_HOME)
    wrong[0] += 5.0  # 홈 X 좌표를 5 mm 어긋나게 가정
    monkeypatch.setattr(run.controller, "wait_home", lambda arm: (list(HOME), wrong))
    with pytest.raises(SystemExit, match="목표 불일치"):
        run.cycle(rig, True, hand_class=grip_hands.NoGripHand, replan_after_home=False)
    assert rig.start.call_count == 1  # 홈 이동만 보내고 멈춤
