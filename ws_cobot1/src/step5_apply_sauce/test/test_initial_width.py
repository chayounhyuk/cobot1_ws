"""첫 개방 전후의 폭 판정과 중단 위치를 실물 연결 없이 검사한다.
teamsod 후 패키지 루트에서 python3 -m pytest -q test/test_initial_width.py 실행.
기존 모의 장치를 사용한다. 빈 상태에서만 시작하고 개방 실패 시 진입하지 않아야 한다.
"""
import pytest
from test_integration import commands, rig
from step5_apply_sauce.sauce import real_config, real_rg2
from step5_apply_sauce import execution as run, grip_hands


def cycle(robot, execute=False, change_tcp=False):
    """합친 execution.cycle을 InitialHand 판정과 홈 복귀 뒤 재계산(예전 initial_width_trial 기본값)으로 부른다."""
    return run.cycle(robot, execute, change_tcp, grip_hands.InitialHand, replan_after_home=True)


@pytest.mark.parametrize("width", [62.9, 63.7, 65.0, 66.8, 68.6, 69.2])
def test_check(rig, monkeypatch, width):
    """빈 그리퍼로 조회하면 초기 실측 폭(mm)에 관계없이 쓰기 없이 끝난다."""
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (False, False, width))
    cycle(rig)
    rig.start.assert_not_called()
    assert not commands(rig)
    run.prepare_tcp.assert_called_once_with(rig, run.config.GRIP_TCP, allow_change=False)


@pytest.mark.parametrize("flags", [(True, False), (False, True), (True, True)])
def test_block(rig, monkeypatch, flags):
    """동작 중 또는 파지 감지 시 첫 이동 전에 중단한다."""
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (*flags, 68.6))
    with pytest.raises(SystemExit, match="불일치"):
        cycle(rig, True)
    rig.start.assert_not_called()
    assert not commands(rig)


def test_success(rig, monkeypatch):
    """초기 폭 68.6 mm에서 접근 후 개방하고 두 공정의 기존 요청 순서를 유지한다."""
    original = real_rg2.read_status

    def status(arm):
        """첫 개방 후부터 모의 장치의 응답을 사용한다."""
        if not commands(arm):
            return False, False, 68.6
        return original(arm)

    monkeypatch.setattr(real_rg2, "read_status", status)
    cycle(rig, True)
    assert rig.start.call_count == 13
    assert commands(rig) == ["650", "350", "340", "330", "320", "310", "300",
                             "350", "650", "350", "650"]


def test_failed_open(rig, monkeypatch):
    """개방 후에도 69.2 mm이면 접근 한 번 이후 추가 이동과 재전송이 없어야 한다."""
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.2)
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (False, False, 69.2))
    with pytest.raises(SystemExit, match="동작 완료 미확인"):
        cycle(rig, True)
    assert rig.start.call_count == 1
    assert commands(rig) == ["650"]


@pytest.mark.parametrize("width", [62.0, 62.5, 66.8, 67.1, 68.0])
def test_open_limits(rig, monkeypatch, width):
    """모든 개방에서 경계와 현장 실측값(mm)으로 두 공정을 통과한다."""
    original = real_rg2.read_status

    def status(arm):
        """개방 명령 후 다음 파지까지 지정한 실측 폭을 반환한다."""
        if commands(arm)[-1:] == ["650"]:
            return False, False, width
        return original(arm)

    monkeypatch.setattr(real_rg2, "read_status", status)
    cycle(rig, True)
    assert commands(rig).count("650") == 3
    assert rig.start.call_count == 13


@pytest.mark.parametrize("reading", [
    (False, False, 61.9), (False, False, 68.1),
    (True, False, 62.5), (False, True, 62.5),
])
def test_bad_first_status(rig, monkeypatch, reading):
    """첫 개방 후 범위 이탈, 동작 중 또는 파지 감지 시 진입하지 않는다."""
    def status(arm):
        """개방 요청 이후에만 실패 조건을 모의한다."""
        if commands(arm):
            return reading
        return False, False, 68.6

    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.2)
    monkeypatch.setattr(real_rg2, "read_status", status)
    with pytest.raises(SystemExit, match="동작 완료 미확인"):
        cycle(rig, True)
    assert commands(rig) == ["650"]
    assert rig.start.call_count == 1


@pytest.mark.parametrize("width", [61.9, 68.1])
@pytest.mark.parametrize("number", [2, 3])
def test_release_outside_limits(rig, monkeypatch, number, width):
    """소스통과 가쓰오부시통 반납 때 62~68 mm를 벗어나면 중단한다."""
    original = real_rg2.read_status

    def status(arm):
        """지정한 반납 요청 이후에만 개방 폭 불일치를 모의한다."""
        if commands(arm).count("650") == number:
            return False, False, width
        return original(arm)

    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.3)
    monkeypatch.setattr(real_rg2, "read_status", status)
    with pytest.raises(SystemExit, match="65 mm 동작 완료 미확인"):
        cycle(rig, True)
    assert commands(rig).count("650") == number


@pytest.mark.parametrize("width", [32.0, 38.0])
def test_hold_limits(rig, monkeypatch, width):
    """두 통 파지와 소스통 복원에서 양쪽 한계값(mm)으로 전체 순서를 통과한다."""
    original = real_rg2.read_status

    def status(arm):
        """파지와 복원 명령에만 시험 폭을 반환한다."""
        if commands(arm)[-1:] == ["350"]:
            return False, True, width
        return original(arm)

    monkeypatch.setattr(real_rg2, "read_status", status)
    cycle(rig, True)
    assert commands(rig).count("350") == 3
    assert rig.start.call_count == 13


@pytest.mark.parametrize("number", [1, 2, 3])
@pytest.mark.parametrize("reading", [(False, True, 31.9), (False, True, 38.1),
                                     (False, False, 35.0), (True, True, 35.0)])
def test_hold_rejected(rig, monkeypatch, number, reading):
    """파지·복원 중 폭 이탈, 파지 미감지, 동작 중이면 다음 동작을 차단한다."""
    original = real_rg2.read_status

    def status(arm):
        """지정한 파지 또는 복원 시점에만 실패 조건을 모의한다."""
        if commands(arm).count("350") == number:
            return reading
        return original(arm)

    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.3)
    monkeypatch.setattr(real_rg2, "read_status", status)
    with pytest.raises(SystemExit, match="동작 완료 미확인"):
        cycle(rig, True)
    assert commands(rig)[-1] == "350"


def test_squeeze(rig):
    """조임 완료 시 30 mm 목표의 기존 허용 오차 1 mm를 유지한다."""
    hand = grip_hands.InitialHand(rig)
    hand.holding = True
    hand.target = real_config.profile("squeeze")
    assert hand.matches((False, True, 31.0))
    assert not hand.matches((False, True, 31.1))


def test_squeeze_transition(rig, monkeypatch):
    """첫 조임 전 파지 손실과 첫 조임 후 기존 범위 이탈 시 추가 전송을 차단한다."""
    tracker = grip_hands.SauceTracker(rig, [0, 0, 0], [[50, 0, 0]])
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (False, False, 35.0))
    with pytest.raises(SystemExit, match="첫 조임 전"):
        tracker.update(10)
    assert commands(rig) == []
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (False, True, 38.0))
    tracker.update(10)
    with pytest.raises(SystemExit, match="도포 중"):
        tracker.update(20)
    assert commands(rig) == ["340"]


@pytest.mark.parametrize("reading, reason", [
    ((False, False, 34.4), "파지 신호 불일치"),
    ((True, True, 35.0), "동작 중 True"),
    ((False, True, 38.1), "폭 범위 이탈"),
])
def test_wait_report(rig, monkeypatch, reading, reason):
    """파지 중단 메시지에 실제 신호와 마지막 실측값이 포함되고 추가 전송이 없어야 한다."""
    hand = grip_hands.InitialHand(rig)
    hand.holding = True
    hand.target = 35.0
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: reading)
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0.2)
    with pytest.raises(SystemExit) as error:
        hand.wait()
    message = str(error.value)
    assert reason in message
    assert f"파지 감지 {reading[1]} (기대 True)" in message
    assert f"실측 {reading[2]} mm (허용 32~38 mm)" in message
    assert not commands(rig)


def test_wait_true(rig, monkeypatch, capsys):
    """실제 파지 신호가 연속 두 번 참일 때만 성공을 출력한다."""
    hand = grip_hands.InitialHand(rig)
    hand.holding = True
    hand.target = 35.0
    signals = iter([True, False, True, True])
    monkeypatch.setattr(real_rg2, "read_status", lambda arm: (False, next(signals), 34.4))
    hand.wait()
    assert next(signals, None) is None
    assert "실측 34.4 mm · 파지 감지 True" in capsys.readouterr().out


def test_wait_no_stale_reading(rig, monkeypatch):
    """이번 대기에서 판정한 값이 없으면 초기 확인값을 재사용하지 않는다."""
    hand = grip_hands.InitialHand(rig)
    hand.holding = True
    hand.target = 35.0
    monkeypatch.setattr(real_config, "GRIP_TIMEOUT", 0)
    with pytest.raises(SystemExit, match="판정한 RG2 응답 없음"):
        hand.wait()


@pytest.mark.parametrize("stage", ["소스통 파지", "소스통 복원", "가쓰오부시통 파지"])
def test_width_only_replay(rig, stage):
    """모의 사이클의 35 mm 요청에서 폭만 보면 빈 상태도 허용되는지 비교한다."""
    cycle(rig, True)
    requests = commands(rig)
    target = real_config.profile("hold")
    assert requests.count(str(round(target * 10))) == 3
    # 34.4 mm는 소스통 중단 후 실측값이다. 다른 단계와 빈 상태의 값은 가정이다.
    cases = [
        ("통 접촉 가정", False, 34.4),
        ("빈 상태에서 목표 도달 가정", False, target),
        ("동작 중 가정", True, target),
        ("허용 폭 초과 가정", False, target + grip_hands.HOLD_TOL_MM + 0.1),
    ]
    results = []
    for label, busy, actual in cases:
        passed = not busy and abs(actual - target) <= grip_hands.HOLD_TOL_MM
        results.append(passed)
        print(stage, label, actual, "mm · 폭과 정지만으로 통과", passed)
    assert results == [True, True, False, False]
