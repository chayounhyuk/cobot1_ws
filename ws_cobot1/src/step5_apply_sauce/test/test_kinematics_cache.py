"""기구학 답 저장 (2026-12-18 cha). 로봇·ROS 연결 없음."""
from types import SimpleNamespace

from step5_apply_sauce import kinematics_cache as kc
from step5_apply_sauce.katsuobushi import real


class Live:
    """제어기 대신: 요청마다 정해진 답을 주고 몇 번 물었는지 센다."""

    def __init__(self, shift=0.0):
        self.calls = []
        self.shift = shift

    def __call__(self, path, fields):
        self.calls.append(path)
        if path == "motion/fkin":
            return SimpleNamespace(success=True, conv_posx=[v + 1.0 + self.shift for v in fields["pos"]])
        if path == "motion/ikin":
            return SimpleNamespace(success=True, conv_posj=[v / 2 for v in fields["pos"]])
        if path == "aux_control/get_solution_space":
            return SimpleNamespace(success=True, sol_space=2)
        return SimpleNamespace(success=True, sol_space=5)  # 현재 상태 조회


def robot_with(live, cache):
    robot = real.Robot.__new__(real.Robot)          # ROS 노드 없이
    robot.tcp = "GripperDA_v1"
    robot.srv = SimpleNamespace(Fkin="Fkin", Ikin="Ikin")
    robot.kin_cache = cache
    robot.call_live = lambda service, path, **fields: live(path, fields)
    return robot


def ask_all(robot):
    pose = [400.0, 10.0, 200.0, 90.0, 180.0, 0.0]
    joints = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    return (robot.call("Ikin", "motion/ikin", pos=pose, sol_space=2, ref=0).conv_posj,
            robot.call("Fkin", "motion/fkin", pos=joints, ref=0).conv_posx,
            robot.call("S", "aux_control/get_solution_space", pos=joints).sol_space,
            robot.call("C", "aux_control/get_current_solution_space").sol_space)


def test_second_run_uses_saved_answers(tmp_path):
    path = str(tmp_path / "cache.json")
    first = Live()
    robot = robot_with(first, kc.KinematicsCache(path))
    answers = ask_all(robot)
    robot.kin_cache.save()
    # 처음: 홈 대조용 정기구학 1번 + 질문 4개 모두 실제로 묻는다
    assert first.calls == ["motion/fkin", "motion/ikin", "motion/fkin", "aux_control/get_solution_space",
                           "aux_control/get_current_solution_space"]
    # 다음 실행: 홈 대조 1번 + 현재 상태 조회만 실제로 묻는다
    again = Live()
    robot = robot_with(again, kc.KinematicsCache(path))
    assert ask_all(robot) == answers
    assert again.calls == ["motion/fkin", "aux_control/get_current_solution_space"]


def test_changed_controller_answer_discards_cache(tmp_path):
    """펜던트 TCP 가 바뀌어 홈 정기구학 답이 달라지면 저장 내용을 버리고 다시 묻는다."""
    path = str(tmp_path / "cache.json")
    robot = robot_with(Live(), kc.KinematicsCache(path))
    ask_all(robot)
    robot.kin_cache.save()
    changed = Live(shift=0.5)
    robot = robot_with(changed, kc.KinematicsCache(path))
    ikin, fkin, _, _ = ask_all(robot)
    assert fkin == [v + 1.5 for v in [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]]
    assert changed.calls.count("motion/ikin") == 1


def test_tcp_is_part_of_the_name(tmp_path):
    cache = kc.KinematicsCache(str(tmp_path / "cache.json"))
    assert kc.key("motion/fkin", "GripperDA_v1", {"pos": [1.0], "ref": 0}) != \
        kc.key("motion/fkin", "Skewer", {"pos": [1.0], "ref": 0})
    assert cache.data == {}
