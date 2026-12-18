"""제어기 기구학 계산(역기구학·정기구학·팔 배치) 답을 파일에 저장해 다음 실행에서 다시 쓴다 (2026-12-18 cha).

소스·가쓰오부시 경로 검사는 실행마다 홈에서 같은 경로를 수백 번 제어기에 물어 시작이 오래 걸렸다.
같은 질문(같은 TCP, 같은 자세·관절각, 같은 팔 배치)에는 제어기가 항상 같은 답을 하므로 답을 저장해 둔다.
  - 저장하는 것: motion/ikin, motion/fkin, aux_control/get_solution_space (현재 상태 조회는 저장하지 않음)
  - 이름표: 서비스 경로 + 활성 TCP 이름 + 요청 값(소수 6자리). 좌표·설정이 바뀌면 다른 질문이 되어 새로 묻는다
  - 답은 자르지 않고 그대로 저장해서, 저장된 답으로 만든 계획이 직접 물어 만든 계획과 글자까지 같다
  - 펜던트의 TCP 값이 바뀌었을 수 있으므로 실행마다 처음 한 번 홈 관절각의 정기구학을 실제로 물어
    저장된 답과 0.01 mm·0.01도 넘게 다르면 저장 내용을 모두 버린다
  - 저장 파일: 패키지 config/kinematics_preflight_cache.json (git 에 올리지 않음)
검사 자체(관절 한계·급변·복원 오차)는 그대로 한다. 제어기에 묻는 횟수만 줄어든다.
"""
import atexit
import json
import os

VERSION = 1
FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
                    "config", "kinematics_preflight_cache.json")
PATHS = ("motion/ikin", "motion/fkin", "aux_control/get_solution_space")
FIELDS = {"motion/ikin": "conv_posj", "motion/fkin": "conv_posx", "aux_control/get_solution_space": "sol_space"}
PROBE = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]  # 홈 관절각: 실행마다 실제로 물어 저장값과 대조
SAVE_EVERY = 200


def _plain(value):
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, float):
        return round(value, 6)
    if hasattr(value, "tolist"):
        return _plain(value.tolist())
    return value


def _raw(value):
    """저장할 답: 자르지 않은 float 그대로 (JSON 이 float 을 그대로 되살린다). numpy 값은 일반 float 으로."""
    if isinstance(value, (list, tuple)):
        return [_raw(v) for v in value]
    if hasattr(value, "tolist"):
        return _raw(value.tolist())
    return float(value) if isinstance(value, float) else value


def key(path, tcp, fields):
    return json.dumps([path, tcp, {name: _plain(fields[name]) for name in sorted(fields)}])


class Reply:
    """저장된 답. 서비스 응답처럼 success 와 결과 필드(conv_posj / conv_posx / sol_space)를 가진다."""

    def __init__(self, field, value):
        self.success = True
        setattr(self, field, value)


class KinematicsCache:
    def __init__(self, path=FILE):
        self.path = path
        self.data = {}
        self.new = 0
        self.hits = 0
        self.checked = set()   # 이번 실행에서 대조를 마친 TCP
        try:
            with open(path, encoding="utf-8") as f:
                saved = json.load(f)
            if saved.get("version") == VERSION:
                self.data = saved.get("answers", {})
        except (OSError, ValueError):
            pass
        atexit.register(self.save)

    def lookup(self, path, tcp, fields, ask, probe):
        """저장된 답이 있으면 그것을, 없으면 ask() 로 제어기에 물어 저장하고 돌려준다.

        probe(): 홈 관절각의 정기구학을 실제로 물어 [X, Y, Z, A, B, C] 를 돌려주는 함수 (실행마다 TCP 별로 한 번 대조).
        """
        if path not in PATHS:
            return ask()
        if tcp not in self.checked:
            self._check(tcp, probe)
        name = key(path, tcp, fields)
        field = FIELDS[path]
        if name in self.data:
            self.hits += 1
            return Reply(field, self.data[name])
        reply = ask()
        if reply is not None and getattr(reply, "success", True):
            self.data[name] = _raw(list(getattr(reply, field)) if field != "sol_space" else getattr(reply, field))
            self.new += 1
            if self.new % SAVE_EVERY == 0:
                self.save()
        return reply

    def _check(self, tcp, probe):
        """홈 관절각의 정기구학을 실제로 물어 저장값과 대조한다. 다르면(펜던트 TCP 변경 등) 저장 내용을 버린다.

        실행마다 TCP 별로 한 번 실제로 묻고, 그 답을 다음 대조 기준으로 저장한다.
        """
        self.checked.add(tcp)
        name = key("motion/fkin", tcp, {"pos": PROBE, "ref": 0})
        live = _raw(list(probe()))
        saved = self.data.get(name)
        if saved is not None and max(abs(a - b) for a, b in zip(live, saved)) > 0.01:
            print("기구학 저장값이 지금 제어기 답과 달라 모두 버리고 새로 묻습니다 (TCP 변경 가능성).", flush=True)
            self.data = {}
        if self.data.get(name) != live:
            self.data[name] = live
            self.new += 1

    def save(self):
        if not self.new:
            return
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"version": VERSION, "answers": self.data}, f)
            os.replace(tmp, self.path)
            self.new = 0
        except OSError as error:
            print(f"기구학 저장 실패 (다음 실행에서 다시 물음): {error}", flush=True)
