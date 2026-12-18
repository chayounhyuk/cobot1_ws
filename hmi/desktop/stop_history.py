"""Local PyQt event history and correlation with the existing bridge audit."""
from collections import deque
from datetime import datetime
import json
from pathlib import Path
import sqlite3

DATA = Path(__file__).resolve().parents[1] / '.data'
STAGES = {
    'runner_shutdown': '시험 실행기 ROS 종료 보고',
    'received': '브리지 수신', 'dispatch': 'ROS 전송 시도', 'service_success': 'ROS 성공 응답',
    'service_timeout': 'ROS 응답 시간 초과', 'target_unverified': '대상 미확인',
    'standstill_unverified': '정지값 미확인', 'superseded': '후속 요청으로 대체',
    'forbidden': '브리지 접근 거부', 'motion_after_standstill': '정지 관측 후 재이동',
    'rejected': 'ROS 요청 거부', 'stopped': '브리지 정지값 관측',
    'gripper_dispatch': 'RG2 ROS 전송 시도', 'gripper_acknowledged': 'RG2 정지 쓰기 응답 수신',
    'gripper_unconfirmed': 'RG2 정지 응답 미확인', 'gripper_rejected': 'RG2 정지 쓰기 실패',
    'gripper_unavailable': 'RG2 미전송 · 정지 서비스 확인 필요', 'gripper_busy': 'RG2 이전 요청 처리 중',
}
NORMAL = {'runner_shutdown', 'received', 'dispatch', 'service_success', 'stopped', 'gripper_dispatch', 'gripper_acknowledged'}


class History:
    def __init__(self, directory):
        self.path = directory / 'real-stop.jsonl'
        self.pending = deque(maxlen=500)
        self.keys = deque(maxlen=32)
        self.cursors = {}
        self.db = None
        self.directory = directory
        self.problem = ''

    def connect(self):
        if self.db is None:
            self.directory.mkdir(exist_ok=True, parents=True)
            db = sqlite3.connect(self.directory / 'pyqt-events.sqlite', timeout=0)
            db.execute('''CREATE TABLE IF NOT EXISTS events (
                id INTEGER PRIMARY KEY, stamp TEXT, level TEXT, request TEXT, detail TEXT)''')
            self.db = db
        return self.db

    def recent(self):
        """The last 250 events plus the last 300 abnormal ones (errors, stops, interventions), newest first,
        so a fault from hours ago is still on screen after many routine reception messages."""
        from panels import ALARM_WORDS, NOTICE_WORDS
        words = ALARM_WORDS + NOTICE_WORDS
        abnormal = ' OR '.join(['level = ?'] + ['detail LIKE ?'] * len(words))
        try:
            rows = self.connect().execute(
                f"SELECT id,stamp,level,'robot','',detail FROM events WHERE id IN ("
                f"SELECT id FROM events ORDER BY id DESC LIMIT 250) OR id IN ("
                f"SELECT id FROM events WHERE {abnormal} ORDER BY id DESC LIMIT 300) ORDER BY id DESC",
                ['ERROR', *('%' + word + '%' for word in words)])
            return [row[1:] for row in rows]
        except (OSError, sqlite3.Error):
            self.problem = '이력 DB 조회 실패'
            return []

    def append(self, text, level, key='', stamp=None):
        stamp = stamp or datetime.now().isoformat(timespec='milliseconds')
        self.pending.append((stamp, level, key, text))
        return (stamp, level, 'robot', '', text)

    def flush(self):
        if not self.pending:
            return
        try:
            with self.connect() as db:
                db.executemany('INSERT INTO events(stamp,level,request,detail) VALUES(?,?,?,?)', self.pending)
                db.execute('DELETE FROM events WHERE id <= (SELECT MAX(id)-50000 FROM events)')  # about 10 days
            self.pending.clear()
            self.problem = ''
        except (OSError, sqlite3.Error):
            self.problem = '이력 DB 저장 지연'

    def stages(self):
        if not self.keys:
            return
        for path in (self.path, self.directory / 'real-runner.jsonl'):
            yield from self.read_stages(path)

    def read_stages(self, path):
        try:
            info = path.stat()
            inode, offset = self.cursors.get(path, (None, 0))
            if inode != info.st_ino or offset > info.st_size:
                offset = 0
            with path.open('rb') as stream:
                stream.seek(offset)
                for line in stream:
                    if not line.endswith(b'\n'):
                        break
                    offset += len(line)
                    try:
                        item = json.loads(line)
                        key, stage = item['request'], item['stage']
                        if key not in self.keys or stage not in STAGES:
                            continue
                        stamp = datetime.fromisoformat(item['time']).astimezone().replace(
                            tzinfo=None).isoformat(timespec='milliseconds')
                    except (ValueError, TypeError, KeyError):
                        continue
                    detail = STAGES[stage]
                    if stage == 'runner_shutdown':
                        detail += f" · {item.get('runner')} (PID {item.get('pid')})"
                    yield stage, key, stamp, detail
                self.cursors[path] = info.st_ino, offset
        except OSError:
            return
