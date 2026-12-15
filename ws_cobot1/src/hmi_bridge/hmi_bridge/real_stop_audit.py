"""Read only HMI stop requests appended after this process starts."""
import json
import os
import select
import sys
from datetime import datetime, timezone
from pathlib import Path


class StopAudit:
    def __init__(self, path):
        self.path = Path(path)
        try:
            info = self.path.stat()
            self.inode, self.offset = info.st_ino, info.st_size
        except OSError:
            self.inode, self.offset = None, 0
        self.received = False
        self.request_id = None

    def read_new(self):
        if self.received:
            return True
        try:
            info = self.path.stat()
            if self.inode != info.st_ino or self.offset > info.st_size:
                self.inode, self.offset = info.st_ino, 0
            with self.path.open('rb') as stream:
                stream.seek(self.offset)
                for raw in stream:
                    if not raw.endswith(b'\n'):
                        break
                    self.offset += len(raw)
                    try:
                        item = json.loads(raw)
                    except (ValueError, UnicodeError):
                        continue
                    if (item.get('stage') == 'received'
                            and item.get('origin') in ('http://127.0.0.1:5189', 'http://localhost:5189')):
                        self.received = True
                        self.request_id = item.get('request')
                        return True
        except OSError:
            pass
        return self.received

    def confirm(self, prompt, expected):
        print(prompt, flush=True)
        while not self.read_new():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                return sys.stdin.readline().strip() == expected and not self.read_new()
        return False

    def report_shutdown(self):
        if not self.request_id:
            return
        runner = Path(sys.argv[0]).stem
        record = dict(time=datetime.now(timezone.utc).isoformat(), request=self.request_id,
                      stage='runner_shutdown', runner=runner, pid=os.getpid())
        print(f'정지 요청 {self.request_id} · {runner} ROS 종료 완료', flush=True)
        try:
            with self.path.with_name('real-runner.jsonl').open('a', encoding='utf-8') as stream:
                print(json.dumps(record), file=stream)
        except OSError as error:
            print(f'실행기 종료 기록 실패 · {error}', file=sys.stderr)
