"""HMI 실행 데이터 위치 (정지 감사 로그, 브리지 로그).

PyQt HMI 와 웹 서버가 같은 폴더(frontend/.data)를 읽으므로 브리지도 같은 곳에 쓴다.
- 환경변수 ROBOT_KITCHEN_DATA 가 있으면 그 경로
- 없으면 소스 위치에서 저장소 루트를 찾아 frontend/.data (colcon --symlink-install 기준)
"""
import os
from pathlib import Path


def repo_root():
    for parent in Path(__file__).resolve().parents:
        if (parent / 'frontend' / 'package.json').is_file():
            return parent
    return None


def data_dir():
    env = os.environ.get('ROBOT_KITCHEN_DATA')
    if env:
        return Path(env)
    root = repo_root()
    return root / 'frontend' / '.data' if root else Path.home() / '.robot-kitchen'
