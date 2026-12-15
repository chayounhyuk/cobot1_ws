#!/usr/bin/env bash
# Read-only snapshot. No controller startup, service commands or authority requests.
cd "$(dirname "$0")/../../../../frontend" || exit 1  # runtime data lives in frontend/.data
export ROS_DOMAIN_ID=30 TZ=Asia/Seoul
date '+%F %T KST'
overlay="$PWD/.data/authority-overlay/install"
drivers=$(pgrep -x ros2_control_no || true)
if [[ -z "$drivers" ]]; then echo '드라이버 PID 미확인'; fi
for pid in $drivers; do
    echo "driver PID $pid"
    for pkg in dsr_controller2 dsr_hardware2; do
        lib=$(awk -v file="/lib$pkg.so" 'index($6,file) { print $6; exit }' "/proc/$pid/maps")
        case "$lib" in
            "$overlay"/*) echo "$pkg · 제어권 발행 빌드 확인" ;;
            "") echo "$pkg · 경로 미확인" ;;
            *) echo "$pkg · 별도 제어권 빌드 미적용 ($lib)" ;;
        esac
    done
done
python3 - <<'PY'
from datetime import datetime
from http.client import HTTPConnection, HTTPException
import json
import sqlite3

for port, path in [(8768, '/status'), (5189, '/api/doosan-real-stop/status')]:
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.request('GET', path)
        response = conn.getresponse()
        if response.status != 200:
            print(port, '미확인 HTTP', response.status)
            continue
        data = json.load(response)
        if not isinstance(data, dict):
            raise ValueError()
        print(datetime.now().strftime('%T'), port, {k: data.get(k, '키 없음') for k in
              ('ready', 'disconnected', 'pcAuthority', 'gripperStopReady')})
        values = data.get('telemetry', {}).get('values', {})
        eq = data.get('equipment', {})
        print('HOME 조회', dict(joints=len(data.get('joints') or []), state=values.get('state'),
                               mode=values.get('mode'), speed=eq.get('speed'), paused=eq.get('paused'),
                               pending=bool(eq.get('target')), tokenAvailable=bool(eq.get('token')),
                               reason=eq.get('reason'), restarted=bool(data.get('restarted'))))
    except (OSError, HTTPException, ValueError) as error:
        print(port, '미확인', type(error).__name__)
    finally:
        conn.close()
try:
    db = sqlite3.connect('file:.data/pyqt-events.sqlite?mode=ro', uri=True)
    row = db.execute("SELECT stamp,detail FROM events WHERE detail LIKE '제어권 %' ORDER BY id DESC LIMIT 1").fetchone()
    print('PyQt 마지막 변경 이력', row or '없음')
    for row in db.execute("SELECT stamp,detail FROM events WHERE detail LIKE '%HOME%' ORDER BY id DESC LIMIT 3"):
        print('PyQt HOME 이력', row)
except sqlite3.Error:
    print('PyQt 이력 미확인')
PY

source "$overlay/setup.bash" || exit 1
export ROS_DOMAIN_ID=30
echo 'ROS 제어권 토픽 조회 중 (최대 6초)'
value=$(timeout -k 1s 5s ros2 topic echo /dsr01/dsr_controller2/pc_authority std_msgs/msg/Int8 \
    --no-daemon --once --field data --qos-reliability best_effort 2>/dev/null | grep -Ex -- '-1|0|1')
echo "$(date +%T) pc_authority = ${value:-미확인}"
timeout -k 1s 5s ros2 node list --no-daemon --spin-time 2 2>/dev/null |
    grep -E '^/dsr01/(dsr_controller2|controller_manager)$' || echo 'ROS 노드 미확인'
echo '조회 완료'
