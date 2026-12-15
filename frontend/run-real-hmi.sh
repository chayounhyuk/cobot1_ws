#!/usr/bin/env bash
# Run from the operator's graphical desktop. Never restart a running stop service.
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source "$HOME/ws_cobot_pjt/ws_dsr/install/local_setup.bash"
export ROS_DOMAIN_ID=30
set -u

if [[ -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
    echo '데스크톱 터미널에서 실행해 주세요.' >&2
    exit 1
fi
if pgrep -u "$UID" -f 'python3(\.[0-9]+)? [^ ]*pyqt/hmi\.py --mode real( |$)' >/dev/null; then
    echo 'REAL PyQt 창이 이미 열려 있습니다. 갱신하려면 해당 창을 닫고 다시 실행해 주세요.' >&2
    exit 1
fi

# Return 1 only for a refused connection. Timeouts and access errors are not free ports.
listening() {
    python3 - "$1" <<'PY'
import socket, sys
try:
    with socket.create_connection(('127.0.0.1', int(sys.argv[1])), timeout=2):
        pass
except ConnectionRefusedError:
    sys.exit(1)
except OSError as error:
    print(error, file=sys.stderr)
    sys.exit(2)
PY
}

check_status() {
    curl --noproxy '*' -fs --max-time 3 "http://127.0.0.1:$1" | python3 -c '
import json, sys
try:
    data = json.load(sys.stdin)
except ValueError:
    sys.exit(1)
if not isinstance(data, dict) or not isinstance(data.get("equipment"), dict):
    sys.exit(1)
print("ready =", data.get("ready"), " / pcAuthority =", data.get("pcAuthority"))'
}

await_status() {
    for attempt in {1..40}; do
        kill -0 "$2" 2>/dev/null || return 1
        if check_status "$1"; then return 0; fi
        sleep 0.25
    done
    return 1
}

if listening 8768; then
    if ! check_status 8768/status; then
        echo '8768 브리지 버전 또는 응답 미확인. 기존 정지 경로를 유지합니다. 현장에서 장비 정지와 대체 정지 수단을 확인한 뒤 구버전 브리지를 종료하고 다시 실행하세요.' >&2
        exit 1
    fi
else
    [[ $? == 1 ]] || exit 1
    # hmi_bridge 패키지: cd ws_cobot1 && colcon build --symlink-install --packages-select hmi_bridge
    if [[ ! -f ../ws_cobot1/install/local_setup.bash ]]; then
        echo 'ws_cobot1 빌드 필요: cd ../ws_cobot1 && colcon build --symlink-install --packages-select hmi_bridge' >&2
        exit 1
    fi
    set +u; source ../ws_cobot1/install/local_setup.bash; set -u
    ROBOT_KITCHEN_DATA="$PWD/.data" ros2 run hmi_bridge real_stop_bridge &
    bridge=$!
    echo "브리지 시작 PID $bridge"
    await_status 8768/status "$bridge" || { echo '브리지 기동 미확인' >&2; exit 1; }
fi

if listening 5189; then
    check_status 5189/api/doosan-real-stop/status || { echo '5189 서버의 REAL 프록시 응답 미확인' >&2; exit 1; }
else
    [[ $? == 1 ]] || exit 1
    node_bin="$HOME/.local/share/robot-kitchen/node"
    if [[ ! -x "$node_bin" ]]; then node_bin=$(command -v node); fi
    VITE_DOOSAN_REAL_STOP=1 VITE_DOOSAN_VIRTUAL=0 KITCHEN_DB_PATH=.data/robot-kitchen-real-test.sqlite \
        "$node_bin" node_modules/vite/bin/vite.js --host 127.0.0.1 --port 5189 --strictPort &
    server=$!
    echo "5189 서버 시작 PID $server"
    await_status 5189/api/doosan-real-stop/status "$server" || { echo '5189 서버 기동 미확인' >&2; exit 1; }
fi

echo 'REAL PyQt 실행 · 사용 중 이 터미널을 열어 두세요. 창을 닫아도 브리지와 서버를 자동 종료하지 않습니다.'
./run-hmi.sh real
