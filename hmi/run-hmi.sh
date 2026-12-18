#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
if [[ "${1:-}" == "" || "$1" == "mock" ]]; then
  if ! curl -fsS --max-time 2 http://127.0.0.1:5173/api/kitchen/operator >/dev/null 2>&1; then
    node_bin=$(command -v node || true)
    if [[ -z "$node_bin" ]]; then node_bin="$HOME/.local/share/robot-kitchen/node"; fi
    if [[ ! -x "$node_bin" || ! -f node_modules/vite/bin/vite.js ]]; then
      echo 'Node.js 22.14 이상과 npm ci 설치가 필요합니다.' >&2
      exit 1
    fi
    VITE_DOOSAN_REAL_STOP=0 VITE_DOOSAN_VIRTUAL=0 "$node_bin" node_modules/vite/bin/vite.js --host 127.0.0.1 --port 5173 --strictPort &
    server=$!
    trap 'kill "$server" 2>/dev/null || true' EXIT
    for attempt in {1..50}; do
      kill -0 "$server" || exit 1
      if curl -fsS --max-time 1 http://127.0.0.1:5173/api/kitchen/operator >/dev/null 2>&1; then break; fi
      sleep 0.2
    done
  fi
fi
/usr/bin/python3 desktop/hmi.py --mode "${1:-mock}"
