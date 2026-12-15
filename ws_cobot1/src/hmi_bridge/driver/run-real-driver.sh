#!/usr/bin/env bash
# No arguments: validate the launch environment without starting any ROS node.
set -eo pipefail
cd "$(dirname "$0")"
case "${1:---check}" in
  --check|--start) ;;
  *) echo '사용법: ./run-real-driver.sh [--check|--start]' >&2; exit 2 ;;
esac
[[ $# -le 1 ]] || exit 2
overlay="$(cd ../../../.. && pwd)/frontend/.data/authority-overlay/install"
source "$HOME/ws_cobot_pjt/ws_dsr/install/setup.bash"
source "$overlay/local_setup.bash"
export ROS_DOMAIN_ID=30
for pkg in dsr_controller2 dsr_hardware2; do
    prefix=$(ros2 pkg prefix "$pkg")
    if [[ "$prefix" != "$overlay/$pkg" || ! -r "$prefix/lib/lib$pkg.so" ]]; then
        echo "$pkg 제어권 빌드 확인 실패 · 기동 취소" >&2
        exit 1
    fi
    echo "$pkg 선택 경로 $prefix"
done
controller="$overlay/dsr_controller2/lib/libdsr_controller2.so"
hardware="$overlay/dsr_hardware2/lib/libdsr_hardware2.so"
deps=$(ldd "$controller")
if [[ "$deps" == *"not found"* || "$deps" != *"libdsr_hardware2.so => $hardware "* ]] ||
   ! grep -aFq '~/pc_authority' "$controller"; then
    echo '제어권 토픽 또는 라이브러리 연결 확인 실패 · 기동 취소' >&2
    exit 1
fi
ros2 pkg prefix m0609_rg2_bringup >/dev/null
if [[ ${1:-} != --start ]]; then
    echo '제어권 빌드 선택 확인 · 실기 드라이버 미기동'
    exit 0
fi
if pgrep -x ros2_control_no >/dev/null || pgrep -f '[r]os2 launch m0609_rg2_bringup bringup.launch.py' >/dev/null; then
    echo '기존 드라이버 또는 launch 실행 중 · 중복 기동 취소' >&2
    exit 1
fi
echo 'M0609 REAL 기동 · 제어권 요청, 서보 ON, 자동 모드 전환 가능'
exec ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 port:=12345 model:=m0609 run_assembly:=false
