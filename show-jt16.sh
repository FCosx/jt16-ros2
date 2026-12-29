#!/bin/bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
source ./jt16-env.sh
export QT_QPA_PLATFORM=xcb
default_port=/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller_CZCKb114J19-if00-port0
export JT16_PORT="${JT16_PORT:-$default_port}"
if [[ ! -r "$JT16_PORT" ]]; then echo "无法读取数据口，请检查接线、设备 ID 和 dialout 权限 $JT16_PORT" >&2; exit 1; fi
if fuser "$JT16_PORT" >/dev/null 2>&1; then echo '数据串口已占用，请先关闭正在运行的程序' >&2; exit 1; fi
if [[ "${1:-}" == "--10hz" ]]; then
    /usr/bin/python3 -B -u jt16_10hz.py
fi
/usr/bin/python3 -u jt16_cloud.py &
driver=$!
/usr/bin/python3 -u jt16_gyro_bias.py &
bias=$!
/usr/bin/python3 -u jt16_imu_panel.py &
panel=$!
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -B -u jt16_filter.py &
filter_pid=$!
viewer=""
cleanup() {
    kill -TERM "$filter_pid" 2>/dev/null || true
    kill -INT "$driver" 2>/dev/null || true
    kill -INT "$bias" 2>/dev/null || true
    kill -INT "$panel" 2>/dev/null || true
    if [[ -n "$viewer" ]]; then kill -TERM "$viewer" 2>/dev/null || true; fi
    wait || true
}
trap cleanup EXIT
trap 'exit 0' INT TERM
rviz2 -d "$PWD/JT16-filter.rviz" &
viewer=$!
wait -n "$driver" "$bias" "$panel" "$filter_pid" "$viewer"
