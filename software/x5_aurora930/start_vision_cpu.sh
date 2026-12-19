#!/bin/bash
# Desktop entry for the verified OpenMV -> ONNX CPU pipeline. No credentials.
set -euo pipefail
cd /home/sunrise/x5_vision_20261102
exec 9>.vision_cpu.lock
if ! flock -n 9; then
    printf 'A CPU vision session is already running. Close its camera window first.\n'
    exit 1
fi
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/home/sunrise/.Xauthority}"
run_stamp=$(date -u +%Y%m%dT%H%M%SZ)
run_output="runs/desktop_cpu_${run_stamp}"
mkdir -p runs
printf 'Visible CPU detection. Q/Esc closes the camera window. Images are saved only with --record.\n'
.venv-vision-cpu-20261102/bin/python software/x5/run_vision_cpu.py \
    --model models/decoded_float.onnx \
    --port /dev/serial/by-id/usb-OpenMV_OpenMV_Virtual_Comm_Port_in_FS_Mode_335B34573233-if01 \
    --output "$run_output" --duration 1800 "$@" 2>&1 | tee "${run_output}.log"
