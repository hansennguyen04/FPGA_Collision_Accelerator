#!/usr/bin/env bash
set -euo pipefail

SCRIPT_PATH=$(realpath "$0")
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR="$ROOT_DIR/build/sim"
VIVADO_BIN=${VIVADO_BIN:-/home/Vivado/2024.1/bin}
cd "$BUILD_DIR"
if [[ ${1:-} != "--simulate" ]]; then
    "$VIVADO_BIN/xvlog" --sv \
        "$ROOT_DIR/hw/srcs/collision_common/robogpu_op_pipeline.sv" \
        "$ROOT_DIR/hw/srcs/collision_common/robogpu_tta_function_unit.sv" \
        "$ROOT_DIR/hw/srcs/collision_common/robogpu_robocore_function_unit.sv" \
        "$ROOT_DIR/hw/srcs/collision_common/robogpu_spatial_scheduler.sv" \
        "$ROOT_DIR/hw/srcs/collision_common/robogpu_rt_scheduler.sv" \
        "$ROOT_DIR/hw/sim/robogpu_spatial_scheduler_tb.sv"
    "$VIVADO_BIN/xelab" -debug typical -top robogpu_spatial_scheduler_tb \
        -snapshot robogpu_spatial_scheduler_tb
    exec "$SCRIPT_PATH" --simulate
fi

for attempt in 1 2 3 4 5 6; do
    rm -f /tmp/robogpu_rtl_tta.csv /tmp/robogpu_rtl_robocore.csv \
        /tmp/robogpu_spatial_tta_ops.csv \
        /tmp/robogpu_spatial_robocore_ops.csv
    set +e
    "$VIVADO_BIN/xsim" robogpu_spatial_scheduler_tb -runall
    xsim_status=$?
    set -e
    if [[ $xsim_status == 0 && -s /tmp/robogpu_rtl_tta.csv && \
          -s /tmp/robogpu_rtl_robocore.csv && \
          -s /tmp/robogpu_spatial_tta_ops.csv && \
          -s /tmp/robogpu_spatial_robocore_ops.csv ]]; then
        break
    fi
    if [[ $attempt == 6 ]]; then
        echo "XSim did not produce spatial scheduler traces" >&2
        exit 1
    fi
    sleep 10
done
python3 "$ROOT_DIR/hw/tools/verify_spatial_traces.py"
