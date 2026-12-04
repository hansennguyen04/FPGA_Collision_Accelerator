#!/bin/bash
# hw/program_bit.sh <bitstream>: program an existing bitstream onto the Arty A7-100T.
set -euo pipefail

BIT="${1:?usage: program_bit.sh <bitstream.bit>}"
HW_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -f "$BIT" ]; then
    echo ">> [ERROR] Bitstream not found: $BIT"
    exit 1
fi

if ! command -v vivado &> /dev/null; then
    for base_dir in "/tools/Xilinx/Vivado" "/opt/Xilinx/Vivado" "$HOME/Xilinx/Vivado" "/home/Vivado"; do
        latest=$(ls -d "$base_dir"/* 2>/dev/null | grep -E '[0-9]+\.[0-9]+' | sort -V | tail -n 1 || true)
        if [ -n "$latest" ] && [ -f "$latest/settings64.sh" ]; then
            echo ">> [INFO] Using Vivado settings: $latest/settings64.sh"
            source "$latest/settings64.sh"
            break
        fi
    done
fi
command -v vivado &> /dev/null || { echo ">> [ERROR] vivado not found in PATH"; exit 1; }

vivado -mode batch -source "$HW_DIR/program.tcl" -notrace -nolog -nojournal -tclargs "$(realpath "$BIT")"
