#!/usr/bin/env python3
"""Generate the SystemVerilog trace oracle from RoboGPU source sequences."""

import argparse
from pathlib import Path

from robogpu_source_sequences import load_source_sequences


OUTPUT = Path(__file__).resolve().parents[1] / "sim" / \
    "robogpu_source_traces.svh"


def render():
    tta, robocore_full, robocore_early = load_source_sequences()
    lines = [
        "// Generated from RoboGPU/src/cuda-sim/vulkan_ray_tracing.cc.",
        "// Regenerate with hw/tools/generate_robogpu_source_traces.py.",
        f"localparam integer SOURCE_TTA_TRACE_COUNT = {len(tta)};",
        "",
        "function automatic [4:0] expected_source_tta_type(input integer index);",
        "    begin",
        "        case (index)",
    ]
    lines += [f"            {index}: expected_source_tta_type = 5'd{op};"
              for index, op in enumerate(tta)]
    lines += [
        "            default: expected_source_tta_type = 5'd0;",
        "        endcase",
        "    end",
        "endfunction",
        "",
        "function automatic [4:0] expected_source_robocore_type(",
        "    input integer return_axis, input integer index);",
        "    begin",
        "        expected_source_robocore_type = 5'd0;",
        "        case (return_axis)",
    ]
    sequences = dict(robocore_early)
    sequences[15] = robocore_full
    for axis in range(1, 16):
        lines.append(f"            {axis}: case (index)")
        lines += [
            f"                {index}: expected_source_robocore_type = 5'd{op};"
            for index, op in enumerate(sequences[axis])]
        lines += ["                default: expected_source_robocore_type = 5'd0;",
                  "            endcase"]
    lines += ["            default: begin end", "        endcase", "    end",
              "endfunction", ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    generated = render()
    if args.check:
        if not OUTPUT.exists() or OUTPUT.read_text(encoding="ascii") != generated:
            raise SystemExit(f"stale generated source trace: {OUTPUT}")
        print("RoboGPU-generated RTL trace oracle PASS")
    else:
        OUTPUT.write_text(generated, encoding="ascii")
        print(f"generated source trace oracle at {OUTPUT}")


if __name__ == "__main__":
    main()
