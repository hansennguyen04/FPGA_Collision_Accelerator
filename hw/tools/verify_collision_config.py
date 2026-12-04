#!/usr/bin/env python3

import re
from pathlib import Path


HW_ROOT = Path(__file__).resolve().parents[1]
CONFIG = HW_ROOT / "collision_comparison_config.mk"
ACCELERATOR_ROOT = Path(__file__).resolve().parents[3]
ROBOGPU_CONFIG = ACCELERATOR_ROOT / "collision_detection" / "gpgpusim.config"
FROZEN_TTA = ACCELERATOR_ROOT / "collision_detection" / \
    "robogpu_frozen_tta.options"
FROZEN_ROBOCORE = ACCELERATOR_ROOT / "collision_detection" / \
    "robogpu_frozen_robocore.options"
EXPECTED = {
    "TTA_FUNC_TYPE": 1,
    "TTA_ALLOW_RETURN": 0,
    "TTA_OPTIMIZE": 0,
    "TTA_NODE_CONFIGURATION": 8,
    "ROBOCORE_FUNC_TYPE": 0,
    "ROBOCORE_ALLOW_RETURN": 1,
    "ROBOCORE_RUN_PARALLEL": 0,
    "ROBOCORE_OPTIMIZE": 0,
    "ROBOCORE_NODE_CONFIGURATION": 8,
    "RT_MAX_WARPS": 4,
    "RT_FUNC_UNITS": 4,
    "RT_FUNC_BW": 2,
    "RT_INTERCONNECT_INITIATION": 1,
    "RT_INTERCONNECT_LATENCY": 1,
    "ARTY_FUNCTION_UNITS": 1,
    "ARTY_ACTIVE_CONTEXTS": 1,
    "ARTY_ADMISSION_BANDWIDTH": 1,
}

EXPECTED_LISTS = {
    "RT_OPERATION_LATENCIES":
        [1, 3, 4, 5, 2, 2, 1, 1, 12, 12, 11, 13, 37, 14, 1, 16, 16, 16],
    "RT_OPERATION_UNITS":
        [32, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    "RT_OPERATION_INITIATION":
        [1, 1, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
}


def main():
    text = CONFIG.read_text(encoding="ascii")
    values = {name: int(value) for name, value in re.findall(
        r"^(\w+)\s*:=\s*(\d+)\s*$", text,
        re.MULTILINE)}
    if values != EXPECTED:
        raise SystemExit(f"configuration mismatch: {values}")
    list_values = {name: [int(item) for item in value.split(",")]
                   for name, value in re.findall(
                       r"^(RT_OPERATION_\w+)\s*:=\s*([0-9,]+)\s*$",
                       text, re.MULTILINE)}
    if list_values != EXPECTED_LISTS:
        raise SystemExit(f"resource-list mismatch: {list_values}")

    source = ROBOGPU_CONFIG.read_text(encoding="ascii")
    source_lists = {
        "RT_OPERATION_LATENCIES": "gpgpu_rt_intersection_latency",
        "RT_OPERATION_UNITS": "gpgpu_rt_n_func_units",
        "RT_OPERATION_INITIATION": "gpgpu_rt_init_cycles",
    }
    for contract_name, source_name in source_lists.items():
        match = re.search(rf"^-{source_name}\s+([0-9,]+)$", source,
                          re.MULTILINE)
        actual = [int(item) for item in match.group(1).split(",")] if match else []
        if actual != EXPECTED_LISTS[contract_name]:
            raise SystemExit(f"RoboGPU {source_name} mismatch: {actual}")
    for option, expected in (("gpgpu_rt_func_units", 4),
                             ("gpgpu_rt_func_bw", 2),
                             ("gpgpu_rt_max_warps", 4)):
        match = re.search(rf"^-{option}\s+(\d+)$", source, re.MULTILINE)
        if not match or int(match.group(1)) != expected:
            raise SystemExit(f"RoboGPU {option} mismatch")

    frozen_expectations = {
        FROZEN_TTA: {"gpgpu_rt_func_type": 1,
                     "gpgpu_rt_func_allow_ret": 0,
                     "gpgpu_rt_func_optimize": 0},
        FROZEN_ROBOCORE: {"gpgpu_rt_func_type": 0,
                          "gpgpu_rt_func_allow_ret": 1,
                          "gpgpu_rt_func_optimize": 0,
                          "gpgpu_rt_func_run_parallel": 0},
    }
    for path, expected_options in frozen_expectations.items():
        override = path.read_text(encoding="ascii")
        for option, expected in expected_options.items():
            match = re.search(rf"^-{option}\s+(\d+)$", override,
                              re.MULTILINE)
            if not match or int(match.group(1)) != expected:
                raise SystemExit(f"{path.name}: {option} mismatch")
    print("Frozen comparison configuration PASS: TTA+ (1,0,0,8), "
          "RoboCore (0,1,0,0,8), four units, bandwidth two, exact latency/II; "
          "Arty scaled implementation one unit/one context")


if __name__ == "__main__":
    main()
