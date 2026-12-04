#!/usr/bin/env python3
"""Extract collision operation sequences from the checked RoboGPU source."""

import re
from pathlib import Path


ACCELERATOR_ROOT = Path(__file__).resolve().parents[3]
ROBOGPU_SOURCE = (ACCELERATOR_ROOT / "RoboGPU" / "src" / "cuda-sim" /
                  "vulkan_ray_tracing.cc")

OPCODES = {
    "RT_VEC_SUB": 1,
    "RT_VEC_CMP": 6,
    "RT_CROSS": 8,
    "RT_DOT": 9,
    "RT_RAY_XFORM_FUNC_OP": 13,
    "RT_RETURN": 14,
    "RT_OP_CLUSTER_A": 15,
    "RT_OP_CLUSTER_B": 16,
    "RT_OP_CLUSTER_C": 17,
}


def _pushes(block, queue):
    pattern = rf"{queue}\.push\(RTFuncInsnType::(RT_[A-Z0-9_]+)\);"
    return re.findall(pattern, block)


def load_source_sequences():
    source = ROBOGPU_SOURCE.read_text(encoding="utf-8")

    tta_anchor = (
        "ray_box_ops.push(RTFuncInsnType::RT_VEC_SUB);\n"
        "                    ray_box_ops.push("
        "RTFuncInsnType::RT_RAY_XFORM_FUNC_OP);")
    tta_start = source.index(tta_anchor)
    tta_end = source.index(
        "rt_op_sequences[(int)TransactionType::BVH_INTERNAL_NODE] = "
        "ray_box_ops;", tta_start)
    tta_names = [name for name in _pushes(source[tta_start:tta_end],
                                          "ray_box_ops")
                 if name != "RT_RETURN"]

    robo_start = source.index("// Pre-Processing", tta_end)
    predicate_start = source.index("if (predicate_return)", robo_start)
    robo_block = source[robo_start:predicate_start]
    current = []
    early_names = {}
    full_names = None
    for line in robo_block.splitlines():
        pushed = re.search(
            r"collision_ops\.push\(RTFuncInsnType::(RT_[A-Z0-9_]+)\);",
            line)
        if pushed:
            current.append(pushed.group(1))
        assigned = re.search(
            r"TransactionType::BVH_INTERNAL_NODE_RET(\d+)\]\s*=\s*"
            r"collision_ops;", line)
        if assigned:
            early_names[int(assigned.group(1))] = list(current)
        if ("TransactionType::BVH_INTERNAL_NODE] = collision_ops;" in
                line):
            full_names = list(current)

    return_end = source.index("break;", predicate_start)
    return_block = source[predicate_start:return_end]
    if not re.search(
            r"rt_op_sequences\[ret_type\]\.push\("
            r"RTFuncInsnType::RT_RETURN\);", return_block):
        raise RuntimeError("RoboGPU conditional RT_RETURN generation changed")
    if full_names is None or sorted(early_names) != list(range(1, 15)):
        raise RuntimeError("RoboGPU RoboCore return sequences are incomplete")

    tta = tuple(OPCODES[name] for name in tta_names)
    full = tuple(OPCODES[name] for name in full_names)
    early = {
        axis: tuple(OPCODES[name] for name in early_names[axis]) +
        (OPCODES["RT_RETURN"],)
        for axis in range(1, 15)
    }
    return tta, full, early


if __name__ == "__main__":
    tta_sequence, robocore_full, robocore_early = load_source_sequences()
    print(f"TTA+ source operations: {len(tta_sequence)}")
    print(f"RoboCore full operations: {len(robocore_full)}")
    print(f"RoboCore early traces: {len(robocore_early)}")
