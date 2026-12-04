#!/usr/bin/env python3

import re
from pathlib import Path

from robogpu_source_sequences import load_source_sequences
import verify_tta_program


ACCELERATOR_ROOT = Path(__file__).resolve().parents[3]
ROBOGPU = ACCELERATOR_ROOT / "RoboGPU" / "src"
SEQUENCES = ROBOGPU / "cuda-sim" / "vulkan_ray_tracing.cc"
ENUMS = ROBOGPU / "abstract_hardware_model.h"
UNITS = ROBOGPU / "gpgpu-sim" / "rt_func_units.cc"


def operation_names(block, queue):
    pattern = rf"{queue}\.push\(RTFuncInsnType::(RT_[A-Z0-9_]+)\);"
    return re.findall(pattern, block)


def main():
    source = SEQUENCES.read_text(encoding="utf-8")

    tta_anchor = (
        "ray_box_ops.push(RTFuncInsnType::RT_VEC_SUB);\n"
        "                    ray_box_ops.push("
        "RTFuncInsnType::RT_RAY_XFORM_FUNC_OP);")
    tta_start = source.index(tta_anchor)
    tta_end = source.index(
        "rt_op_sequences[(int)TransactionType::BVH_INTERNAL_NODE] = "
        "ray_box_ops;", tta_start)
    tta_names = [name for name in operation_names(
        source[tta_start:tta_end], "ray_box_ops") if name != "RT_RETURN"]
    name_to_code = {
        "RT_VEC_SUB": 1, "RT_VEC_CMP": 6, "RT_CROSS": 8,
        "RT_DOT": 9, "RT_RAY_XFORM_FUNC_OP": 13,
    }
    tta_codes = [name_to_code[name] for name in tta_names]
    source_tta, source_robo, source_early = load_source_sequences()
    if tuple(tta_codes) != source_tta:
        raise RuntimeError("independent RoboGPU TTA source parsers disagree")
    if tta_codes != verify_tta_program.EXPECTED_OPERATIONS:
        raise RuntimeError("generated TTA schedule differs from RoboGPU source")

    robo_start = source.index("// Pre-Processing", tta_end)
    robo_end = source.index("if (predicate_return)", robo_start)
    robo_names = operation_names(source[robo_start:robo_end], "collision_ops")
    expected_robo = ["RT_OP_CLUSTER_C"] + ["RT_OP_CLUSTER_A"] * 6 + \
        ["RT_OP_CLUSTER_B"] * 9
    if robo_names != expected_robo:
        raise RuntimeError("RoboCore cluster schedule differs from RoboGPU source")
    if tuple([17] + [15] * 6 + [16] * 9) != source_robo:
        raise RuntimeError("independent RoboGPU RoboCore source parsers disagree")
    for axis, trace in source_early.items():
        if trace != source_robo[:axis + 1] + (14,):
            raise RuntimeError(f"RoboCore RET{axis} trace differs from source")

    enum_text = ENUMS.read_text(encoding="utf-8")
    for name, code in {**name_to_code, "RT_RETURN": 14,
                       "RT_OP_CLUSTER_A": 15, "RT_OP_CLUSTER_B": 16,
                       "RT_OP_CLUSTER_C": 17}.items():
        enum_block = enum_text[enum_text.index("enum RTFuncInsnType"):
                               enum_text.index("RT_MAX_INSN_TYPE")]
        names = re.findall(r"\b(RT_[A-Z0-9_]+)\b", enum_block)
        if names.index(name) != code:
            raise RuntimeError(f"RoboGPU opcode changed: {name}")

    unit_text = UNITS.read_text(encoding="utf-8")
    if "static_cast<unsigned>(next_op) == op_unit_id" not in unit_text:
        raise RuntimeError("RoboGPU same-unit interconnect bypass rule missing")
    axis15 = source[source.index("CollisionResult::AXIS15_CLEAR"):]
    if "TransactionType::BVH_INTERNAL_NODE" not in axis15[:500]:
        raise RuntimeError("RoboGPU axis-15 normal-completion mapping changed")

    print("RoboGPU source contract PASS: 44 TTA operations, C+A*6+B*9 "
          "RoboCore stages, RET1..RET14 traces, enum opcodes, bypass rule, "
          "and axis-15 mapping")


if __name__ == "__main__":
    main()
