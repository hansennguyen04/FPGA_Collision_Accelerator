#!/usr/bin/env python3

import re

from robogpu_source_sequences import load_source_sequences
import verify_sact_microcode


ROOT = verify_sact_microcode.ROOT
DESTINATIONS = ROOT / "srcs" / "collision_common" / "op_destination_table.sv"
PROGRAM = ROOT / "srcs" / "collision_common" / "tta_program_table.sv"

RT_VEC_SUB = 1
RT_VEC_CMP = 6
RT_CROSS = 8
RT_DOT = 9
RT_RAY_XFORM = 13

EXPECTED_OPERATIONS = list(load_source_sequences()[0])


def run_tta(instructions, obb, aabb):
    registers = [0] * 64
    registers[:15] = obb
    registers[15:21] = aabb
    for row in range(3):
        for column in range(3):
            registers[27 + row * 3 + column] = obb[column * 3 + row]
    registers[45] = 0x358637BD

    separated = False
    comparisons = 0
    for pc in range(208):
        op, dst, src_a, src_b, check = instructions[pc]
        if op == 0:
            break
        if op == 1:
            registers[dst] = registers[src_a] & 0x7FFFFFFF
        elif op == 2:
            registers[dst] = verify_sact_microcode.fp_binary(
                registers[src_a], registers[src_b], lambda a, b: a + b)
        elif op == 3:
            registers[dst] = verify_sact_microcode.fp_binary(
                registers[src_a], registers[src_b], lambda a, b: a - b)
        elif op == 4:
            registers[dst] = verify_sact_microcode.fp_binary(
                registers[src_a], registers[src_b], lambda a, b: a * b)
        elif op == 5:
            comparisons += 1
            greater = (verify_sact_microcode.bits_to_float(registers[src_a]) >
                       verify_sact_microcode.bits_to_float(registers[src_b]))
            separated = separated or (check and greater)
    if comparisons != 15:
        raise RuntimeError(f"expected 15 comparisons, executed {comparisons}")
    return not separated


def verify_tables(instructions):
    destination_pattern = re.compile(
        r"8'd(\d+): destination = 6'd(\d+);")
    destinations = {
        int(pc): int(dst)
        for pc, dst in destination_pattern.findall(
            DESTINATIONS.read_text(encoding="ascii"))
    }
    for pc, (_, expected, _, _, _) in instructions.items():
        if destinations.get(pc) != expected:
            raise RuntimeError(f"destination mismatch at primitive PC {pc}")

    pattern = re.compile(
        r"6'd(\d+): begin operation_type = 5'd(\d+); "
        r"primitive_first = 8'd(\d+); primitive_last = 8'd(\d+); "
        r"destination_type = 5'd(\d+);")
    entries = [tuple(map(int, match)) for match in pattern.findall(
        PROGRAM.read_text(encoding="ascii"))]
    if [entry[0] for entry in entries] != list(range(44)):
        raise RuntimeError("TTA table does not contain operation PCs 0..43")
    if [entry[1] for entry in entries] != EXPECTED_OPERATIONS:
        raise RuntimeError("TTA operation sequence differs from RoboGPU")
    for index, entry in enumerate(entries):
        expected_destination = (EXPECTED_OPERATIONS[index + 1]
                                if index + 1 < 44 else 0)
        if entry[4] != expected_destination:
            raise RuntimeError(f"operation {index} destination mismatch")
        if index == 0 and entry[2] != 0:
            raise RuntimeError("first primitive is not zero")
        if index and entry[2] != entries[index - 1][3] + 1:
            raise RuntimeError(f"primitive gap before operation {index}")
    if entries[-1][3] != 206:
        raise RuntimeError("last collision primitive is not PC 206")
    return len(entries)


def main():
    instructions = verify_sact_microcode.load_microcode()
    uop_count = verify_tables(instructions)
    obbs, aabbs, expected = verify_sact_microcode.load_vectors()
    actual = [run_tta(instructions, obb, aabb)
              for obb, aabb in zip(obbs, aabbs)]
    mismatches = [i for i in range(len(actual))
                  if actual[i] != expected[i]]
    if mismatches:
        raise SystemExit(f"TTA program mismatches at vectors {mismatches}")
    transitions = sum(lhs != rhs for lhs, rhs in zip(
        EXPECTED_OPERATIONS, EXPECTED_OPERATIONS[1:]))
    print(f"TTA operation program PASS: {uop_count} source operations, "
          f"{len(EXPECTED_OPERATIONS)} operation dispatches, "
          f"{transitions} interconnect transitions, "
          f"{len(actual)} vectors, {sum(actual)} overlaps, "
          "all 15 axes evaluated")


if __name__ == "__main__":
    main()
