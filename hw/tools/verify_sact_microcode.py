#!/usr/bin/env python3

import re
import struct
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MICROCODE = ROOT / "srcs" / "collision_common" / "sact_microcode.svh"
VECTORS = ROOT / "sim" / "phase_f_vectors.svh"


def bits_to_float(value):
    return struct.unpack("<f", struct.pack("<I", value))[0]


def float_to_bits(value):
    return struct.unpack("<I", struct.pack("<f", value))[0]


def fp_binary(lhs_bits, rhs_bits, operation):
    lhs = bits_to_float(lhs_bits)
    rhs = bits_to_float(rhs_bits)
    return float_to_bits(operation(lhs, rhs))


def load_microcode():
    pattern = re.compile(
        r"8'd(\d+):.*micro_op = 3'd(\d+);.*micro_dst = 6'd(\d+); "
        r"micro_src_a = 6'd(\d+);.*micro_src_b = 6'd(\d+);.*"
        r"micro_check_separation = 1'b([01])")
    instructions = {}
    for line in MICROCODE.read_text(encoding="ascii").splitlines():
        match = pattern.search(line)
        if match:
            pc, op, dst, src_a, src_b, check = map(int, match.groups())
            instructions[pc] = (op, dst, src_a, src_b, check)
    if len(instructions) != 208:
        raise RuntimeError(f"expected 208 instructions, found {len(instructions)}")
    return instructions


def load_vectors():
    text = VECTORS.read_text(encoding="ascii")
    count_match = re.search(r"PHASE_F_VECTOR_COUNT = (\d+)", text)
    if count_match is None:
        raise RuntimeError("PHASE_F_VECTOR_COUNT is missing")
    count = int(count_match.group(1))
    obbs = [[0] * 15 for _ in range(count)]
    aabbs = [[0] * 6 for _ in range(count)]
    expected = [False] * count
    word_pattern = re.compile(
        r"vector_(obb|aabb)\[(\d+)\]\[(\d+)\] = 32'h([0-9a-f]+)")
    expected_pattern = re.compile(r"vector_expected\[(\d+)\] = 1'b([01])")
    for line in text.splitlines():
        match = word_pattern.search(line)
        if match:
            kind, pair, word, value = match.groups()
            target = obbs if kind == "obb" else aabbs
            target[int(pair)][int(word)] = int(value, 16)
        match = expected_pattern.search(line)
        if match:
            expected[int(match.group(1))] = match.group(2) == "1"
    return obbs, aabbs, expected


def run_sact(instructions, obb, aabb):
    registers = [0] * 64
    registers[:15] = obb
    registers[15:21] = aabb
    for row in range(3):
        for column in range(3):
            registers[27 + row * 3 + column] = obb[column * 3 + row]
    registers[45] = 0x358637BD

    pc = 0
    while True:
        op, dst, src_a, src_b, check = instructions[pc]
        if op == 0:
            return True
        if op == 1:
            registers[dst] = registers[src_a] & 0x7FFFFFFF
        elif op == 2:
            registers[dst] = fp_binary(
                registers[src_a], registers[src_b], lambda a, b: a + b)
        elif op == 3:
            registers[dst] = fp_binary(
                registers[src_a], registers[src_b], lambda a, b: a - b)
        elif op == 4:
            registers[dst] = fp_binary(
                registers[src_a], registers[src_b], lambda a, b: a * b)
        elif op == 5:
            separated = (bits_to_float(registers[src_a]) >
                         bits_to_float(registers[src_b]))
            if check and separated:
                return False
        else:
            raise RuntimeError(f"unknown operation {op} at PC {pc}")
        pc += 1


def main():
    instructions = load_microcode()
    obbs, aabbs, expected = load_vectors()
    actual = [run_sact(instructions, obb, aabb)
              for obb, aabb in zip(obbs, aabbs)]
    mismatches = [i for i in range(len(actual))
                  if actual[i] != expected[i]]
    if mismatches:
        raise SystemExit(f"SACT microcode mismatches at vectors {mismatches}")
    print(f"Phase F microcode PASS: {len(actual)} vectors, "
          f"{sum(actual)} overlaps")


if __name__ == "__main__":
    main()
