#!/usr/bin/env python3

import re
import struct
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
VECTORS = ROOT / "sim" / "phase_f_vectors.svh"
EPSILON = struct.unpack("<f", struct.pack("<I", 0x358637BD))[0]


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def from_bits(value):
    return struct.unpack("<f", struct.pack("<I", value))[0]


def add(lhs, rhs):
    return f32(lhs + rhs)


def sub(lhs, rhs):
    return f32(lhs - rhs)


def mul(lhs, rhs):
    return f32(lhs * rhs)


def dot3(lhs, rhs):
    return add(add(mul(lhs[2], rhs[2]), mul(lhs[1], rhs[1])),
               mul(lhs[0], rhs[0]))


def parse_vectors():
    text = VECTORS.read_text(encoding="ascii")
    count = int(re.search(r"PHASE_F_VECTOR_COUNT = (\d+)", text).group(1))
    obbs = [[0] * 15 for _ in range(count)]
    aabbs = [[0] * 6 for _ in range(count)]
    expected = [False] * count
    for pair, word, value in re.findall(
            r"vector_obb\[(\d+)\]\[(\d+)\] = 32'h([0-9a-f]+)", text):
        obbs[int(pair)][int(word)] = int(value, 16)
    for pair, word, value in re.findall(
            r"vector_aabb\[(\d+)\]\[(\d+)\] = 32'h([0-9a-f]+)", text):
        aabbs[int(pair)][int(word)] = int(value, 16)
    for pair, value in re.findall(
            r"vector_expected\[(\d+)\] = 1'b([01])", text):
        expected[int(pair)] = value == "1"
    return obbs, aabbs, expected


def robocore(obb_bits, aabb_bits):
    obb = [from_bits(value) for value in obb_bits]
    aabb = [from_bits(value) for value in aabb_bits]
    u = [obb[row * 3:(row + 1) * 3] for row in range(3)]
    center = obb[9:12]
    obb_extent = obb[12:15]
    aabb_center = aabb[0:3]
    aabb_extent = aabb[3:6]
    delta = [sub(aabb_center[axis], center[axis]) for axis in range(3)]
    translation = [dot3(u[row], delta) for row in range(3)]
    matrix = [[u[column][row] for column in range(3)] for row in range(3)]
    absolute = [[add(abs(matrix[row][column]), EPSILON)
                 for column in range(3)] for row in range(3)]

    box_tests = 0

    def test_a(axis):
        lhs = abs(translation[axis])
        projection = dot3(absolute[axis], aabb_extent)
        return lhs > add(obb_extent[axis], projection)

    def test_b(axis):
        lhs = abs(add(add(mul(matrix[2][axis], translation[2]),
                          mul(matrix[1][axis], translation[1])),
                      mul(matrix[0][axis], translation[0])))
        projection = add(add(mul(absolute[2][axis], obb_extent[2]),
                             mul(absolute[1][axis], obb_extent[1])),
                         mul(absolute[0][axis], obb_extent[0]))
        return lhs > add(aabb_extent[axis], projection)

    for kind, axis in (("a", 0), ("b", 0), ("a", 1),
                       ("a", 2), ("b", 1), ("b", 2)):
        box_tests += 1
        if (test_a(axis) if kind == "a" else test_b(axis)):
            return False, 1, box_tests, 0

    edge_tests = 0
    for axis_a in range(3):
        for axis_b in range(3):
            next_a = (axis_a + 1) % 3
            other_a = (axis_a + 2) % 3
            next_b = (axis_b + 1) % 3
            other_b = (axis_b + 2) % 3
            lhs = abs(sub(mul(translation[other_a], matrix[next_a][axis_b]),
                          mul(translation[next_a], matrix[other_a][axis_b])))
            rhs = add(mul(obb_extent[next_a], absolute[other_a][axis_b]),
                      mul(obb_extent[other_a], absolute[next_a][axis_b]))
            rhs = add(rhs,
                      mul(aabb_extent[next_b], absolute[axis_a][other_b]))
            rhs = add(rhs,
                      mul(aabb_extent[other_b], absolute[axis_a][next_b]))
            edge_tests += 1
            if lhs > rhs:
                # RoboGPU only emits RET1..RET14. A separation on the final
                # axis is useful work, but it is not an early return.
                return False, int(edge_tests < 9), box_tests, edge_tests
    return True, 0, box_tests, edge_tests


def main():
    obbs, aabbs, expected = parse_vectors()
    box_returns = 0
    edge_returns = 0
    overlaps = 0
    for pair, (obb, aabb, golden) in enumerate(zip(obbs, aabbs, expected)):
        actual, early, box_tests, edge_tests = robocore(obb, aabb)
        if actual != golden:
            raise RuntimeError(
                f"pair {pair}: expected overlap={int(golden)}, "
                f"RoboCore={int(actual)}")
        if golden:
            if early != 0 or box_tests != 6 or edge_tests != 9:
                raise RuntimeError(f"pair {pair}: invalid overlap counters")
            overlaps += 1
        elif box_tests < 6:
            box_returns += 1
        else:
            edge_returns += 1
    print(f"RoboCore schedule PASS: {len(expected)} vectors, "
          f"{overlaps} overlaps, {box_returns} box-normal returns, "
          f"{edge_returns} edge-edge returns")


if __name__ == "__main__":
    main()
