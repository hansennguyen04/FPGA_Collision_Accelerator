#!/usr/bin/env python3
"""Differentially check both FPGA collision models against independent FP32 SAT."""

import math
import random

import verify_robocore_schedule
import verify_sact_microcode
import verify_tta_program


RANDOM_CASES = 5000
SEED = 0x260301517

# This valid orthonormal OBB exposed the former TTA+ B-axis register overwrite.
REGRESSION_OBB = [
    0x3EC7F034, 0xBF69BE60, 0x3DF0CF13, 0xBF349693, 0xBE5BDD9C,
    0x3F2CEC77, 0xBF176D44, 0xBEB185E1, 0xBF3A5A49, 0xBFC12C19,
    0x3FCA52D7, 0x3E2D3EF6, 0x3F4C2B5C, 0x3E195388, 0x3F137991,
]
REGRESSION_AABB = [
    0xC0186389, 0xBF5D41C7, 0x3F7C2C50, 0x3FC6E6F6, 0x3FDA43D4,
    0x3F7B7D28,
]


def f32(value):
    return verify_robocore_schedule.f32(value)


def bits(value):
    return verify_sact_microcode.float_to_bits(f32(value))


def add(lhs, rhs):
    return f32(lhs + rhs)


def sub(lhs, rhs):
    return f32(lhs - rhs)


def mul(lhs, rhs):
    return f32(lhs * rhs)


def dot(lhs, rhs):
    return add(add(mul(lhs[2], rhs[2]), mul(lhs[1], rhs[1])),
               mul(lhs[0], rhs[0]))


def sat_reference(obb_bits, aabb_bits):
    obb = [verify_robocore_schedule.from_bits(value) for value in obb_bits]
    aabb = [verify_robocore_schedule.from_bits(value) for value in aabb_bits]
    u = [obb[row * 3:(row + 1) * 3] for row in range(3)]
    matrix = [[u[column][row] for column in range(3)] for row in range(3)]
    obb_extent = obb[12:15]
    aabb_extent = aabb[3:6]
    delta = [sub(aabb[axis], obb[9 + axis]) for axis in range(3)]
    translation = [dot(u[row], delta) for row in range(3)]
    absolute = [[add(abs(matrix[row][column]),
                     verify_robocore_schedule.EPSILON)
                 for column in range(3)] for row in range(3)]

    def test_a(axis):
        projection = dot(absolute[axis], aabb_extent)
        return abs(translation[axis]) > add(obb_extent[axis], projection)

    def test_b(axis):
        lhs = abs(dot([matrix[row][axis] for row in range(3)], translation))
        projection = dot([absolute[row][axis] for row in range(3)], obb_extent)
        return lhs > add(aabb_extent[axis], projection)

    axis_number = 0
    for kind, axis in (("a", 0), ("b", 0), ("a", 1),
                       ("a", 2), ("b", 1), ("b", 2)):
        axis_number += 1
        if test_a(axis) if kind == "a" else test_b(axis):
            return False, axis_number

    for axis_a in range(3):
        for axis_b in range(3):
            axis_number += 1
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
            if lhs > rhs:
                return False, axis_number
    return True, 0


def random_rotation(rng):
    values = [rng.gauss(0.0, 1.0) for _ in range(4)]
    norm = math.sqrt(sum(value * value for value in values))
    w, x, y, z = [value / norm for value in values]
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),
         2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
         2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w),
         1 - 2 * (x * x + y * y)],
    ]


def random_case(rng, index):
    rotation = random_rotation(rng)
    obb_center = [rng.uniform(-4.0, 4.0) for _ in range(3)]
    obb_extent = [rng.uniform(0.05, 2.5) for _ in range(3)]
    if index % 3 == 0:
        aabb_center = [center + rng.uniform(-1.0, 1.0)
                       for center in obb_center]
    else:
        aabb_center = [center + rng.uniform(-7.0, 7.0)
                       for center in obb_center]
    aabb_extent = [rng.uniform(0.05, 2.5) for _ in range(3)]
    obb = [bits(value) for row in rotation for value in row]
    obb += [bits(value) for value in obb_center + obb_extent]
    aabb = [bits(value) for value in aabb_center + aabb_extent]
    return obb, aabb


def check_case(instructions, index, obb, aabb, axes):
    expected, axis = sat_reference(obb, aabb)
    tta = verify_tta_program.run_tta(instructions, obb, aabb)
    robo = verify_robocore_schedule.robocore(obb, aabb)[0]
    if tta != expected or robo != expected:
        raise RuntimeError(
            f"case {index}: SAT={int(expected)} TTA={int(tta)} "
            f"RoboCore={int(robo)} separating_axis={axis}")
    axes[axis] = axes.get(axis, 0) + 1


def main():
    instructions = verify_sact_microcode.load_microcode()
    axes = {}
    regression_expected, regression_axis = sat_reference(
        REGRESSION_OBB, REGRESSION_AABB)
    if regression_expected or regression_axis not in (2, 5, 6):
        raise RuntimeError("B-axis regression vector no longer has expected shape")
    check_case(instructions, "B-axis-regression", REGRESSION_OBB,
               REGRESSION_AABB, axes)

    rng = random.Random(SEED)
    for index in range(RANDOM_CASES):
        check_case(instructions, index, *random_case(rng, index), axes)

    separated_axes = sorted(axis for axis in axes if axis)
    print(f"Randomized collision verification PASS: {RANDOM_CASES + 1} cases, "
          f"separating axes observed {separated_axes}, seed 0x{SEED:x}")


if __name__ == "__main__":
    main()
