#!/usr/bin/env python3

from pathlib import Path


OP_END = 0
OP_ABS = 1
OP_ADD = 2
OP_SUB = 3
OP_MUL = 4
OP_CMP = 5

# Keep these values identical to RTFuncInsnType in RoboGPU's
# src/abstract_hardware_model.h.
RT_VEC_SUB = 1
RT_VEC_CMP = 6
RT_CROSS = 8
RT_DOT = 9
RT_RAY_XFORM = 13

U = lambda row, column: row * 3 + column
OBB_C = lambda axis: 9 + axis
OBB_E = lambda axis: 12 + axis
AABB_C = lambda axis: 15 + axis
AABB_E = lambda axis: 18 + axis
DELTA = lambda axis: 21 + axis
TRANS = lambda axis: 24 + axis
BMAT = lambda row, column: 27 + row * 3 + column
BF = lambda row, column: 36 + row * 3 + column
EPSILON = 45
P0, P1, P2, P3, SUM0, SUM1, LHS, RHS = range(46, 54)


instructions = []
operations = []


def emit(op, dst=0, src_a=0, src_b=0, check=False, comment=""):
    instructions.append((op, dst, src_a, src_b, check, comment))


def begin_operation(op_type, name):
    return op_type, name, len(instructions)


def end_operation(operation):
    op_type, name, first = operation
    if len(instructions) == first:
        raise RuntimeError(f"empty operation {name}")
    operations.append((op_type, first, len(instructions) - 1, name))


def dot3(dst, x2, y2, x1, y1, x0, y0, comment):
    emit(OP_MUL, P0, x2, y2, comment=comment + " term z")
    emit(OP_MUL, P1, x1, y1, comment=comment + " term y")
    emit(OP_ADD, SUM0, P0, P1, comment=comment + " z+y")
    emit(OP_MUL, P2, x0, y0, comment=comment + " term x")
    emit(OP_ADD, dst, SUM0, P2, comment=comment + " z+y+x")


def compare_axis(lhs, rhs, label):
    emit(OP_CMP, 0, lhs, rhs, check=True, comment=label)


operation = begin_operation(RT_VEC_SUB, "center delta")
for axis in range(3):
    emit(OP_SUB, DELTA(axis), AABB_C(axis), OBB_C(axis),
         comment=f"delta[{axis}]")
end_operation(operation)

operation = begin_operation(RT_RAY_XFORM, "transform delta")
for row in range(3):
    dot3(TRANS(row), U(row, 2), DELTA(2), U(row, 1), DELTA(1),
         U(row, 0), DELTA(0), f"T[{row}]")
end_operation(operation)

for row in range(3):
    operation = begin_operation(RT_VEC_SUB, f"absolute matrix row {row}")
    for column in range(3):
        emit(OP_ABS, BF(row, column), BMAT(row, column),
             comment=f"abs(B[{row}][{column}])")
        emit(OP_ADD, BF(row, column), BF(row, column), EPSILON,
             comment=f"Bf[{row}][{column}]")
    end_operation(operation)


def axis_a(axis):
    operation = begin_operation(RT_DOT, f"A{axis} projection")
    dot3(SUM1, BF(axis, 2), AABB_E(2), BF(axis, 1), AABB_E(1),
         BF(axis, 0), AABB_E(0), f"A{axis} projection")
    end_operation(operation)

    operation = begin_operation(RT_VEC_SUB, f"A{axis} bounds")
    emit(OP_ABS, LHS, TRANS(axis), comment=f"A{axis} lhs")
    emit(OP_ADD, RHS, OBB_E(axis), SUM1, comment=f"A{axis} rhs")
    end_operation(operation)

    operation = begin_operation(RT_VEC_CMP, f"test A{axis}")
    compare_axis(LHS, RHS, f"test A{axis}")
    end_operation(operation)


def axis_b(axis):
    operation = begin_operation(RT_DOT, f"B{axis} lhs dot")
    dot3(SUM1, BMAT(2, axis), TRANS(2), BMAT(1, axis), TRANS(1),
         BMAT(0, axis), TRANS(0), f"B{axis} lhs dot")
    end_operation(operation)

    operation = begin_operation(RT_DOT, f"B{axis} projection")
    dot3(SUM0, BF(2, axis), OBB_E(2), BF(1, axis), OBB_E(1),
         BF(0, axis), OBB_E(0), f"B{axis} projection")
    end_operation(operation)

    operation = begin_operation(RT_VEC_SUB, f"B{axis} bounds")
    emit(OP_ABS, LHS, SUM1, comment=f"B{axis} lhs")
    emit(OP_ADD, RHS, AABB_E(axis), SUM0, comment=f"B{axis} rhs")
    end_operation(operation)

    operation = begin_operation(RT_VEC_CMP, f"test B{axis}")
    compare_axis(LHS, RHS, f"test B{axis}")
    end_operation(operation)


axis_a(0)
axis_b(0)
axis_a(1)
axis_a(2)
axis_b(1)
axis_b(2)

for axis_a_index in range(3):
    for axis_b_index in range(3):
        next_a = (axis_a_index + 1) % 3
        other_a = (axis_a_index + 2) % 3
        next_b = (axis_b_index + 1) % 3
        other_b = (axis_b_index + 2) % 3
        label = f"A{axis_a_index}xB{axis_b_index}"

        operation = begin_operation(RT_CROSS, label)
        emit(OP_MUL, P0, TRANS(other_a), BMAT(next_a, axis_b_index),
             comment=label + " lhs first")
        emit(OP_MUL, P1, TRANS(next_a), BMAT(other_a, axis_b_index),
             comment=label + " lhs second")
        emit(OP_SUB, SUM0, P0, P1, comment=label + " lhs subtract")
        emit(OP_ABS, LHS, SUM0, comment=label + " lhs abs")

        emit(OP_MUL, P0, OBB_E(next_a), BF(other_a, axis_b_index),
             comment=label + " rhs 0")
        emit(OP_MUL, P1, OBB_E(other_a), BF(next_a, axis_b_index),
             comment=label + " rhs 1")
        emit(OP_ADD, SUM0, P0, P1, comment=label + " rhs 0+1")
        emit(OP_MUL, P2, AABB_E(next_b), BF(axis_a_index, other_b),
             comment=label + " rhs 2")
        emit(OP_ADD, SUM0, SUM0, P2, comment=label + " rhs +2")
        emit(OP_MUL, P3, AABB_E(other_b), BF(axis_a_index, next_b),
             comment=label + " rhs 3")
        emit(OP_ADD, RHS, SUM0, P3, comment=label + " rhs +3")
        end_operation(operation)

        operation = begin_operation(RT_VEC_CMP, "test " + label)
        compare_axis(LHS, RHS, "test " + label)
        end_operation(operation)

emit(OP_END, comment="overlap: no separating axis")


def main():
    common_path = Path(__file__).resolve().parents[1] / "srcs" / \
        "collision_common"
    output_path = common_path / "sact_microcode.svh"
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="ascii") as output:
        output.write("// Generated by hw/tools/generate_sact_microcode.py.\n")
        output.write(f"localparam integer SACT_INSTRUCTION_COUNT = {len(instructions)};\n\n")
        output.write("always @* begin\n")
        output.write("    micro_op = MICRO_END;\n")
        output.write("    micro_dst = 6'd0;\n")
        output.write("    micro_src_a = 6'd0;\n")
        output.write("    micro_src_b = 6'd0;\n")
        output.write("    micro_check_separation = 1'b0;\n")
        output.write("    case (micro_pc)\n")
        for pc, (op, dst, src_a, src_b, check, comment) in enumerate(instructions):
            output.write(
                f"        8'd{pc}: begin micro_op = 3'd{op}; "
                f"micro_dst = 6'd{dst}; micro_src_a = 6'd{src_a}; "
                f"micro_src_b = 6'd{src_b}; "
                f"micro_check_separation = 1'b{int(check)}; end"
                f" // {comment}\n"
            )
        output.write("        default: micro_op = MICRO_END;\n")
        output.write("    endcase\n")
        output.write("end\n")

    destination_path = common_path / "op_destination_table.sv"
    with destination_path.open("w", encoding="ascii") as output:
        output.write("// Generated by hw/tools/generate_sact_microcode.py.\n")
        output.write("module op_destination_table (\n")
        output.write("    input wire [7:0] micro_pc,\n")
        output.write("    output reg [5:0] destination\n")
        output.write(");\n")
        output.write("always @* begin\n")
        output.write("    case (micro_pc)\n")
        for pc, (_, dst, _, _, _, comment) in enumerate(instructions):
            output.write(
                f"        8'd{pc}: destination = 6'd{dst}; // {comment}\n")
        output.write("        default: destination = 6'd0;\n")
        output.write("    endcase\n")
        output.write("end\n")
        output.write("endmodule\n")

    if len(operations) != 44 or operations[-1][2] != 206:
        raise RuntimeError("invalid TTA operation program")

    program_path = common_path / "tta_program_table.sv"
    with program_path.open("w", encoding="ascii") as output:
        output.write("// Generated by hw/tools/generate_sact_microcode.py.\n")
        output.write("// RoboGPU func_type=1, allow_return=0 operation program.\n")
        output.write("module tta_program_table (\n")
        output.write("    input wire [5:0] operation_pc,\n")
        output.write("    output reg [4:0] operation_type,\n")
        output.write("    output reg [7:0] primitive_first,\n")
        output.write("    output reg [7:0] primitive_last,\n")
        output.write("    output reg [4:0] destination_type\n")
        output.write(");\n")
        output.write("always @* begin\n")
        output.write("    operation_type = 5'd0;\n")
        output.write("    primitive_first = 8'd0;\n")
        output.write("    primitive_last = 8'd0;\n")
        output.write("    destination_type = 5'd0;\n")
        output.write("    case (operation_pc)\n")
        for pc, (op_type, first, last, name) in enumerate(operations):
            next_type = operations[pc + 1][0] if pc + 1 < len(operations) else 0
            output.write(
                f"        6'd{pc}: begin operation_type = 5'd{op_type}; "
                f"primitive_first = 8'd{first}; primitive_last = 8'd{last}; "
                f"destination_type = 5'd{next_type}; end // {name}\n")
        output.write("        default: begin end\n")
        output.write("    endcase\n")
        output.write("end\n")
        output.write("endmodule\n")
    print(f"generated {len(instructions)} SACT instructions at {output_path}")
    print(f"generated TTA destination table at {destination_path}")
    print(f"generated 44-operation TTA program table at {program_path}")


if __name__ == "__main__":
    main()
