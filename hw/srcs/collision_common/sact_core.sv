module sact_core (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          start,
    input  wire [479:0]  obb_words,
    input  wire [191:0]  aabb_words,
    output reg           busy,
    output reg           done,
    output reg           overlap,
    output reg  [31:0]   cycle_count
);
    localparam [1:0] STATE_IDLE  = 2'd0;
    localparam [1:0] STATE_FETCH = 2'd1;
    localparam [1:0] STATE_WAIT  = 2'd2;

    localparam [2:0] MICRO_END = 3'd0;
    localparam [2:0] MICRO_ABS = 3'd1;
    localparam [2:0] MICRO_ADD = 3'd2;
    localparam [2:0] MICRO_SUB = 3'd3;
    localparam [2:0] MICRO_MUL = 3'd4;
    localparam [2:0] MICRO_CMP = 3'd5;

    reg [1:0] state_r;
    reg [7:0] micro_pc;
    reg [31:0] registers [0:63];

    reg [2:0] micro_op;
    reg [5:0] micro_dst;
    reg [5:0] micro_src_a;
    reg [5:0] micro_src_b;
    reg micro_check_separation;

    reg [2:0] pending_op_r;
    reg [5:0] pending_dst_r;
    reg pending_check_separation_r;
    reg [31:0] fp_operand_a_r;
    reg [31:0] fp_operand_b_r;
    reg addsub_start_r;
    reg mul_start_r;
    reg cmp_start_r;

    wire addsub_busy;
    wire addsub_done;
    wire [31:0] addsub_result;
    wire mul_busy;
    wire mul_done;
    wire [31:0] mul_result;
    wire cmp_busy;
    wire cmp_done;
    wire cmp_greater_than;

    integer index;
    integer row;
    integer column;

`include "sact_microcode.svh"

    fp32_addsub addsub_unit (
        .clk(clk),
        .rst_n(rst_n),
        .start(addsub_start_r),
        .subtract(pending_op_r == MICRO_SUB),
        .operand_a(fp_operand_a_r),
        .operand_b(fp_operand_b_r),
        .busy(addsub_busy),
        .done(addsub_done),
        .result(addsub_result)
    );

    fp32_mul multiply_unit (
        .clk(clk),
        .rst_n(rst_n),
        .start(mul_start_r),
        .operand_a(fp_operand_a_r),
        .operand_b(fp_operand_b_r),
        .busy(mul_busy),
        .done(mul_done),
        .result(mul_result)
    );

    fp32_cmp compare_unit (
        .clk(clk),
        .rst_n(rst_n),
        .start(cmp_start_r),
        .operand_a(fp_operand_a_r),
        .operand_b(fp_operand_b_r),
        .busy(cmp_busy),
        .done(cmp_done),
        .greater_than(cmp_greater_than)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r                    <= STATE_IDLE;
            micro_pc                   <= 8'd0;
            pending_op_r               <= MICRO_END;
            pending_dst_r              <= 6'd0;
            pending_check_separation_r <= 1'b0;
            fp_operand_a_r             <= 32'd0;
            fp_operand_b_r             <= 32'd0;
            addsub_start_r             <= 1'b0;
            mul_start_r                <= 1'b0;
            cmp_start_r                <= 1'b0;
            busy                       <= 1'b0;
            done                       <= 1'b0;
            overlap                    <= 1'b0;
            cycle_count                <= 32'd0;
            for (index = 0; index < 64; index = index + 1)
                registers[index] <= 32'd0;
        end else begin
            done           <= 1'b0;
            addsub_start_r <= 1'b0;
            mul_start_r    <= 1'b0;
            cmp_start_r    <= 1'b0;
            if (busy)
                cycle_count <= cycle_count + 32'd1;

            case (state_r)
                STATE_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        for (index = 0; index < 15; index = index + 1)
                            registers[index] <= obb_words[index * 32 +: 32];
                        for (index = 0; index < 6; index = index + 1)
                            registers[15 + index] <= aabb_words[index * 32 +: 32];
                        for (row = 0; row < 3; row = row + 1)
                            for (column = 0; column < 3; column = column + 1)
                                registers[27 + row * 3 + column] <=
                                    obb_words[(column * 3 + row) * 32 +: 32];
                        registers[45] <= 32'h358637bd;
                        micro_pc      <= 8'd0;
                        cycle_count   <= 32'd0;
                        overlap       <= 1'b0;
                        busy          <= 1'b1;
                        state_r       <= STATE_FETCH;
                    end
                end

                STATE_FETCH: begin
                    if (micro_op == MICRO_END) begin
                        overlap <= 1'b1;
                        busy    <= 1'b0;
                        done    <= 1'b1;
                        state_r <= STATE_IDLE;
                    end else if (micro_op == MICRO_ABS) begin
                        registers[micro_dst] <=
                            {1'b0, registers[micro_src_a][30:0]};
                        micro_pc <= micro_pc + 8'd1;
                    end else begin
                        pending_op_r               <= micro_op;
                        pending_dst_r              <= micro_dst;
                        pending_check_separation_r <= micro_check_separation;
                        fp_operand_a_r             <= registers[micro_src_a];
                        fp_operand_b_r             <= registers[micro_src_b];
                        if (micro_op == MICRO_ADD || micro_op == MICRO_SUB)
                            addsub_start_r <= 1'b1;
                        else if (micro_op == MICRO_MUL)
                            mul_start_r <= 1'b1;
                        else if (micro_op == MICRO_CMP)
                            cmp_start_r <= 1'b1;
                        state_r <= STATE_WAIT;
                    end
                end

                STATE_WAIT: begin
                    if ((pending_op_r == MICRO_ADD ||
                         pending_op_r == MICRO_SUB) && addsub_done) begin
                        registers[pending_dst_r] <= addsub_result;
                        micro_pc <= micro_pc + 8'd1;
                        state_r  <= STATE_FETCH;
                    end else if (pending_op_r == MICRO_MUL && mul_done) begin
                        registers[pending_dst_r] <= mul_result;
                        micro_pc <= micro_pc + 8'd1;
                        state_r  <= STATE_FETCH;
                    end else if (pending_op_r == MICRO_CMP && cmp_done) begin
                        if (pending_check_separation_r && cmp_greater_than) begin
                            overlap <= 1'b0;
                            busy    <= 1'b0;
                            done    <= 1'b1;
                            state_r <= STATE_IDLE;
                        end else begin
                            micro_pc <= micro_pc + 8'd1;
                            state_r  <= STATE_FETCH;
                        end
                    end
                end

                default: state_r <= STATE_IDLE;
            endcase
        end
    end
endmodule
