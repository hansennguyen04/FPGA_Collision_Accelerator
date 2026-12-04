module tta_core (
    input wire clk, input wire rst_n, input wire start,
    input wire [479:0] obb_words, input wire [191:0] aabb_words,
    output reg busy, output reg done, output reg overlap,
    output reg [31:0] cycle_count,
    output reg [31:0] source_operation_count,
    output reg [31:0] operation_dispatch_count,
    output reg [31:0] interconnect_transition_count,
    output reg [31:0] scalar_transfer_count,
    output reg [31:0] skipped_operation_count,
    output reg [31:0] operation_stall_cycles,
    output reg trace_dispatch_valid,
    output reg [4:0] trace_dispatch_type,
    output reg trace_complete_valid,
    output reg [4:0] trace_complete_type,
    output reg [31:0] trace_complete_latency,
    output reg [31:0] trace_complete_stalls
);
    localparam [2:0] STATE_IDLE = 3'd0, STATE_DISPATCH = 3'd1,
        STATE_FETCH = 3'd2, STATE_WAIT = 3'd3, STATE_ROUTE = 3'd4,
        STATE_REDUCE = 3'd5, STATE_RETURN = 3'd6;
    localparam [2:0] MICRO_END = 3'd0, MICRO_ABS = 3'd1,
        MICRO_ADD = 3'd2, MICRO_SUB = 3'd3, MICRO_MUL = 3'd4,
        MICRO_CMP = 3'd5;

    reg [2:0] state_r;
    reg [5:0] operation_pc_r;
    reg [7:0] micro_pc;
    reg [31:0] registers [0:63];
    reg separated_r;
    reg route_started_r;
    reg [31:0] current_operation_latency_r;
    reg [31:0] current_operation_stalls_r;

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

    wire [4:0] operation_type;
    wire [7:0] primitive_first;
    wire [7:0] primitive_last;
    wire [4:0] destination_type;
    wire addsub_busy, addsub_done, mul_busy, mul_done, cmp_busy, cmp_done;
    wire [31:0] addsub_result, mul_result;
    wire cmp_greater_than;
    wire [5:0] destination;
    wire transfer_valid, compare_transfer;
    wire [31:0] transfer_data;
    wire abs_valid = state_r == STATE_FETCH && micro_op == MICRO_ABS;
    wire route_start = state_r == STATE_ROUTE && !route_started_r &&
        operation_pc_r != 6'd43 && operation_type != destination_type;
    wire route_busy, route_done;
    wire [4:0] routed_type;
    integer index, row, column;

`include "sact_microcode.svh"

    op_destination_table destination_table (
        .micro_pc(micro_pc), .destination(destination));
    tta_program_table program_table (
        .operation_pc(operation_pc_r), .operation_type(operation_type),
        .primitive_first(primitive_first), .primitive_last(primitive_last),
        .destination_type(destination_type));
    tta_operation_interconnect operation_interconnect (
        .clk(clk), .rst_n(rst_n), .start(route_start),
        .source_type(operation_type), .destination_type(destination_type),
        .busy(route_busy), .done(route_done), .routed_type(routed_type));
    fp32_addsub addsub_unit (
        .clk(clk), .rst_n(rst_n), .start(addsub_start_r),
        .subtract(pending_op_r == MICRO_SUB), .operand_a(fp_operand_a_r),
        .operand_b(fp_operand_b_r), .busy(addsub_busy), .done(addsub_done),
        .result(addsub_result));
    fp32_mul multiply_unit (
        .clk(clk), .rst_n(rst_n), .start(mul_start_r),
        .operand_a(fp_operand_a_r), .operand_b(fp_operand_b_r),
        .busy(mul_busy), .done(mul_done), .result(mul_result));
    fp32_cmp compare_unit (
        .clk(clk), .rst_n(rst_n), .start(cmp_start_r),
        .operand_a(fp_operand_a_r), .operand_b(fp_operand_b_r),
        .busy(cmp_busy), .done(cmp_done),
        .greater_than(cmp_greater_than));

    // Scalar writes within an operation are not RoboGPU interconnect traffic.
    tta_interconnect scalar_result_bus (
        .operation(state_r == STATE_FETCH ? micro_op : pending_op_r),
        .abs_valid(abs_valid), .abs_operand(registers[micro_src_a]),
        .addsub_done(addsub_done), .addsub_result(addsub_result),
        .multiply_done(mul_done), .multiply_result(mul_result),
        .compare_done(cmp_done), .compare_greater_than(cmp_greater_than),
        .transfer_valid(transfer_valid), .transfer_data(transfer_data),
        .compare_transfer(compare_transfer));

    task complete_operation;
        begin
            trace_complete_valid <= 1'b1;
            trace_complete_type <= operation_type;
            trace_complete_latency <= current_operation_latency_r;
            trace_complete_stalls <= current_operation_stalls_r;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r <= STATE_IDLE;
            operation_pc_r <= 6'd0;
            micro_pc <= 8'd0;
            pending_op_r <= MICRO_END;
            pending_dst_r <= 6'd0;
            pending_check_separation_r <= 1'b0;
            fp_operand_a_r <= 32'd0;
            fp_operand_b_r <= 32'd0;
            addsub_start_r <= 1'b0;
            mul_start_r <= 1'b0;
            cmp_start_r <= 1'b0;
            separated_r <= 1'b0;
            route_started_r <= 1'b0;
            current_operation_latency_r <= 32'd0;
            current_operation_stalls_r <= 32'd0;
            busy <= 1'b0;
            done <= 1'b0;
            overlap <= 1'b0;
            cycle_count <= 32'd0;
            source_operation_count <= 32'd0;
            operation_dispatch_count <= 32'd0;
            interconnect_transition_count <= 32'd0;
            scalar_transfer_count <= 32'd0;
            skipped_operation_count <= 32'd0;
            operation_stall_cycles <= 32'd0;
            trace_dispatch_valid <= 1'b0;
            trace_dispatch_type <= 5'd0;
            trace_complete_valid <= 1'b0;
            trace_complete_type <= 5'd0;
            trace_complete_latency <= 32'd0;
            trace_complete_stalls <= 32'd0;
            for (index = 0; index < 64; index = index + 1)
                registers[index] <= 32'd0;
        end else begin
            done <= 1'b0;
            addsub_start_r <= 1'b0;
            mul_start_r <= 1'b0;
            cmp_start_r <= 1'b0;
            trace_dispatch_valid <= 1'b0;
            trace_complete_valid <= 1'b0;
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
                        operation_pc_r <= 6'd0;
                        cycle_count <= 32'd0;
                        // The published-source contract counts only the 44
                        // dispatched collision operations. LOAD, reduction,
                        // and result return are local controller states.
                        source_operation_count <= 32'd0;
                        operation_dispatch_count <= 32'd0;
                        interconnect_transition_count <= 32'd0;
                        scalar_transfer_count <= 32'd0;
                        skipped_operation_count <= 32'd0;
                        operation_stall_cycles <= 32'd0;
                        separated_r <= 1'b0;
                        route_started_r <= 1'b0;
                        overlap <= 1'b0;
                        busy <= 1'b1;
                        state_r <= STATE_DISPATCH;
                    end
                end
                STATE_DISPATCH: begin
                    micro_pc <= primitive_first;
                    source_operation_count <= source_operation_count + 32'd1;
                    operation_dispatch_count <= operation_dispatch_count + 32'd1;
                    current_operation_latency_r <= 32'd1;
                    current_operation_stalls_r <= 32'd0;
                    trace_dispatch_valid <= 1'b1;
                    trace_dispatch_type <= operation_type;
                    state_r <= STATE_FETCH;
                end
                STATE_FETCH: begin
                    current_operation_latency_r <= current_operation_latency_r + 32'd1;
                    if (micro_op == MICRO_ABS) begin
                        if (transfer_valid) begin
                            registers[destination] <= transfer_data;
                            scalar_transfer_count <= scalar_transfer_count + 32'd1;
                            if (micro_pc == primitive_last)
                                state_r <= STATE_ROUTE;
                            else
                                micro_pc <= micro_pc + 8'd1;
                        end
                    end else begin
                        pending_op_r <= micro_op;
                        pending_dst_r <= destination;
                        pending_check_separation_r <= micro_check_separation;
                        fp_operand_a_r <= registers[micro_src_a];
                        fp_operand_b_r <= registers[micro_src_b];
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
                    current_operation_latency_r <= current_operation_latency_r + 32'd1;
                    if (transfer_valid) begin
                        scalar_transfer_count <= scalar_transfer_count + 32'd1;
                        if (pending_op_r == MICRO_CMP) begin
                            if (pending_check_separation_r && compare_transfer)
                                separated_r <= 1'b1;
                        end else begin
                            registers[pending_dst_r] <= transfer_data;
                        end
                        if (micro_pc == primitive_last)
                            state_r <= STATE_ROUTE;
                        else begin
                            micro_pc <= micro_pc + 8'd1;
                            state_r <= STATE_FETCH;
                        end
                    end
                end
                STATE_ROUTE: begin
                    current_operation_latency_r <= current_operation_latency_r + 32'd1;
                    if (operation_pc_r == 6'd43) begin
                        complete_operation();
                        state_r <= STATE_REDUCE;
                    end else if (operation_type == destination_type) begin
                        complete_operation();
                        operation_pc_r <= operation_pc_r + 6'd1;
                        state_r <= STATE_DISPATCH;
                    end else if (!route_started_r) begin
                        route_started_r <= 1'b1;
                        interconnect_transition_count <= interconnect_transition_count + 32'd1;
                    end else if (route_done) begin
                        complete_operation();
                        route_started_r <= 1'b0;
                        operation_pc_r <= operation_pc_r + 6'd1;
                        state_r <= STATE_DISPATCH;
                    end
                end
                STATE_REDUCE: begin
                    overlap <= !separated_r;
                    state_r <= STATE_RETURN;
                end
                STATE_RETURN: begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    state_r <= STATE_IDLE;
                end
                default: state_r <= STATE_IDLE;
            endcase
        end
    end

    wire unused_microcode_destination = &{1'b0, micro_dst};
    wire unused_unit_status = &{1'b0, addsub_busy, mul_busy, cmp_busy,
        route_busy, routed_type};
endmodule
