`timescale 1ns / 1ps

module robogpu_tta_function_unit #(
    parameter integer MAX_CONTEXTS = 128,
    parameter integer QUEUE_DEPTH = 32
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         enable,
    input  wire  [1:0]  admit_count,
    input  wire [15:0]  admit_contexts,
    output wire  [2:0]  dispatch_count,
    output wire  [2:0]  completion_count,
    output wire  [2:0]  interconnect_enter_count,
    output reg   [7:0]  failed_arbitration_count,
    output reg   [7:0]  active_count,
    output wire [15:0]  operation_input_occupancy,
    output wire [15:0]  operation_execution_occupancy,
    output wire [15:0]  interconnect_occupancy,
    output wire         overflow
);
    localparam integer SLOT_VEC_SUB = 0;
    localparam integer SLOT_VEC_CMP = 1;
    localparam integer SLOT_CROSS = 2;
    localparam integer SLOT_DOT = 3;
    localparam integer SLOT_XFORM = 4;
    localparam integer SLOT_COUNT = 5;
    localparam integer IC_DEPTH = QUEUE_DEPTH;

    reg [5:0] context_pc [0:MAX_CONTEXTS-1];
    reg [4:0] last_operation;

    wire [SLOT_COUNT-1:0] start_valid;
    wire [SLOT_COUNT*8-1:0] start_context;
    wire [SLOT_COUNT-1:0] complete_valid;
    wire [SLOT_COUNT*8-1:0] complete_context;
    reg [SLOT_COUNT*4-1:0] start_metadata;
    wire [SLOT_COUNT*4-1:0] complete_metadata;
    wire [7:0] queue_occupancy [0:SLOT_COUNT-1];
    wire [7:0] execution_occupancy [0:SLOT_COUNT-1];
    wire [SLOT_COUNT-1:0] operation_overflow;

    reg [3:0] late_count [0:SLOT_COUNT-1];
    reg [63:0] late_contexts [0:SLOT_COUNT-1];

    reg [3:0] ic_push_count [0:SLOT_COUNT-1];
    reg [63:0] ic_push_contexts [0:SLOT_COUNT-1];
    wire [SLOT_COUNT-1:0] ic_output_valid;
    wire [SLOT_COUNT*8-1:0] ic_output_context;
    wire [7:0] ic_destination_count [0:SLOT_COUNT-1];
    wire [SLOT_COUNT-1:0] ic_fifo_overflow;
    reg [7:0] ic_execution_context [0:SLOT_COUNT-1];
    reg [2:0] ic_execution_slot [0:SLOT_COUNT-1];
    reg [2:0] ic_execution_count;

    reg [SLOT_COUNT-1:0] completion_done;
    reg [2:0] completion_next_slot [0:SLOT_COUNT-1];
    reg [2:0] first_active_slot;
    reg [2:0] ic_enter_count_r;
    reg [7:0] ic_enter_context [0:SLOT_COUNT-1];
    reg [2:0] ic_enter_slot [0:SLOT_COUNT-1];

    integer comb_index;
    integer seq_index;
    integer next_pc;
    integer next_active;
    integer ic_input_index;
    integer ic_destination;

    function automatic [4:0] tta_operation;
        input [5:0] pc;
        begin
            case (pc)
                0: tta_operation = 1;
                1: tta_operation = 13;
                2, 3, 4, 6, 10, 13, 16, 20, 24: tta_operation = 1;
                5, 8, 9, 12, 15, 18, 19, 22, 23: tta_operation = 9;
                7, 11, 14, 17, 21, 25, 27, 29, 31, 33, 35, 37, 39, 41, 43:
                    tta_operation = 6;
                26, 28, 30, 32, 34, 36, 38, 40, 42: tta_operation = 8;
                default: tta_operation = 0;
            endcase
        end
    endfunction

    function automatic [2:0] operation_slot;
        input [4:0] operation;
        begin
            case (operation)
                1: operation_slot = SLOT_VEC_SUB;
                6: operation_slot = SLOT_VEC_CMP;
                8: operation_slot = SLOT_CROSS;
                9: operation_slot = SLOT_DOT;
                default: operation_slot = SLOT_XFORM;
            endcase
        end
    endfunction

    task automatic append_interconnect_input;
        input integer source;
        begin
            if (complete_valid[source] && !completion_done[source] &&
                completion_next_slot[source] != source) begin
                ic_enter_context[ic_enter_count_r] =
                    complete_context[source*8 +: 8];
                ic_enter_slot[ic_enter_count_r] =
                    completion_next_slot[source];
                ic_enter_count_r = ic_enter_count_r + 1;
            end
        end
    endtask

    robogpu_op_pipeline #(.LATENCY(3), .QUEUE_DEPTH(QUEUE_DEPTH)) vec_sub (
        .clk(clk), .rst_n(rst_n),
        .early_count({2'd0, admit_count}),
        .early_contexts({48'd0, admit_contexts}),
        .late_count(late_count[SLOT_VEC_SUB]),
        .late_contexts(late_contexts[SLOT_VEC_SUB]),
        .start_metadata(start_metadata[SLOT_VEC_SUB*4 +: 4]),
        .start_valid(start_valid[SLOT_VEC_SUB]),
        .start_context(start_context[SLOT_VEC_SUB*8 +: 8]),
        .complete_valid(complete_valid[SLOT_VEC_SUB]),
        .complete_context(complete_context[SLOT_VEC_SUB*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_VEC_SUB*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_VEC_SUB]),
        .execution_occupancy(execution_occupancy[SLOT_VEC_SUB]),
        .overflow(operation_overflow[SLOT_VEC_SUB])
    );

    robogpu_op_pipeline #(.LATENCY(1), .QUEUE_DEPTH(QUEUE_DEPTH)) vec_cmp (
        .clk(clk), .rst_n(rst_n), .early_count(4'd0),
        .early_contexts(64'd0), .late_count(late_count[SLOT_VEC_CMP]),
        .late_contexts(late_contexts[SLOT_VEC_CMP]),
        .start_metadata(start_metadata[SLOT_VEC_CMP*4 +: 4]),
        .start_valid(start_valid[SLOT_VEC_CMP]),
        .start_context(start_context[SLOT_VEC_CMP*8 +: 8]),
        .complete_valid(complete_valid[SLOT_VEC_CMP]),
        .complete_context(complete_context[SLOT_VEC_CMP*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_VEC_CMP*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_VEC_CMP]),
        .execution_occupancy(execution_occupancy[SLOT_VEC_CMP]),
        .overflow(operation_overflow[SLOT_VEC_CMP])
    );

    robogpu_op_pipeline #(.LATENCY(12), .QUEUE_DEPTH(QUEUE_DEPTH)) cross_unit (
        .clk(clk), .rst_n(rst_n), .early_count(4'd0),
        .early_contexts(64'd0), .late_count(late_count[SLOT_CROSS]),
        .late_contexts(late_contexts[SLOT_CROSS]),
        .start_metadata(start_metadata[SLOT_CROSS*4 +: 4]),
        .start_valid(start_valid[SLOT_CROSS]),
        .start_context(start_context[SLOT_CROSS*8 +: 8]),
        .complete_valid(complete_valid[SLOT_CROSS]),
        .complete_context(complete_context[SLOT_CROSS*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_CROSS*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_CROSS]),
        .execution_occupancy(execution_occupancy[SLOT_CROSS]),
        .overflow(operation_overflow[SLOT_CROSS])
    );

    robogpu_op_pipeline #(.LATENCY(12), .QUEUE_DEPTH(QUEUE_DEPTH)) dot (
        .clk(clk), .rst_n(rst_n), .early_count(4'd0),
        .early_contexts(64'd0), .late_count(late_count[SLOT_DOT]),
        .late_contexts(late_contexts[SLOT_DOT]),
        .start_metadata(start_metadata[SLOT_DOT*4 +: 4]),
        .start_valid(start_valid[SLOT_DOT]),
        .start_context(start_context[SLOT_DOT*8 +: 8]),
        .complete_valid(complete_valid[SLOT_DOT]),
        .complete_context(complete_context[SLOT_DOT*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_DOT*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_DOT]),
        .execution_occupancy(execution_occupancy[SLOT_DOT]),
        .overflow(operation_overflow[SLOT_DOT])
    );

    robogpu_op_pipeline #(.LATENCY(14), .QUEUE_DEPTH(QUEUE_DEPTH)) xform (
        .clk(clk), .rst_n(rst_n), .early_count(4'd0),
        .early_contexts(64'd0), .late_count(late_count[SLOT_XFORM]),
        .late_contexts(late_contexts[SLOT_XFORM]),
        .start_metadata(start_metadata[SLOT_XFORM*4 +: 4]),
        .start_valid(start_valid[SLOT_XFORM]),
        .start_context(start_context[SLOT_XFORM*8 +: 8]),
        .complete_valid(complete_valid[SLOT_XFORM]),
        .complete_context(complete_context[SLOT_XFORM*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_XFORM*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_XFORM]),
        .execution_occupancy(execution_occupancy[SLOT_XFORM]),
        .overflow(operation_overflow[SLOT_XFORM])
    );

    genvar ic_slot;
    generate
        for (ic_slot = 0; ic_slot < SLOT_COUNT;
             ic_slot = ic_slot + 1) begin : interconnect_outputs
            robogpu_context_fifo #(
                .DEPTH(IC_DEPTH), .MAX_PUSH(8)
            ) output_queue (
                .clk(clk), .rst_n(rst_n),
                .push_count(ic_push_count[ic_slot]),
                .push_contexts(ic_push_contexts[ic_slot]),
                .pop_valid(ic_output_valid[ic_slot]),
                .pop_context(ic_output_context[ic_slot*8 +: 8]),
                .occupancy(ic_destination_count[ic_slot]),
                .overflow(ic_fifo_overflow[ic_slot])
            );
        end
    endgenerate

    assign dispatch_count = start_valid[0] + start_valid[1] + start_valid[2] +
                            start_valid[3] + start_valid[4];
    assign completion_count = completion_done[0] + completion_done[1] +
                              completion_done[2] + completion_done[3] +
                              completion_done[4];
    assign interconnect_enter_count = ic_enter_count_r;
    assign operation_input_occupancy = queue_occupancy[0] + queue_occupancy[1] +
        queue_occupancy[2] + queue_occupancy[3] + queue_occupancy[4];
    assign operation_execution_occupancy = execution_occupancy[0] +
        execution_occupancy[1] + execution_occupancy[2] +
        execution_occupancy[3] + execution_occupancy[4];
    assign interconnect_occupancy =
        ic_destination_count[0] + ic_destination_count[1] +
        ic_destination_count[2] + ic_destination_count[3] +
        ic_destination_count[4] + ic_execution_count;
    assign overflow = |operation_overflow || |ic_fifo_overflow;

    always @* begin
        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            late_count[comb_index] = 0;
            late_contexts[comb_index] = 0;
            completion_done[comb_index] = 1'b0;
            completion_next_slot[comb_index] = 0;
            ic_enter_context[comb_index] = 0;
            ic_enter_slot[comb_index] = 0;
            ic_push_count[comb_index] = 0;
            ic_push_contexts[comb_index] = 0;
        end
        ic_enter_count_r = 0;
        start_metadata = 0;

        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            if (complete_valid[comb_index]) begin
                completion_done[comb_index] =
                    complete_metadata[comb_index*4 + 3];
                completion_next_slot[comb_index] =
                    complete_metadata[comb_index*4 +: 3];
                if (!completion_done[comb_index] &&
                    completion_next_slot[comb_index] == comb_index) begin
                    late_contexts[comb_index][7:0] =
                        complete_context[comb_index*8 +: 8];
                    late_count[comb_index] = 1;
                end
            end
        end

        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            if (start_valid[comb_index]) begin
                next_pc = context_pc[
                    start_context[comb_index*8 +: 8]] + 1;
                if ((admit_count > 0 &&
                     start_context[comb_index*8 +: 8] == admit_contexts[7:0]) ||
                    (admit_count > 1 &&
                     start_context[comb_index*8 +: 8] == admit_contexts[15:8]))
                    next_pc = 1;
                start_metadata[comb_index*4 + 3] = next_pc == 44;
                if (next_pc != 44)
                    start_metadata[comb_index*4 +: 3] = operation_slot(
                        tta_operation(next_pc[5:0]));
            end
        end

        if (last_operation >= 2 && last_operation <= 6)
            first_active_slot = 1;
        else if (last_operation >= 7 && last_operation <= 8)
            first_active_slot = 2;
        else if (last_operation == 9)
            first_active_slot = 3;
        else if (last_operation >= 10 && last_operation <= 13)
            first_active_slot = 4;
        else
            first_active_slot = 0;

        case (first_active_slot)
            1: begin
                append_interconnect_input(1);
                append_interconnect_input(2);
                append_interconnect_input(3);
                append_interconnect_input(4);
                append_interconnect_input(0);
            end
            2: begin
                append_interconnect_input(2);
                append_interconnect_input(3);
                append_interconnect_input(4);
                append_interconnect_input(0);
                append_interconnect_input(1);
            end
            3: begin
                append_interconnect_input(3);
                append_interconnect_input(4);
                append_interconnect_input(0);
                append_interconnect_input(1);
                append_interconnect_input(2);
            end
            4: begin
                append_interconnect_input(4);
                append_interconnect_input(0);
                append_interconnect_input(1);
                append_interconnect_input(2);
                append_interconnect_input(3);
            end
            default: begin
                append_interconnect_input(0);
                append_interconnect_input(1);
                append_interconnect_input(2);
                append_interconnect_input(3);
                append_interconnect_input(4);
            end
        endcase

        for (ic_input_index = 0; ic_input_index < SLOT_COUNT;
             ic_input_index = ic_input_index + 1) begin
            if (ic_input_index < ic_execution_count) begin
                ic_destination = ic_execution_slot[ic_input_index];
                ic_push_contexts[ic_destination]
                    [ic_push_count[ic_destination]*8 +: 8] =
                        ic_execution_context[ic_input_index];
                ic_push_count[ic_destination] =
                    ic_push_count[ic_destination] + 1;
            end
        end

        failed_arbitration_count = 0;
        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            if (ic_output_valid[comb_index]) begin
                late_contexts[comb_index]
                    [late_count[comb_index]*8 +: 8] =
                        ic_output_context[comb_index*8 +: 8];
                late_count[comb_index] = late_count[comb_index] + 1;
                failed_arbitration_count = failed_arbitration_count +
                    ic_destination_count[comb_index] - 1;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active_count <= 0;
            last_operation <= 0;
            ic_execution_count <= 0;
            for (seq_index = 0; seq_index < MAX_CONTEXTS;
                 seq_index = seq_index + 1)
                context_pc[seq_index] <= 0;
            for (seq_index = 0; seq_index < SLOT_COUNT;
                 seq_index = seq_index + 1) begin
                ic_execution_context[seq_index] <= 0;
                ic_execution_slot[seq_index] <= 0;
            end
        end else if (enable) begin
            next_active = active_count + admit_count - completion_count;
            active_count <= next_active[7:0];
            last_operation <= last_operation == 17 ? 0 : last_operation + 1;

            for (seq_index = 0; seq_index < 2; seq_index = seq_index + 1)
                if (seq_index < admit_count)
                    context_pc[admit_contexts[seq_index*8 +: 8]] <= 0;
            for (seq_index = 0; seq_index < SLOT_COUNT;
                 seq_index = seq_index + 1)
                if (complete_valid[seq_index])
                    context_pc[complete_context[seq_index*8 +: 8]] <=
                        context_pc[complete_context[seq_index*8 +: 8]] + 1;

            for (seq_index = 0; seq_index < SLOT_COUNT;
                 seq_index = seq_index + 1) begin
                ic_execution_context[seq_index] <=
                    ic_enter_context[seq_index];
                ic_execution_slot[seq_index] <= ic_enter_slot[seq_index];
            end
            ic_execution_count <= ic_enter_count_r;
        end
    end
endmodule
