`timescale 1ns / 1ps

module robogpu_robocore_function_unit #(
    parameter integer MAX_CONTEXTS = 128,
    parameter integer QUEUE_DEPTH = 32
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         enable,
    input  wire  [1:0]  admit_count,
    input  wire [15:0]  admit_contexts,
    input  wire  [7:0]  admit_return_axes,
    output wire  [2:0]  dispatch_count,
    output wire  [2:0]  completion_count,
    output wire  [7:0]  failed_arbitration_count,
    output reg   [7:0]  active_count,
    output wire [15:0]  operation_input_occupancy,
    output wire [15:0]  operation_execution_occupancy,
    output wire         overflow
);
    localparam integer SLOT_RETURN = 0;
    localparam integer SLOT_CLUSTER_A = 1;
    localparam integer SLOT_CLUSTER_B = 2;
    localparam integer SLOT_CLUSTER_C = 3;
    localparam integer SLOT_COUNT = 4;

    reg [4:0] context_pc [0:MAX_CONTEXTS-1];
    reg [3:0] context_axis [0:MAX_CONTEXTS-1];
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

    reg [3:0] early_count [0:SLOT_COUNT-1];
    reg [63:0] early_contexts [0:SLOT_COUNT-1];
    reg [3:0] late_count [0:SLOT_COUNT-1];
    reg [63:0] late_contexts [0:SLOT_COUNT-1];
    reg [SLOT_COUNT-1:0] completion_done;
    reg [2:0] completion_next_slot [0:SLOT_COUNT-1];
    reg [2:0] first_active_slot;

    integer comb_index;
    integer seq_index;
    integer next_pc;
    integer next_active;
    integer source_rank;
    integer destination_rank;
    integer start_axis;
    integer route_index;

    function automatic [2:0] next_slot;
        input [3:0] axis;
        input [4:0] pc;
        begin
            if (pc <= 6 && pc <= axis)
                next_slot = SLOT_CLUSTER_A;
            else if (pc <= axis)
                next_slot = SLOT_CLUSTER_B;
            else
                next_slot = SLOT_RETURN;
        end
    endfunction

    function automatic integer scan_rank;
        input integer slot_id;
        input integer first_slot;
        integer rank;
        begin
            rank = slot_id - first_slot;
            if (rank < 0)
                rank = rank + SLOT_COUNT;
            scan_rank = rank;
        end
    endfunction

    task automatic append_completion;
        input integer source;
        integer destination;
        begin
            if (complete_valid[source] && !completion_done[source]) begin
                destination = completion_next_slot[source];
                source_rank = scan_rank(source, first_active_slot);
                destination_rank = scan_rank(destination, first_active_slot);
                if (destination != source &&
                    destination_rank > source_rank) begin
                    early_contexts[destination]
                        [early_count[destination]*8 +: 8] =
                            complete_context[source*8 +: 8];
                    early_count[destination] = early_count[destination] + 1;
                end else begin
                    late_contexts[destination]
                        [late_count[destination]*8 +: 8] =
                            complete_context[source*8 +: 8];
                    late_count[destination] = late_count[destination] + 1;
                end
            end
        end
    endtask

    robogpu_op_pipeline #(
        .LATENCY(1), .QUEUE_DEPTH(QUEUE_DEPTH),
        .MAX_EARLY_INPUTS(4), .MAX_LATE_INPUTS(4)
    ) return_unit (
        .clk(clk), .rst_n(rst_n),
        .early_count(early_count[SLOT_RETURN]),
        .early_contexts(early_contexts[SLOT_RETURN]),
        .late_count(late_count[SLOT_RETURN]),
        .late_contexts(late_contexts[SLOT_RETURN]),
        .start_metadata(start_metadata[SLOT_RETURN*4 +: 4]),
        .start_valid(start_valid[SLOT_RETURN]),
        .start_context(start_context[SLOT_RETURN*8 +: 8]),
        .complete_valid(complete_valid[SLOT_RETURN]),
        .complete_context(complete_context[SLOT_RETURN*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_RETURN*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_RETURN]),
        .execution_occupancy(execution_occupancy[SLOT_RETURN]),
        .overflow(operation_overflow[SLOT_RETURN])
    );

    robogpu_op_pipeline #(
        .LATENCY(16), .QUEUE_DEPTH(QUEUE_DEPTH),
        .MAX_EARLY_INPUTS(4), .MAX_LATE_INPUTS(4)
    ) cluster_a (
        .clk(clk), .rst_n(rst_n),
        .early_count(early_count[SLOT_CLUSTER_A]),
        .early_contexts(early_contexts[SLOT_CLUSTER_A]),
        .late_count(late_count[SLOT_CLUSTER_A]),
        .late_contexts(late_contexts[SLOT_CLUSTER_A]),
        .start_metadata(start_metadata[SLOT_CLUSTER_A*4 +: 4]),
        .start_valid(start_valid[SLOT_CLUSTER_A]),
        .start_context(start_context[SLOT_CLUSTER_A*8 +: 8]),
        .complete_valid(complete_valid[SLOT_CLUSTER_A]),
        .complete_context(complete_context[SLOT_CLUSTER_A*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_CLUSTER_A*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_CLUSTER_A]),
        .execution_occupancy(execution_occupancy[SLOT_CLUSTER_A]),
        .overflow(operation_overflow[SLOT_CLUSTER_A])
    );

    robogpu_op_pipeline #(
        .LATENCY(16), .QUEUE_DEPTH(QUEUE_DEPTH),
        .MAX_EARLY_INPUTS(4), .MAX_LATE_INPUTS(4)
    ) cluster_b (
        .clk(clk), .rst_n(rst_n),
        .early_count(early_count[SLOT_CLUSTER_B]),
        .early_contexts(early_contexts[SLOT_CLUSTER_B]),
        .late_count(late_count[SLOT_CLUSTER_B]),
        .late_contexts(late_contexts[SLOT_CLUSTER_B]),
        .start_metadata(start_metadata[SLOT_CLUSTER_B*4 +: 4]),
        .start_valid(start_valid[SLOT_CLUSTER_B]),
        .start_context(start_context[SLOT_CLUSTER_B*8 +: 8]),
        .complete_valid(complete_valid[SLOT_CLUSTER_B]),
        .complete_context(complete_context[SLOT_CLUSTER_B*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_CLUSTER_B*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_CLUSTER_B]),
        .execution_occupancy(execution_occupancy[SLOT_CLUSTER_B]),
        .overflow(operation_overflow[SLOT_CLUSTER_B])
    );

    robogpu_op_pipeline #(
        .LATENCY(16), .QUEUE_DEPTH(QUEUE_DEPTH),
        .MAX_EARLY_INPUTS(4), .MAX_LATE_INPUTS(4)
    ) cluster_c (
        .clk(clk), .rst_n(rst_n),
        .early_count(early_count[SLOT_CLUSTER_C]),
        .early_contexts(early_contexts[SLOT_CLUSTER_C]),
        .late_count(late_count[SLOT_CLUSTER_C]),
        .late_contexts(late_contexts[SLOT_CLUSTER_C]),
        .start_metadata(start_metadata[SLOT_CLUSTER_C*4 +: 4]),
        .start_valid(start_valid[SLOT_CLUSTER_C]),
        .start_context(start_context[SLOT_CLUSTER_C*8 +: 8]),
        .complete_valid(complete_valid[SLOT_CLUSTER_C]),
        .complete_context(complete_context[SLOT_CLUSTER_C*8 +: 8]),
        .complete_metadata(complete_metadata[SLOT_CLUSTER_C*4 +: 4]),
        .queue_occupancy(queue_occupancy[SLOT_CLUSTER_C]),
        .execution_occupancy(execution_occupancy[SLOT_CLUSTER_C]),
        .overflow(operation_overflow[SLOT_CLUSTER_C])
    );

    assign dispatch_count = start_valid[0] + start_valid[1] +
                            start_valid[2] + start_valid[3];
    assign completion_count = completion_done[0] + completion_done[1] +
                              completion_done[2] + completion_done[3];
    assign failed_arbitration_count = 8'd0;
    assign operation_input_occupancy = queue_occupancy[0] +
        queue_occupancy[1] + queue_occupancy[2] + queue_occupancy[3];
    assign operation_execution_occupancy = execution_occupancy[0] +
        execution_occupancy[1] + execution_occupancy[2] +
        execution_occupancy[3];
    assign overflow = |operation_overflow;

    always @* begin
        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            early_count[comb_index] = 0;
            early_contexts[comb_index] = 0;
            late_count[comb_index] = 0;
            late_contexts[comb_index] = 0;
            completion_done[comb_index] = 1'b0;
            completion_next_slot[comb_index] = 0;
        end

        early_count[SLOT_CLUSTER_C] = admit_count;
        early_contexts[SLOT_CLUSTER_C][15:0] = admit_contexts;
        start_metadata = 0;

        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            if (complete_valid[comb_index]) begin
                completion_done[comb_index] =
                    complete_metadata[comb_index*4 + 3];
                completion_next_slot[comb_index] =
                    complete_metadata[comb_index*4 +: 3];
            end
        end

        for (comb_index = 0; comb_index < SLOT_COUNT;
             comb_index = comb_index + 1) begin
            if (start_valid[comb_index]) begin
                next_pc = context_pc[
                    start_context[comb_index*8 +: 8]] + 1;
                start_axis = context_axis[
                    start_context[comb_index*8 +: 8]];
                for (route_index = 0; route_index < SLOT_COUNT;
                     route_index = route_index + 1)
                    if (complete_valid[route_index] &&
                        start_context[comb_index*8 +: 8] ==
                            complete_context[route_index*8 +: 8])
                        next_pc = next_pc + 1;
                if (admit_count > 0 &&
                    start_context[comb_index*8 +: 8] == admit_contexts[7:0]) begin
                    next_pc = 1;
                    start_axis = admit_return_axes[3:0];
                end else if (admit_count > 1 &&
                    start_context[comb_index*8 +: 8] == admit_contexts[15:8]) begin
                    next_pc = 1;
                    start_axis = admit_return_axes[7:4];
                end
                start_metadata[comb_index*4 + 3] =
                    (start_axis < 15 && next_pc == start_axis + 2) ||
                    (start_axis == 15 && next_pc == 16);
                if (!start_metadata[comb_index*4 + 3])
                    start_metadata[comb_index*4 +: 3] = next_slot(
                        start_axis[3:0], next_pc[4:0]);
            end
        end

        if (last_operation >= 15)
            first_active_slot = last_operation - 14;
        else
            first_active_slot = SLOT_RETURN;

        case (first_active_slot)
            1: begin
                append_completion(1);
                append_completion(2);
                append_completion(3);
                append_completion(0);
            end
            2: begin
                append_completion(2);
                append_completion(3);
                append_completion(0);
                append_completion(1);
            end
            3: begin
                append_completion(3);
                append_completion(0);
                append_completion(1);
                append_completion(2);
            end
            default: begin
                append_completion(0);
                append_completion(1);
                append_completion(2);
                append_completion(3);
            end
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active_count <= 0;
            last_operation <= 0;
            for (seq_index = 0; seq_index < MAX_CONTEXTS;
                 seq_index = seq_index + 1) begin
                context_pc[seq_index] <= 0;
                context_axis[seq_index] <= 15;
            end
        end else if (enable) begin
            next_active = active_count + admit_count - completion_count;
            active_count <= next_active[7:0];
            last_operation <= last_operation == 17 ? 0 : last_operation + 1;

            for (seq_index = 0; seq_index < 2; seq_index = seq_index + 1) begin
                if (seq_index < admit_count) begin
                    context_pc[admit_contexts[seq_index*8 +: 8]] <= 0;
                    context_axis[admit_contexts[seq_index*8 +: 8]] <=
                        admit_return_axes[seq_index*4 +: 4];
                end
            end
            for (seq_index = 0; seq_index < SLOT_COUNT;
                 seq_index = seq_index + 1)
                if (complete_valid[seq_index])
                    context_pc[complete_context[seq_index*8 +: 8]] <=
                        context_pc[complete_context[seq_index*8 +: 8]] + 1;
        end
    end
endmodule
