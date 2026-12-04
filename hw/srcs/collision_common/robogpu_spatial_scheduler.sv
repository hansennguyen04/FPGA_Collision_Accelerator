`timescale 1ns / 1ps

module robogpu_spatial_scheduler #(
    parameter integer FUNC_TYPE = 1,
    parameter integer MAX_CONTEXTS = 128,
    parameter integer FUNCTION_UNITS = 4,
    parameter integer QUEUE_DEPTH = 32
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire  [3:0]  submit_count,
    input  wire [63:0]  submit_context_ids,
    input  wire [31:0]  submit_return_axes,
    output reg          busy,
    output reg          done,
    output reg  [31:0]  cycle_count,
    output reg  [31:0]  accepted_count,
    output reg  [31:0]  completed_count,
    output reg  [31:0]  operation_dispatch_count,
    output reg  [31:0]  interconnect_transition_count,
    output reg  [31:0]  failed_arbitration_count,
    output wire [15:0]  operation_input_occupancy,
    output wire [15:0]  operation_execution_occupancy,
    output wire [15:0]  interconnect_occupancy,
    output reg          overflow
);
    localparam integer MAX_SUBMISSIONS = FUNCTION_UNITS * 2;

    reg [1:0] last_function_unit;
    reg running_r;
    reg [1:0] fu_admit_count [0:FUNCTION_UNITS-1];
    reg [15:0] fu_admit_contexts [0:FUNCTION_UNITS-1];
    reg [7:0] fu_admit_axes [0:FUNCTION_UNITS-1];

    wire [2:0] fu_dispatch [0:FUNCTION_UNITS-1];
    wire [2:0] fu_completion [0:FUNCTION_UNITS-1];
    wire [2:0] fu_interconnect [0:FUNCTION_UNITS-1];
    wire [7:0] fu_failed [0:FUNCTION_UNITS-1];
    wire [7:0] fu_active [0:FUNCTION_UNITS-1];
    wire [15:0] fu_input_occupancy [0:FUNCTION_UNITS-1];
    wire [15:0] fu_execution_occupancy [0:FUNCTION_UNITS-1];
    wire [15:0] fu_interconnect_occupancy [0:FUNCTION_UNITS-1];
    wire [FUNCTION_UNITS-1:0] fu_overflow;

    reg [5:0] dispatch_delta;
    reg [5:0] completion_delta;
    reg [5:0] interconnect_delta;
    reg [10:0] failed_delta;
    reg [9:0] total_active;
    reg [15:0] input_occupancy_r;
    reg [15:0] execution_occupancy_r;
    reg [15:0] interconnect_occupancy_r;

    integer comb_fu;
    integer comb_slot;
    integer target_fu;
    integer target_lane;

    always @* begin
        for (comb_fu = 0; comb_fu < FUNCTION_UNITS;
             comb_fu = comb_fu + 1) begin
            fu_admit_count[comb_fu] = 0;
            fu_admit_contexts[comb_fu] = 0;
            fu_admit_axes[comb_fu] = 0;
        end

        for (comb_slot = 0; comb_slot < MAX_SUBMISSIONS;
             comb_slot = comb_slot + 1) begin
            if (comb_slot < submit_count) begin
                target_fu = last_function_unit + (comb_slot >> 1);
                if (target_fu >= FUNCTION_UNITS)
                    target_fu = target_fu - FUNCTION_UNITS;
                target_lane = comb_slot & 1;
                fu_admit_contexts[target_fu][target_lane*8 +: 8] =
                    submit_context_ids[comb_slot*8 +: 8];
                fu_admit_axes[target_fu][target_lane*4 +: 4] =
                    submit_return_axes[comb_slot*4 +: 4];
                fu_admit_count[target_fu] =
                    fu_admit_count[target_fu] + 1;
            end
        end

        dispatch_delta = 0;
        completion_delta = 0;
        interconnect_delta = 0;
        failed_delta = 0;
        total_active = 0;
        input_occupancy_r = 0;
        execution_occupancy_r = 0;
        interconnect_occupancy_r = 0;
        for (comb_fu = 0; comb_fu < FUNCTION_UNITS;
             comb_fu = comb_fu + 1) begin
            dispatch_delta = dispatch_delta + fu_dispatch[comb_fu];
            completion_delta = completion_delta + fu_completion[comb_fu];
            interconnect_delta = interconnect_delta +
                                 fu_interconnect[comb_fu];
            failed_delta = failed_delta + fu_failed[comb_fu];
            total_active = total_active + fu_active[comb_fu];
            input_occupancy_r = input_occupancy_r +
                                fu_input_occupancy[comb_fu];
            execution_occupancy_r = execution_occupancy_r +
                                    fu_execution_occupancy[comb_fu];
            interconnect_occupancy_r = interconnect_occupancy_r +
                                       fu_interconnect_occupancy[comb_fu];
        end
    end

    assign operation_input_occupancy = input_occupancy_r;
    assign operation_execution_occupancy = execution_occupancy_r;
    assign interconnect_occupancy = interconnect_occupancy_r;

    genvar unit;
    generate
        for (unit = 0; unit < FUNCTION_UNITS; unit = unit + 1) begin : units
            if (FUNC_TYPE == 1) begin : tta
                robogpu_tta_function_unit #(
                    .MAX_CONTEXTS(MAX_CONTEXTS),
                    .QUEUE_DEPTH(QUEUE_DEPTH)
                ) function_unit (
                    .clk(clk), .rst_n(rst_n), .enable(1'b1),
                    .admit_count(fu_admit_count[unit]),
                    .admit_contexts(fu_admit_contexts[unit]),
                    .dispatch_count(fu_dispatch[unit]),
                    .completion_count(fu_completion[unit]),
                    .interconnect_enter_count(fu_interconnect[unit]),
                    .failed_arbitration_count(fu_failed[unit]),
                    .active_count(fu_active[unit]),
                    .operation_input_occupancy(fu_input_occupancy[unit]),
                    .operation_execution_occupancy(
                        fu_execution_occupancy[unit]),
                    .interconnect_occupancy(
                        fu_interconnect_occupancy[unit]),
                    .overflow(fu_overflow[unit])
                );
            end else begin : robocore
                robogpu_robocore_function_unit #(
                    .MAX_CONTEXTS(MAX_CONTEXTS),
                    .QUEUE_DEPTH(QUEUE_DEPTH)
                ) function_unit (
                    .clk(clk), .rst_n(rst_n), .enable(1'b1),
                    .admit_count(fu_admit_count[unit]),
                    .admit_contexts(fu_admit_contexts[unit]),
                    .admit_return_axes(fu_admit_axes[unit]),
                    .dispatch_count(fu_dispatch[unit]),
                    .completion_count(fu_completion[unit]),
                    .failed_arbitration_count(fu_failed[unit]),
                    .active_count(fu_active[unit]),
                    .operation_input_occupancy(fu_input_occupancy[unit]),
                    .operation_execution_occupancy(
                        fu_execution_occupancy[unit]),
                    .overflow(fu_overflow[unit])
                );
                assign fu_interconnect[unit] = 0;
                assign fu_interconnect_occupancy[unit] = 0;
            end
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0;
            done <= 1'b0;
            cycle_count <= 0;
            accepted_count <= 0;
            completed_count <= 0;
            operation_dispatch_count <= 0;
            interconnect_transition_count <= 0;
            failed_arbitration_count <= 0;
            overflow <= 1'b0;
            running_r <= 1'b0;
            last_function_unit <= 0;
        end else begin
            done <= 1'b0;
            last_function_unit <= last_function_unit == FUNCTION_UNITS - 1 ?
                                  0 : last_function_unit + 1;

            if (submit_count != 0)
                running_r <= 1'b1;
            if (running_r || submit_count != 0) begin
                busy <= 1'b1;
                cycle_count <= cycle_count + 1;
            end

            accepted_count <= accepted_count + submit_count;
            completed_count <= completed_count + completion_delta;
            operation_dispatch_count <= operation_dispatch_count +
                                        dispatch_delta;
            interconnect_transition_count <=
                interconnect_transition_count + interconnect_delta;
            failed_arbitration_count <= failed_arbitration_count +
                                        failed_delta;
            overflow <= overflow || |fu_overflow ||
                        submit_count > MAX_SUBMISSIONS;

            if (running_r && submit_count == 0 && completion_delta != 0 &&
                total_active == completion_delta) begin
                done <= 1'b1;
                busy <= 1'b0;
                running_r <= 1'b0;
            end
        end
    end
endmodule
