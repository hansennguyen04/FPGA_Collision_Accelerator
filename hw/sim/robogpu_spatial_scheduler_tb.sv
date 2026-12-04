`timescale 1ns / 1ps

module robogpu_spatial_scheduler_tb #(
    parameter integer TEST_CONTEXTS = 128,
    parameter integer TEST_QUEUE_DEPTH = 32
);
    reg clk = 0;
    reg rst_n = 0;
    reg [3:0] submit_count = 0;
    reg [63:0] submit_context_ids = 0;
    reg [31:0] submit_return_axes = 0;

    wire tta_reference_done;
    wire [31:0] tta_reference_cycles;
    wire [31:0] tta_reference_accepted;
    wire [31:0] tta_reference_completed;
    wire [31:0] tta_reference_dispatches;
    wire [31:0] tta_reference_interconnect;
    wire [31:0] tta_reference_failed;
    wire tta_spatial_done;
    wire [31:0] tta_spatial_cycles;
    wire [31:0] tta_spatial_accepted;
    wire [31:0] tta_spatial_completed;
    wire [31:0] tta_spatial_dispatches;
    wire [31:0] tta_spatial_interconnect;
    wire [31:0] tta_spatial_failed;
    wire tta_spatial_overflow;
    wire [15:0] tta_spatial_inputs;
    wire [15:0] tta_spatial_execution;
    wire [15:0] tta_spatial_ic_occupancy;

    wire robo_reference_done;
    wire [31:0] robo_reference_cycles;
    wire [31:0] robo_reference_accepted;
    wire [31:0] robo_reference_completed;
    wire [31:0] robo_reference_dispatches;
    wire [31:0] robo_reference_interconnect;
    wire [31:0] robo_reference_failed;
    wire robo_spatial_done;
    wire [31:0] robo_spatial_cycles;
    wire [31:0] robo_spatial_accepted;
    wire [31:0] robo_spatial_completed;
    wire [31:0] robo_spatial_dispatches;
    wire [31:0] robo_spatial_interconnect;
    wire [31:0] robo_spatial_failed;
    wire robo_spatial_overflow;
    wire [15:0] robo_spatial_inputs;
    wire [15:0] robo_spatial_execution;
    wire [15:0] robo_spatial_ic_occupancy;

    integer next_context = 0;
    integer index;
    integer check_fu;
    integer check_op;
    integer check_lane;
    integer reference_inputs;
    integer reference_execution;
    integer reference_ic_occupancy;
    integer tta_spatial_trace;
    integer robo_spatial_trace;

    function automatic integer tta_slot_operation;
        input integer slot;
        begin
            case (slot)
                0: tta_slot_operation = 1;
                1: tta_slot_operation = 6;
                2: tta_slot_operation = 8;
                3: tta_slot_operation = 9;
                default: tta_slot_operation = 13;
            endcase
        end
    endfunction

    robogpu_rt_scheduler #(
        .FUNC_TYPE(1), .MAX_CONTEXTS(TEST_CONTEXTS), .FUNCTION_UNITS(4),
        .TRACE_ENABLE(1)
    ) tta_reference (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(),
        .done(tta_reference_done), .cycle_count(tta_reference_cycles),
        .accepted_count(tta_reference_accepted),
        .completed_count(tta_reference_completed),
        .operation_dispatch_count(tta_reference_dispatches),
        .interconnect_transition_count(tta_reference_interconnect),
        .failed_arbitration_count(tta_reference_failed)
    );

    robogpu_spatial_scheduler #(
        .FUNC_TYPE(1), .MAX_CONTEXTS(TEST_CONTEXTS), .FUNCTION_UNITS(4),
        .QUEUE_DEPTH(TEST_QUEUE_DEPTH)
    ) tta_spatial (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(),
        .done(tta_spatial_done), .cycle_count(tta_spatial_cycles),
        .accepted_count(tta_spatial_accepted),
        .completed_count(tta_spatial_completed),
        .operation_dispatch_count(tta_spatial_dispatches),
        .interconnect_transition_count(tta_spatial_interconnect),
        .failed_arbitration_count(tta_spatial_failed),
        .operation_input_occupancy(tta_spatial_inputs),
        .operation_execution_occupancy(tta_spatial_execution),
        .interconnect_occupancy(tta_spatial_ic_occupancy),
        .overflow(tta_spatial_overflow)
    );

    robogpu_rt_scheduler #(
        .FUNC_TYPE(0), .MAX_CONTEXTS(TEST_CONTEXTS), .FUNCTION_UNITS(4),
        .TRACE_ENABLE(1)
    ) robo_reference (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(),
        .done(robo_reference_done), .cycle_count(robo_reference_cycles),
        .accepted_count(robo_reference_accepted),
        .completed_count(robo_reference_completed),
        .operation_dispatch_count(robo_reference_dispatches),
        .interconnect_transition_count(robo_reference_interconnect),
        .failed_arbitration_count(robo_reference_failed)
    );

    robogpu_spatial_scheduler #(
        .FUNC_TYPE(0), .MAX_CONTEXTS(TEST_CONTEXTS), .FUNCTION_UNITS(4),
        .QUEUE_DEPTH(TEST_QUEUE_DEPTH)
    ) robo_spatial (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(),
        .done(robo_spatial_done), .cycle_count(robo_spatial_cycles),
        .accepted_count(robo_spatial_accepted),
        .completed_count(robo_spatial_completed),
        .operation_dispatch_count(robo_spatial_dispatches),
        .interconnect_transition_count(robo_spatial_interconnect),
        .failed_arbitration_count(robo_spatial_failed),
        .operation_input_occupancy(robo_spatial_inputs),
        .operation_execution_occupancy(robo_spatial_execution),
        .interconnect_occupancy(robo_spatial_ic_occupancy),
        .overflow(robo_spatial_overflow)
    );

    always #5 clk = ~clk;

    initial begin
        tta_spatial_trace = $fopen("/tmp/robogpu_spatial_tta_ops.csv", "w");
        robo_spatial_trace = $fopen(
            "/tmp/robogpu_spatial_robocore_ops.csv", "w");
    end

    genvar trace_fu;
    generate
        for (trace_fu = 0; trace_fu < 4;
             trace_fu = trace_fu + 1) begin : trace_units
            integer trace_slot;
            always @(posedge clk) begin
                if (rst_n) begin
                    for (trace_slot = 0; trace_slot < 5;
                         trace_slot = trace_slot + 1)
                        if (tta_spatial.units[trace_fu].tta.function_unit
                                .start_valid[trace_slot])
                            $fdisplay(tta_spatial_trace, "%0d,%0d,%0d,%0d",
                                tta_spatial_cycles, trace_fu,
                                tta_spatial.units[trace_fu].tta.function_unit
                                    .start_context[trace_slot*8 +: 8],
                                tta_slot_operation(trace_slot));
                    for (trace_slot = 0; trace_slot < 4;
                         trace_slot = trace_slot + 1)
                        if (robo_spatial.units[trace_fu].robocore.function_unit
                                .start_valid[trace_slot])
                            $fdisplay(robo_spatial_trace, "%0d,%0d,%0d,%0d",
                                robo_spatial_cycles, trace_fu,
                                robo_spatial.units[trace_fu].robocore
                                    .function_unit.start_context[
                                        trace_slot*8 +: 8],
                                14 + trace_slot);
                end
            end
        end
    endgenerate

    always @(negedge clk) begin
        if (rst_n) begin
            if (tta_spatial_cycles != tta_reference_cycles ||
                tta_spatial_accepted != tta_reference_accepted ||
                tta_spatial_completed != tta_reference_completed ||
                tta_spatial_dispatches != tta_reference_dispatches ||
                tta_spatial_interconnect != tta_reference_interconnect ||
                tta_spatial_failed != tta_reference_failed)
                $fatal(1,
                    "cycle-by-cycle TTA counter mismatch at cycle %0d: done %0d/%0d dispatch %0d/%0d IC %0d/%0d fail %0d/%0d",
                    tta_reference_cycles, tta_spatial_completed,
                    tta_reference_completed, tta_spatial_dispatches,
                    tta_reference_dispatches, tta_spatial_interconnect,
                    tta_reference_interconnect, tta_spatial_failed,
                    tta_reference_failed);

            reference_inputs = 0;
            reference_execution = 0;
            reference_ic_occupancy = 0;
            for (check_fu = 0; check_fu < 4; check_fu = check_fu + 1) begin
                for (check_op = 0; check_op < 5; check_op = check_op + 1) begin
                    reference_inputs = reference_inputs +
                        tta_reference.op_queue_count[check_fu][check_op];
                    reference_execution = reference_execution +
                        tta_reference.op_execution_count[check_fu][check_op];
                end
                reference_ic_occupancy = reference_ic_occupancy +
                    tta_reference.ic_input_count[check_fu] +
                    tta_reference.ic_output_count[check_fu];
                for (check_lane = 0; check_lane < 18;
                     check_lane = check_lane + 1)
                    if (tta_reference.ic_execution_valid[check_fu][check_lane])
                        reference_ic_occupancy = reference_ic_occupancy + 1;
            end
            if (tta_spatial_inputs != reference_inputs ||
                tta_spatial_execution != reference_execution ||
                tta_spatial_ic_occupancy != reference_ic_occupancy)
                $fatal(1,
                    "cycle-by-cycle TTA occupancy mismatch at cycle %0d: input %0d/%0d execution %0d/%0d IC %0d/%0d",
                    tta_reference_cycles, tta_spatial_inputs,
                    reference_inputs, tta_spatial_execution,
                    reference_execution, tta_spatial_ic_occupancy,
                    reference_ic_occupancy);

            if (robo_spatial_cycles != robo_reference_cycles ||
                robo_spatial_accepted != robo_reference_accepted ||
                robo_spatial_completed != robo_reference_completed ||
                robo_spatial_dispatches != robo_reference_dispatches ||
                robo_spatial_interconnect != robo_reference_interconnect ||
                robo_spatial_failed != robo_reference_failed)
                $fatal(1,
                       "cycle-by-cycle RoboCore counter mismatch at cycle %0d",
                       robo_reference_cycles);

            reference_inputs = 0;
            reference_execution = 0;
            for (check_fu = 0; check_fu < 4; check_fu = check_fu + 1)
                for (check_op = 0; check_op < 4; check_op = check_op + 1) begin
                    reference_inputs = reference_inputs +
                        robo_reference.op_queue_count[check_fu][check_op];
                    reference_execution = reference_execution +
                        robo_reference.op_execution_count[check_fu][check_op];
                end
            if (robo_spatial_inputs != reference_inputs ||
                robo_spatial_execution != reference_execution ||
                robo_spatial_ic_occupancy != 0)
                $fatal(1,
                    "cycle-by-cycle RoboCore occupancy mismatch at cycle %0d: input %0d/%0d execution %0d/%0d",
                    robo_reference_cycles, robo_spatial_inputs,
                    reference_inputs, robo_spatial_execution,
                    reference_execution);
        end
    end

    initial begin
        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1;
        while (next_context < TEST_CONTEXTS) begin
            submit_count = 8;
            submit_context_ids = 0;
            submit_return_axes = 0;
            for (index = 0; index < 8; index = index + 1) begin
                submit_context_ids[index*8 +: 8] = next_context + index;
                submit_return_axes[index*4 +: 4] =
                    ((next_context + index) % 15) + 1;
            end
            next_context = next_context + 8;
            @(negedge clk);
        end
        submit_count = 0;
        submit_context_ids = 0;
        submit_return_axes = 0;
    end

    initial begin
        wait (rst_n);
        wait (tta_reference_done);
        wait (tta_spatial_done);
        #1;
        if (tta_spatial_cycles != tta_reference_cycles ||
            tta_spatial_accepted != tta_reference_accepted ||
            tta_spatial_completed != tta_reference_completed ||
            tta_spatial_dispatches != tta_reference_dispatches ||
            tta_spatial_interconnect != tta_reference_interconnect ||
            tta_spatial_failed != tta_reference_failed ||
            tta_spatial_overflow)
            $fatal(1,
                "four-FU TTA mismatch cycles %0d/%0d dispatch %0d/%0d IC %0d/%0d",
                tta_spatial_cycles, tta_reference_cycles,
                tta_spatial_dispatches, tta_reference_dispatches,
                tta_spatial_interconnect, tta_reference_interconnect);
        $display("ROBOGPU FOUR-FU TTA PASS: cycles=%0d dispatches=%0d interconnect=%0d retries=%0d",
                 tta_spatial_cycles, tta_spatial_dispatches,
                 tta_spatial_interconnect, tta_spatial_failed);
    end

    initial begin
        wait (rst_n);
        wait (robo_reference_done);
        wait (robo_spatial_done);
        #1;
        if (robo_spatial_cycles != robo_reference_cycles ||
            robo_spatial_accepted != robo_reference_accepted ||
            robo_spatial_completed != robo_reference_completed ||
            robo_spatial_dispatches != robo_reference_dispatches ||
            robo_spatial_interconnect != robo_reference_interconnect ||
            robo_spatial_failed != robo_reference_failed ||
            robo_spatial_overflow)
            $fatal(1,
                "four-FU RoboCore mismatch cycles %0d/%0d dispatch %0d/%0d",
                robo_spatial_cycles, robo_reference_cycles,
                robo_spatial_dispatches, robo_reference_dispatches);
        $display("ROBOGPU FOUR-FU ROBOCORE PASS: cycles=%0d dispatches=%0d",
                 robo_spatial_cycles, robo_spatial_dispatches);
        wait (tta_spatial_done);
        #10;
        $fclose(tta_spatial_trace);
        $fclose(robo_spatial_trace);
        $finish;
    end

    initial begin
        repeat (8000) @(posedge clk);
        $fatal(1, "four-FU spatial scheduler timed out");
    end
endmodule
