`timescale 1ns / 1ps

module robogpu_tta_spatial_tb;
    reg clk = 0;
    reg rst_n = 0;
    reg [3:0] submit_count = 0;
    reg [63:0] submit_context_ids = 0;
    reg [31:0] submit_return_axes = 0;

    wire reference_busy;
    wire reference_done;
    wire [31:0] reference_cycles;
    wire [31:0] reference_accepted;
    wire [31:0] reference_completed;
    wire [31:0] reference_dispatches;
    wire [31:0] reference_interconnect;
    wire [31:0] reference_failed;

    wire [2:0] spatial_dispatch;
    wire [2:0] spatial_completion;
    wire [2:0] spatial_interconnect;
    wire [2:0] spatial_failed;
    wire [7:0] spatial_active;
    wire spatial_overflow;
    wire [15:0] unused_input_occupancy;
    wire [15:0] unused_execution_occupancy;
    wire [15:0] unused_ic_occupancy;

    reg [31:0] spatial_cycles = 0;
    reg [31:0] spatial_accepted = 0;
    reg [31:0] spatial_completed = 0;
    reg [31:0] spatial_dispatches = 0;
    reg [31:0] spatial_interconnects = 0;
    reg [31:0] spatial_failures = 0;
    reg spatial_running = 0;
    reg spatial_done = 0;
    integer next_context = 0;
    integer index;

    robogpu_rt_scheduler #(
        .FUNC_TYPE(1), .MAX_CONTEXTS(8), .FUNCTION_UNITS(1),
        .TRACE_ENABLE(0)
    ) reference (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes),
        .busy(reference_busy), .done(reference_done),
        .cycle_count(reference_cycles),
        .accepted_count(reference_accepted),
        .completed_count(reference_completed),
        .operation_dispatch_count(reference_dispatches),
        .interconnect_transition_count(reference_interconnect),
        .failed_arbitration_count(reference_failed)
    );

    robogpu_tta_function_unit #(
        .MAX_CONTEXTS(8), .QUEUE_DEPTH(8)
    ) spatial (
        .clk(clk), .rst_n(rst_n), .enable(rst_n),
        .admit_count(submit_count[1:0]),
        .admit_contexts(submit_context_ids[15:0]),
        .dispatch_count(spatial_dispatch),
        .completion_count(spatial_completion),
        .interconnect_enter_count(spatial_interconnect),
        .failed_arbitration_count(spatial_failed),
        .active_count(spatial_active),
        .operation_input_occupancy(unused_input_occupancy),
        .operation_execution_occupancy(unused_execution_occupancy),
        .interconnect_occupancy(unused_ic_occupancy),
        .overflow(spatial_overflow)
    );

    always #5 clk = ~clk;

    always @(posedge clk) begin
        if ($test$plusargs("trace_context_zero") ||
            $test$plusargs("trace_context_two")) begin
            for (index = 0; index < spatial.ic_enter_count_r;
                 index = index + 1)
                if (spatial.ic_enter_context[index] == 2)
                    $display("SPATIAL IC ENTER cycle=%0d uid=2 dest=%0d valids=%b contexts=%h first=%0d",
                             spatial_cycles, spatial.ic_enter_slot[index],
                             spatial.complete_valid,
                             spatial.complete_context,
                             spatial.first_active_slot);
            for (index = 0; index < 5; index = index + 1) begin
                if (spatial.start_valid[index] &&
                    (($test$plusargs("trace_context_zero") &&
                      spatial.start_context[index*8 +: 8] == 0) ||
                     ($test$plusargs("trace_context_two") &&
                      spatial.start_context[index*8 +: 8] == 2)))
                    $display("SPATIAL START cycle=%0d uid=%0d slot=%0d pc=%0d",
                             spatial_cycles,
                             spatial.start_context[index*8 +: 8], index,
                             spatial.context_pc[
                                 spatial.start_context[index*8 +: 8]]);
                if (spatial.complete_valid[index] &&
                    (($test$plusargs("trace_context_zero") &&
                      spatial.complete_context[index*8 +: 8] == 0) ||
                     ($test$plusargs("trace_context_two") &&
                      spatial.complete_context[index*8 +: 8] == 2)))
                    $display("SPATIAL COMPLETE cycle=%0d uid=%0d slot=%0d pc=%0d next=%0d done=%0d",
                             spatial_cycles,
                             spatial.complete_context[index*8 +: 8], index,
                             spatial.context_pc[
                                 spatial.complete_context[index*8 +: 8]],
                             spatial.completion_next_slot[index],
                             spatial.completion_done[index]);
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spatial_cycles <= 0;
            spatial_accepted <= 0;
            spatial_completed <= 0;
            spatial_dispatches <= 0;
            spatial_interconnects <= 0;
            spatial_failures <= 0;
            spatial_running <= 0;
            spatial_done <= 0;
        end else begin
            spatial_done <= 0;
            if (submit_count != 0)
                spatial_running <= 1;
            if (spatial_running || submit_count != 0)
                spatial_cycles <= spatial_cycles + 1;
            spatial_accepted <= spatial_accepted + submit_count;
            spatial_completed <= spatial_completed + spatial_completion;
            spatial_dispatches <= spatial_dispatches + spatial_dispatch;
            spatial_interconnects <= spatial_interconnects + spatial_interconnect;
            spatial_failures <= spatial_failures + spatial_failed;
            if (spatial_running && submit_count == 0 &&
                spatial_completion != 0 &&
                spatial_active == spatial_completion) begin
                spatial_done <= 1;
                spatial_running <= 0;
            end
        end
    end

    initial begin
        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1;
        while (next_context < 8) begin
            submit_count = 2;
            submit_context_ids = 0;
            for (index = 0; index < 2; index = index + 1)
                submit_context_ids[index*8 +: 8] = next_context + index;
            next_context = next_context + 2;
            @(negedge clk);
        end
        submit_count = 0;
        submit_context_ids = 0;

        fork
            begin
                wait (reference_done);
                #1;
                if (!spatial_done)
                    wait (spatial_done);
                #1;
                if (spatial_cycles != reference_cycles ||
                    spatial_accepted != reference_accepted ||
                    spatial_completed != reference_completed ||
                    spatial_dispatches != reference_dispatches ||
                    spatial_interconnects != reference_interconnect ||
                    spatial_failures != reference_failed || spatial_overflow)
                    begin
                        for (index = 0; index < 8; index = index + 1)
                            $display("context %0d final pc=%0d", index,
                                     spatial.context_pc[index]);
                        $fatal(1,
                            "spatial mismatch cycles %0d/%0d dispatch %0d/%0d ic %0d/%0d done %0d/%0d",
                            spatial_cycles, reference_cycles,
                            spatial_dispatches, reference_dispatches,
                            spatial_interconnects, reference_interconnect,
                            spatial_completed, reference_completed);
                    end
                $display("ROBOGPU TTA SPATIAL PASS: cycles=%0d dispatches=%0d interconnect=%0d",
                         spatial_cycles, spatial_dispatches,
                         spatial_interconnects);
                $finish;
            end
            begin
                repeat (2000) @(posedge clk);
                $fatal(1, "spatial scheduler timed out");
            end
        join_any
    end
endmodule
