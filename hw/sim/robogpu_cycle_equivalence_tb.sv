`timescale 1ns / 1ps

module robogpu_cycle_equivalence_tb;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg [3:0] submit_count = 4'd0;
    reg [63:0] submit_context_ids = 64'd0;
    reg [31:0] submit_return_axes = 32'd0;

    wire tta_busy, tta_done, robo_busy, robo_done;
    wire [31:0] tta_cycles, tta_accepted, tta_completed, tta_dispatches;
    wire [31:0] tta_transitions, tta_failed_arbitrations;
    wire [31:0] robo_cycles, robo_accepted, robo_completed, robo_dispatches;
    wire [31:0] robo_transitions, robo_failed_arbitrations;
    wire contention_busy, contention_done;
    wire [31:0] contention_cycles, contention_accepted, contention_completed;
    wire [31:0] contention_dispatches, contention_transitions;
    wire [31:0] contention_failed_arbitrations;

    always #5 clk = ~clk;

    robogpu_rt_scheduler #(.FUNC_TYPE(1), .TRACE_ENABLE(1)) tta (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(tta_busy),
        .done(tta_done), .cycle_count(tta_cycles),
        .accepted_count(tta_accepted), .completed_count(tta_completed),
        .operation_dispatch_count(tta_dispatches),
        .interconnect_transition_count(tta_transitions),
        .failed_arbitration_count(tta_failed_arbitrations));

    robogpu_rt_scheduler #(.FUNC_TYPE(0), .TRACE_ENABLE(1)) robocore (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(robo_busy),
        .done(robo_done), .cycle_count(robo_cycles),
        .accepted_count(robo_accepted), .completed_count(robo_completed),
        .operation_dispatch_count(robo_dispatches),
        .interconnect_transition_count(robo_transitions),
        .failed_arbitration_count(robo_failed_arbitrations));

    robogpu_rt_scheduler #(.FUNC_TYPE(2), .TRACE_ENABLE(1)) contention (
        .clk(clk), .rst_n(rst_n), .submit_count(submit_count),
        .submit_context_ids(submit_context_ids),
        .submit_return_axes(submit_return_axes), .busy(contention_busy),
        .done(contention_done), .cycle_count(contention_cycles),
        .accepted_count(contention_accepted),
        .completed_count(contention_completed),
        .operation_dispatch_count(contention_dispatches),
        .interconnect_transition_count(contention_transitions),
        .failed_arbitration_count(contention_failed_arbitrations));

    integer batch, slot, context_id;
    reg saw_tta_done = 1'b0;
    reg saw_robo_done = 1'b0;
    reg saw_contention_done = 1'b0;

    always @(posedge clk) begin
        if (tta_done)
            saw_tta_done <= 1'b1;
        if (robo_done)
            saw_robo_done <= 1'b1;
        if (contention_done)
            saw_contention_done <= 1'b1;
    end

    initial begin
        repeat (4) @(posedge clk);
        #1 rst_n = 1'b1;

        for (batch = 0; batch < 4; batch = batch + 1) begin
            @(negedge clk);
            submit_count = 4'd8;
            for (slot = 0; slot < 8; slot = slot + 1) begin
                context_id = batch * 8 + slot;
                submit_context_ids[slot * 8 +: 8] = context_id;
                submit_return_axes[slot * 4 +: 4] = (context_id % 15) + 1;
            end
        end
        @(negedge clk);
        submit_count = 4'd0;

        fork
            begin
                wait (saw_tta_done && saw_robo_done && saw_contention_done);
            end
            begin
                repeat (2000) @(posedge clk);
                $fatal(1, "cycle-equivalence scheduler timed out");
            end
        join_any
        disable fork;
        @(negedge clk);

        if (tta_accepted != 32 || tta_completed != 32 ||
            tta_dispatches != 1408 || tta_transitions != 1216 ||
            tta_failed_arbitrations != 0 || tta_cycles != 410)
            $fatal(1, "TTA counters: accepted=%0d completed=%0d ops=%0d ic=%0d arb=%0d cycles=%0d",
                   tta_accepted, tta_completed, tta_dispatches, tta_transitions,
                   tta_failed_arbitrations, tta_cycles);
        if (robo_accepted != 32 || robo_completed != 32 ||
            robo_dispatches != 305 || robo_transitions != 0 ||
            robo_failed_arbitrations != 0 || robo_cycles != 279)
            $fatal(1, "RoboCore counters: accepted=%0d completed=%0d ops=%0d ic=%0d arb=%0d cycles=%0d",
                   robo_accepted, robo_completed, robo_dispatches, robo_transitions,
                   robo_failed_arbitrations, robo_cycles);
        if (contention_accepted != 32 || contention_completed != 32 ||
            contention_dispatches != 64 || contention_transitions != 32 ||
            contention_failed_arbitrations != 64)
            $fatal(1, "Contention counters: accepted=%0d completed=%0d ops=%0d ic=%0d arb=%0d cycles=%0d",
                   contention_accepted, contention_completed,
                   contention_dispatches, contention_transitions,
                   contention_failed_arbitrations, contention_cycles);

        $display("ROBOGPU CYCLE SCHEDULER PASS: TTA cycles=%0d, RoboCore cycles=%0d, contention retries=%0d, contexts=32",
                 tta_cycles, robo_cycles, contention_failed_arbitrations);
        $finish;
    end
endmodule
