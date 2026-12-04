`timescale 1ns / 1ps

module robogpu_op_pipeline_tb;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg [3:0] early_count = 0;
    reg [63:0] early_contexts = 0;
    reg [3:0] late_count = 0;
    reg [63:0] late_contexts = 0;
    wire start_valid;
    wire [7:0] start_context;
    wire complete_valid;
    wire [7:0] complete_context;
    wire [7:0] queue_occupancy;
    wire [7:0] execution_occupancy;
    wire overflow;

    robogpu_op_pipeline #(
        .LATENCY(3), .QUEUE_DEPTH(8),
        .MAX_EARLY_INPUTS(2), .MAX_LATE_INPUTS(2)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .early_count(early_count), .early_contexts(early_contexts),
        .late_count(late_count), .late_contexts(late_contexts),
        .start_metadata(4'd0),
        .start_valid(start_valid), .start_context(start_context),
        .complete_valid(complete_valid),
        .complete_context(complete_context),
        .complete_metadata(),
        .queue_occupancy(queue_occupancy),
        .execution_occupancy(execution_occupancy), .overflow(overflow)
    );

    always #5 clk = ~clk;

    task expect_start;
        input expected_valid;
        input [7:0] expected_context;
        begin
            #1;
            if (start_valid !== expected_valid ||
                (expected_valid && start_context !== expected_context))
                $fatal(1, "start mismatch: valid=%0d context=%0d",
                       start_valid, start_context);
        end
    endtask

    task expect_complete;
        input expected_valid;
        input [7:0] expected_context;
        begin
            #1;
            if (complete_valid !== expected_valid ||
                (expected_valid && complete_context !== expected_context))
                $fatal(1, "completion mismatch: valid=%0d context=%0d",
                       complete_valid, complete_context);
        end
    endtask

    initial begin
        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        early_count = 2;
        early_contexts[7:0] = 8'd10;
        early_contexts[15:8] = 8'd11;
        expect_start(1, 10);
        @(posedge clk);
        @(negedge clk);
        early_count = 0;
        late_count = 2;
        late_contexts[7:0] = 8'd12;
        late_contexts[15:8] = 8'd13;
        expect_start(1, 11);
        expect_complete(0, 0);
        @(posedge clk);
        @(negedge clk);
        late_count = 0;
        expect_start(1, 12);
        expect_complete(0, 0);
        @(posedge clk);
        @(negedge clk);
        expect_start(1, 13);
        expect_complete(1, 10);
        @(posedge clk);
        @(negedge clk);
        expect_start(0, 0);
        expect_complete(1, 11);
        @(posedge clk);
        @(negedge clk);
        expect_complete(1, 12);
        @(posedge clk);
        @(negedge clk);
        expect_complete(1, 13);
        @(posedge clk);
        @(negedge clk);
        expect_complete(0, 0);
        if (overflow || queue_occupancy != 0 || execution_occupancy != 0)
            $fatal(1, "pipeline did not drain");
        $display("ROBOGPU OP PIPELINE PASS");
        $finish;
    end
endmodule
