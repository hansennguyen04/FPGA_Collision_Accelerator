`timescale 1ns / 1ps

module collision_phase_i_tb #(
    parameter integer COLLISION_ARCH = 2
);
    localparam [31:0] OBB_BASE = 32'h00001000;
    localparam [31:0] TREE_BASE = 32'h00002000;
    localparam [31:0] RESULT_BASE = 32'h00003000;
    localparam integer PHASE_F_VECTOR_CAPACITY = 128;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg [31:0] rs1_i = 32'd0;
    reg [31:0] rs2_i = 32'd0;
    wire [31:0] NPU_out;
    reg NPU_start = 1'b0;
    wire NPU_done;
    reg [3:0] funct3_i = 4'd0;
    reg [31:0] funct7_i = 32'd0;

    wire [31:0] M_AXI_AWADDR;
    wire [7:0] M_AXI_AWLEN;
    wire [2:0] M_AXI_AWSIZE;
    wire [1:0] M_AXI_AWBURST;
    wire M_AXI_AWLOCK;
    wire [3:0] M_AXI_AWCACHE;
    wire [2:0] M_AXI_AWPROT;
    wire [3:0] M_AXI_AWQOS;
    wire [15:0] M_AXI_AWUSER;
    wire M_AXI_AWVALID;
    wire M_AXI_AWREADY;
    wire [31:0] M_AXI_WDATA;
    wire [3:0] M_AXI_WSTRB;
    wire M_AXI_WLAST;
    wire M_AXI_WVALID;
    wire M_AXI_WREADY;
    reg [1:0] M_AXI_BRESP = 2'b00;
    reg M_AXI_BVALID = 1'b0;
    wire M_AXI_BREADY;
    wire [31:0] M_AXI_ARADDR;
    wire [7:0] M_AXI_ARLEN;
    wire [2:0] M_AXI_ARSIZE;
    wire [1:0] M_AXI_ARBURST;
    wire M_AXI_ARLOCK;
    wire [3:0] M_AXI_ARCACHE;
    wire [2:0] M_AXI_ARPROT;
    wire [3:0] M_AXI_ARQOS;
    wire [15:0] M_AXI_ARUSER;
    wire M_AXI_ARVALID;
    wire M_AXI_ARREADY;
    reg [3:0] M_AXI_RID = 4'd0;
    reg [31:0] M_AXI_RDATA = 32'd0;
    reg [1:0] M_AXI_RRESP = 2'b00;
    reg M_AXI_RLAST = 1'b1;
    reg M_AXI_RVALID = 1'b0;
    wire M_AXI_RREADY;

    reg [31:0] vector_obb [0:PHASE_F_VECTOR_CAPACITY-1][0:14];
    reg [31:0] vector_aabb [0:PHASE_F_VECTOR_CAPACITY-1][0:5];
    reg vector_expected [0:PHASE_F_VECTOR_CAPACITY-1];
    reg [31:0] obb_memory [0:14];
    reg [31:0] node_memory [0:255];
    reg [31:0] result_memory;
    reg trace_reset = 1'b0;
    integer trace_count = 0;
    integer completion_count = 0;
    reg [4:0] trace_types [0:63];
    reg [4:0] completion_types [0:63];

`include "phase_f_vectors.svh"
`include "robogpu_source_traces.svh"

    NPU #(.COLLISION_ARCH(COLLISION_ARCH)) dut (
        .clk(clk), .rst_n(rst_n), .rs1_i(rs1_i), .rs2_i(rs2_i),
        .NPU_out(NPU_out), .NPU_start(NPU_start), .NPU_done(NPU_done),
        .funct3_i(funct3_i), .funct7_i(funct7_i),
        .M_AXI_AWADDR(M_AXI_AWADDR), .M_AXI_AWLEN(M_AXI_AWLEN),
        .M_AXI_AWSIZE(M_AXI_AWSIZE), .M_AXI_AWBURST(M_AXI_AWBURST),
        .M_AXI_AWLOCK(M_AXI_AWLOCK), .M_AXI_AWCACHE(M_AXI_AWCACHE),
        .M_AXI_AWPROT(M_AXI_AWPROT), .M_AXI_AWQOS(M_AXI_AWQOS),
        .M_AXI_AWUSER(M_AXI_AWUSER), .M_AXI_AWVALID(M_AXI_AWVALID),
        .M_AXI_AWREADY(M_AXI_AWREADY), .M_AXI_WDATA(M_AXI_WDATA),
        .M_AXI_WSTRB(M_AXI_WSTRB), .M_AXI_WLAST(M_AXI_WLAST),
        .M_AXI_WVALID(M_AXI_WVALID), .M_AXI_WREADY(M_AXI_WREADY),
        .M_AXI_BRESP(M_AXI_BRESP), .M_AXI_BVALID(M_AXI_BVALID),
        .M_AXI_BREADY(M_AXI_BREADY), .M_AXI_ARADDR(M_AXI_ARADDR),
        .M_AXI_ARLEN(M_AXI_ARLEN), .M_AXI_ARSIZE(M_AXI_ARSIZE),
        .M_AXI_ARBURST(M_AXI_ARBURST), .M_AXI_ARLOCK(M_AXI_ARLOCK),
        .M_AXI_ARCACHE(M_AXI_ARCACHE), .M_AXI_ARPROT(M_AXI_ARPROT),
        .M_AXI_ARQOS(M_AXI_ARQOS), .M_AXI_ARUSER(M_AXI_ARUSER),
        .M_AXI_ARVALID(M_AXI_ARVALID), .M_AXI_ARREADY(M_AXI_ARREADY),
        .M_AXI_RID(M_AXI_RID), .M_AXI_RDATA(M_AXI_RDATA),
        .M_AXI_RRESP(M_AXI_RRESP), .M_AXI_RLAST(M_AXI_RLAST),
        .M_AXI_RVALID(M_AXI_RVALID), .M_AXI_RREADY(M_AXI_RREADY)
    );

    generate
        if (COLLISION_ARCH == 1) begin : tta_trace_monitor
            always @(posedge clk) begin
                if (trace_reset) begin
                    trace_count <= 0;
                    completion_count <= 0;
                end else begin
                    if (dut.engine.tta_datapath.collision_core.trace_dispatch_valid) begin
                        trace_types[trace_count] <=
                            dut.engine.tta_datapath.collision_core.trace_dispatch_type;
                        trace_count <= trace_count + 1;
                    end
                    if (dut.engine.tta_datapath.collision_core.trace_complete_valid) begin
                        if (dut.engine.tta_datapath.collision_core.trace_complete_latency == 0)
                            $fatal(1, "TTA operation reported zero latency");
                        completion_types[completion_count] <=
                            dut.engine.tta_datapath.collision_core.trace_complete_type;
                        completion_count <= completion_count + 1;
                    end
                end
            end
        end else begin : robocore_trace_monitor
            always @(posedge clk) begin
                if (trace_reset) begin
                    trace_count <= 0;
                    completion_count <= 0;
                end else if (dut.engine.robocore_datapath.collision_core.trace_dispatch_valid) begin
                    trace_types[trace_count] <=
                        dut.engine.robocore_datapath.collision_core.trace_dispatch_type;
                    trace_count <= trace_count + 1;
                end
            end
        end
    endgenerate

    assign M_AXI_ARREADY = !M_AXI_RVALID;
    assign M_AXI_AWREADY = !M_AXI_BVALID;
    assign M_AXI_WREADY = !M_AXI_BVALID;

    function automatic [31:0] read_memory(input [31:0] address);
        integer word;
        begin
            read_memory = 32'hdeadbeef;
            if (address >= OBB_BASE && address < OBB_BASE + 32'd60) begin
                word = (address - OBB_BASE) >> 2;
                read_memory = obb_memory[word];
            end else if (address >= TREE_BASE &&
                         address < TREE_BASE + 32'd1024) begin
                word = (address - TREE_BASE) >> 2;
                read_memory = node_memory[word];
            end
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            M_AXI_RVALID <= 1'b0;
            M_AXI_RDATA <= 32'd0;
            M_AXI_RRESP <= 2'b00;
        end else begin
            if (M_AXI_RVALID && M_AXI_RREADY)
                M_AXI_RVALID <= 1'b0;
            if (M_AXI_ARVALID && M_AXI_ARREADY) begin
                M_AXI_RDATA <= read_memory(M_AXI_ARADDR);
                M_AXI_RRESP <= 2'b00;
                M_AXI_RVALID <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            M_AXI_BVALID <= 1'b0;
            M_AXI_BRESP <= 2'b00;
            result_memory <= 32'hffffffff;
        end else begin
            if (M_AXI_BVALID && M_AXI_BREADY)
                M_AXI_BVALID <= 1'b0;
            if (M_AXI_AWVALID && M_AXI_AWREADY &&
                M_AXI_WVALID && M_AXI_WREADY) begin
                if (M_AXI_AWADDR != RESULT_BASE || M_AXI_WSTRB != 4'hf)
                    $fatal(1, "Unexpected AXI write address/strobe");
                result_memory <= M_AXI_WDATA;
                M_AXI_BRESP <= 2'b00;
                M_AXI_BVALID <= 1'b1;
            end
        end
    end

    task automatic issue_command(
        input [6:0] command,
        input [31:0] operand_1,
        input [31:0] operand_2,
        output [31:0] response
    );
        integer timeout;
        begin
            @(negedge clk);
            funct3_i = 4'd0;
            funct7_i = {25'd0, command};
            rs1_i = operand_1;
            rs2_i = operand_2;
            NPU_start = 1'b1;
            @(negedge clk);
            NPU_start = 1'b0;
            timeout = 0;
            while (NPU_done !== 1'b1 && timeout < 20000) begin
                @(posedge clk);
                #1;
                timeout = timeout + 1;
            end
            if (timeout == 20000)
                $fatal(1, "Command %0d timed out", command);
            response = NPU_out;
        end
    endtask

    integer pair;
    integer word;
    integer overlap_count;
    reg [31:0] response;
    reg [31:0] metric_early_return;
    reg [31:0] metric_box_tests;
    reg [31:0] metric_edge_tests;
    reg [31:0] operation_dispatches;
    reg [31:0] skipped_operations;
    integer trace_index;

    initial begin
        if (PHASE_F_VECTOR_COUNT > PHASE_F_VECTOR_CAPACITY)
            $fatal(1, "Increase PHASE_F_VECTOR_CAPACITY for generated vectors");
        repeat (8) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        issue_command(7'd5, 0, 0, response);
        if (response != 32'h00000001)
            $fatal(1, "Initial status was 0x%08x", response);
        issue_command(7'd7, 0, 0, response);
        if (response != COLLISION_ARCH)
            $fatal(1, "Architecture ID was %0d, expected %0d", response,
                   COLLISION_ARCH);
        issue_command(7'd20, 0, 0, response);
        if (response != (COLLISION_ARCH == 1 ? 32'h54544108 : 32'h524f4208))
            $fatal(1, "Unexpected frozen-configuration signature 0x%08x",
                   response);
        issue_command(7'd21, 0, 0, response);
        if (response != 32'h53010101)
            $fatal(1, "Unexpected Arty implementation configuration 0x%08x",
                   response);

        issue_command(7'd1, OBB_BASE, 64, response);
        issue_command(7'd2, RESULT_BASE, 4, response);
        issue_command(7'd3, 1, 0, response);

        // Synthetic FIFO test: root children 0 and 2 overlap. Child 1 does
        // not, but must still advance the packed internal-child offset. The
        // occupied leaf is node 3, proving that node 1 is visited first and
        // that child 2 maps to child_address + 2 rather than +1.
        for (word = 0; word < 15; word = word + 1)
            obb_memory[word] = 32'd0;
        obb_memory[0] = 32'h3f800000;
        obb_memory[4] = 32'h3f800000;
        obb_memory[8] = 32'h3f800000;
        obb_memory[12] = 32'h3f800000;
        obb_memory[13] = 32'h3f800000;
        obb_memory[14] = 32'h3f800000;
        for (word = 0; word < 256; word = word + 1)
            node_memory[word] = 32'd0;
        node_memory[0] = 32'd1;
        node_memory[1] = 32'h00000015;
        node_memory[7] = 32'h40000000;
        node_memory[8] = 32'h40000000;
        node_memory[9] = 32'h40000000;
        node_memory[10] = 32'h42c80000;
        node_memory[13] = 32'h3f800000;
        node_memory[14] = 32'h3f800000;
        node_memory[15] = 32'h3f800000;
        node_memory[19] = 32'h40000000;
        node_memory[20] = 32'h40000000;
        node_memory[21] = 32'h40000000;
        node_memory[3 * 64 + 1] = 32'd2;
        node_memory[3 * 64 + 7] = 32'h3f800000;
        node_memory[3 * 64 + 8] = 32'h3f800000;
        node_memory[3 * 64 + 9] = 32'h3f800000;
        issue_command(7'd0, TREE_BASE, 4, response);
        result_memory = 32'hffffffff;
        issue_command(7'd4, 0, 0, response);
        if (response != 1 || result_memory != 1)
            $fatal(1, "FIFO/internal-offset traversal test failed");

        issue_command(7'd0, TREE_BASE, 1, response);

        overlap_count = 0;
        for (pair = 0; pair < PHASE_F_VECTOR_COUNT; pair = pair + 1) begin
            for (word = 0; word < 15; word = word + 1)
                obb_memory[word] = vector_obb[pair][word];
            for (word = 0; word < 52; word = word + 1)
                node_memory[word] = 32'd0;
            node_memory[1] = 32'd2;
            for (word = 0; word < 6; word = word + 1)
                node_memory[4 + word] = vector_aabb[pair][word];
            result_memory = 32'hffffffff;

            trace_reset = 1'b1;
            @(posedge clk);
            #1 trace_reset = 1'b0;

            issue_command(7'd4, 0, 0, response);
            if (response[0] !== vector_expected[pair] ||
                result_memory[0] !== vector_expected[pair]) begin
                $fatal(1, "Pair %0d mismatch: expected=%0d return=%0d memory=%0d",
                       pair, vector_expected[pair], response[0], result_memory[0]);
            end
            issue_command(7'd5, 0, 0, response);
            if (response != 32'h00000003)
                $fatal(1, "Pair %0d status was 0x%08x", pair, response);
            issue_command(7'd6, 0, 0, response);
            if (response == 0)
                $fatal(1, "Pair %0d reported zero accelerator cycles", pair);
            issue_command(7'd10, 0, 0, response);
            if (response != 1)
                $fatal(1, "Pair %0d executed %0d node tests", pair, response);
            issue_command(7'd11, 0, 0, response);
            if (response != 1)
                $fatal(1, "Pair %0d completed %0d queries", pair, response);
            issue_command(7'd13, 0, 0, response);
            if (COLLISION_ARCH == 2) begin
                metric_early_return = response;
                issue_command(7'd14, 0, 0, response);
                metric_box_tests = response;
                issue_command(7'd15, 0, 0, response);
                metric_edge_tests = response;
                issue_command(7'd16, 0, 0, operation_dispatches);
                issue_command(7'd17, 0, 0, skipped_operations);
                if (metric_box_tests < 1 || metric_box_tests > 6 ||
                    metric_edge_tests > 9 ||
                    (metric_edge_tests != 0 && metric_box_tests != 6))
                    $fatal(1, "Pair %0d invalid RoboCore schedule: box=%0d edge=%0d",
                           pair, metric_box_tests, metric_edge_tests);
                if (vector_expected[pair]) begin
                    if (metric_early_return != 0 || metric_box_tests != 6 ||
                        metric_edge_tests != 9)
                        $fatal(1, "Pair %0d invalid overlap metrics", pair);
                end else if (metric_early_return != (metric_edge_tests < 9)) begin
                    $fatal(1, "Pair %0d early returns=%0d for edge tests=%0d",
                           pair, metric_early_return, metric_edge_tests);
                end
                if (operation_dispatches != 1 + metric_box_tests +
                    metric_edge_tests + metric_early_return)
                    $fatal(1, "Pair %0d RoboCore dispatch count=%0d", pair,
                           operation_dispatches);
                if (skipped_operations !=
                    (metric_early_return == 0 ? 0 :
                     (metric_box_tests < 6 ? 15 - metric_box_tests :
                      9 - metric_edge_tests)))
                    $fatal(1, "Pair %0d RoboCore skipped count=%0d", pair,
                           skipped_operations);
                if (trace_count != operation_dispatches || trace_types[0] != 5'd17)
                    $fatal(1, "Pair %0d invalid RoboCore trace length/start", pair);
                issue_command(7'd18, 0, 0, response);
                if (response != 0)
                    $fatal(1, "Pair %0d single-context RoboCore stalls=%0d",
                           pair, response);
                for (trace_index = 0; trace_index < trace_count;
                     trace_index = trace_index + 1)
                    if (trace_types[trace_index] !=
                        expected_source_robocore_type(
                            metric_early_return ? metric_box_tests +
                                metric_edge_tests : 15, trace_index))
                        $fatal(1, "Pair %0d RoboGPU source trace mismatch at %0d",
                               pair, trace_index);
            end else begin
                if (response != SOURCE_TTA_TRACE_COUNT)
                    $fatal(1, "Pair %0d TTA source operations=%0d", pair,
                           response);
                issue_command(7'd14, 0, 0, response);
                if (response != 38)
                    $fatal(1, "Pair %0d TTA transitions=%0d", pair, response);
                issue_command(7'd15, 0, 0, response);
                if (response != 207)
                    $fatal(1, "Pair %0d TTA scalar transfers=%0d", pair, response);
                issue_command(7'd16, 0, 0, operation_dispatches);
                issue_command(7'd17, 0, 0, skipped_operations);
                if (operation_dispatches != SOURCE_TTA_TRACE_COUNT ||
                    skipped_operations != 0 ||
                    trace_count != SOURCE_TTA_TRACE_COUNT ||
                    completion_count != SOURCE_TTA_TRACE_COUNT)
                    $fatal(1, "Pair %0d invalid TTA dispatch/trace counters", pair);
                issue_command(7'd18, 0, 0, response);
                if (response != 0)
                    $fatal(1, "Pair %0d single-context TTA stalls=%0d", pair,
                           response);
                issue_command(7'd19, 0, 0, response);
                if (response != 207)
                    $fatal(1, "Pair %0d TTA scalar counter=%0d", pair, response);
                for (trace_index = 0; trace_index < SOURCE_TTA_TRACE_COUNT;
                     trace_index = trace_index + 1)
                    if (trace_types[trace_index] !=
                            expected_source_tta_type(trace_index) ||
                        completion_types[trace_index] !=
                            expected_source_tta_type(trace_index))
                        $fatal(1, "Pair %0d TTA trace mismatch at operation %0d",
                               pair, trace_index);
            end
            overlap_count = overlap_count + vector_expected[pair];
        end

        if (COLLISION_ARCH == 2)
            $display("PHASE I PASS: RoboCore conditional return, FIFO offset case, %0d one-node traversals, %0d overlaps",
                     PHASE_F_VECTOR_COUNT, overlap_count);
        else
            $display("PHASE G/H PASS: TTA+, FIFO offset case, %0d one-node traversals, %0d overlaps",
                     PHASE_F_VECTOR_COUNT, overlap_count);
        $finish;
    end
endmodule
