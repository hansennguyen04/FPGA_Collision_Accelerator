`timescale 1ns / 1ps

`ifndef COLLISION_ARCH_DEFAULT
`define COLLISION_ARCH_DEFAULT 2
`endif

module NPU #(
    parameter integer COLLISION_ARCH = `COLLISION_ARCH_DEFAULT,
    parameter integer IMPLEMENTATION_FUNCTION_UNITS = 1,
    parameter integer IMPLEMENTATION_CONTEXTS = 1,
    parameter integer IMPLEMENTATION_BANDWIDTH = 1
) (
    input clk, input rst_n,
    input [31:0] rs1_i, input [31:0] rs2_i,
    output reg [31:0] NPU_out,
    input NPU_start, output reg NPU_done,
    input [3:0] funct3_i, input [31:0] funct7_i,
    output [31:0] M_AXI_AWADDR, output [7:0] M_AXI_AWLEN,
    output [2:0] M_AXI_AWSIZE, output [1:0] M_AXI_AWBURST,
    output M_AXI_AWLOCK, output [3:0] M_AXI_AWCACHE,
    output [2:0] M_AXI_AWPROT, output [3:0] M_AXI_AWQOS,
    output [15:0] M_AXI_AWUSER, output M_AXI_AWVALID,
    input M_AXI_AWREADY,
    output [31:0] M_AXI_WDATA, output [3:0] M_AXI_WSTRB,
    output M_AXI_WLAST, output M_AXI_WVALID, input M_AXI_WREADY,
    input [1:0] M_AXI_BRESP, input M_AXI_BVALID, output M_AXI_BREADY,
    output [31:0] M_AXI_ARADDR, output [7:0] M_AXI_ARLEN,
    output [2:0] M_AXI_ARSIZE, output [1:0] M_AXI_ARBURST,
    output M_AXI_ARLOCK, output [3:0] M_AXI_ARCACHE,
    output [2:0] M_AXI_ARPROT, output [3:0] M_AXI_ARQOS,
    output [15:0] M_AXI_ARUSER, output M_AXI_ARVALID,
    input M_AXI_ARREADY,
    input [3:0] M_AXI_RID, input [31:0] M_AXI_RDATA,
    input [1:0] M_AXI_RRESP, input M_AXI_RLAST, input M_AXI_RVALID,
    output M_AXI_RREADY
);
    localparam [2:0] FUNCT3_COLLISION = 3'b000;
    localparam [6:0] CMD_SET_TREE_BASE = 7'd0;
    localparam [6:0] CMD_SET_OBB_BASE = 7'd1;
    localparam [6:0] CMD_SET_RESULT_BASE = 7'd2;
    localparam [6:0] CMD_SET_NUM_QUERIES = 7'd3;
    localparam [6:0] CMD_START = 7'd4;
    localparam [6:0] CMD_GET_STATUS = 7'd5;
    localparam [6:0] CMD_GET_CYCLES = 7'd6;
    localparam [6:0] CMD_GET_ARCH_ID = 7'd7;
    localparam [6:0] CMD_GET_MEMORY_WAIT = 7'd8;
    localparam [6:0] CMD_GET_COMPUTE_CYCLES = 7'd9;
    localparam [6:0] CMD_GET_NODE_TESTS = 7'd10;
    localparam [6:0] CMD_GET_QUERIES = 7'd11;
    localparam [6:0] CMD_GET_AXI_READS = 7'd12;
    localparam [6:0] CMD_GET_ARCH_METRIC0 = 7'd13;
    localparam [6:0] CMD_GET_ARCH_METRIC1 = 7'd14;
    localparam [6:0] CMD_GET_ARCH_METRIC2 = 7'd15;
    localparam [6:0] CMD_GET_OPERATION_DISPATCHES = 7'd16;
    localparam [6:0] CMD_GET_SKIPPED_OPERATIONS = 7'd17;
    localparam [6:0] CMD_GET_OPERATION_STALLS = 7'd18;
    localparam [6:0] CMD_GET_SCALAR_TRANSFERS = 7'd19;
    localparam [6:0] CMD_GET_CONFIG_SIGNATURE = 7'd20;
    localparam [6:0] CMD_GET_IMPLEMENTATION_CONFIG = 7'd21;

    localparam [31:0] STATUS_READY = 32'h00000001;
    localparam [31:0] STATUS_DONE  = 32'h00000002;
    localparam [31:0] STATUS_BUSY  = 32'h00000004;
    localparam [31:0] STATUS_ERROR = 32'h00000008;
    localparam [31:0] ARCH_ID = COLLISION_ARCH;
    localparam [31:0] IMPLEMENTATION_CONFIG = {
        8'h53,
        IMPLEMENTATION_FUNCTION_UNITS[7:0],
        IMPLEMENTATION_CONTEXTS[7:0],
        IMPLEMENTATION_BANDWIDTH[7:0]
    };
    localparam [1:0] STATE_IDLE = 2'd0;
    localparam [1:0] STATE_RESPONSE = 2'd1;
    localparam [1:0] STATE_RUN = 2'd2;

    reg [1:0] state_r;
    reg [31:0] tree_base_r;
    reg [31:0] tree_count_r;
    reg [31:0] obb_base_r;
    reg [31:0] obb_stride_r;
    reg [31:0] result_base_r;
    reg [31:0] result_stride_r;
    reg [31:0] num_queries_r;
    reg [31:0] status_r;
    reg [31:0] accel_cycles_r;
    reg engine_start_r;

    wire engine_busy;
    wire engine_done;
    wire engine_error;
    wire [31:0] engine_collision_count;
    wire [31:0] engine_total_cycles;
    wire [31:0] engine_memory_wait_cycles;
    wire [31:0] engine_compute_cycles;
    wire [31:0] engine_node_tests;
    wire [31:0] engine_queries_completed;
    wire [31:0] engine_axi_reads;
    wire [31:0] engine_tta_source_operations;
    wire [31:0] engine_interconnect_transfers;
    wire [31:0] engine_early_returns;
    wire [31:0] engine_box_normal_tests;
    wire [31:0] engine_edge_edge_tests;
    wire [31:0] engine_operation_dispatches;
    wire [31:0] engine_skipped_operations;
    wire [31:0] engine_operation_stall_cycles;
    wire [31:0] engine_scalar_transfers;

    assign M_AXI_AWLEN = 8'h00;
    assign M_AXI_AWSIZE = 3'b010;
    assign M_AXI_AWBURST = 2'b01;
    assign M_AXI_AWLOCK = 1'b0;
    assign M_AXI_AWCACHE = 4'b0011;
    assign M_AXI_AWPROT = 3'b000;
    assign M_AXI_AWQOS = 4'b0000;
    assign M_AXI_AWUSER = 16'h0000;
    assign M_AXI_ARLEN = 8'h00;
    assign M_AXI_ARSIZE = 3'b010;
    assign M_AXI_ARBURST = 2'b01;
    assign M_AXI_ARLOCK = 1'b0;
    assign M_AXI_ARCACHE = 4'b0011;
    assign M_AXI_ARPROT = 3'b000;
    assign M_AXI_ARQOS = 4'b0000;
    assign M_AXI_ARUSER = 16'h0000;

    traversal_engine #(.COLLISION_ARCH(COLLISION_ARCH)) engine (
        .clk(clk), .rst_n(rst_n), .start(engine_start_r),
        .tree_base(tree_base_r), .tree_count(tree_count_r),
        .obb_base(obb_base_r), .obb_stride(obb_stride_r),
        .result_base(result_base_r), .result_stride(result_stride_r),
        .num_queries(num_queries_r), .busy(engine_busy), .done(engine_done),
        .error(engine_error), .collision_count(engine_collision_count),
        .total_cycles(engine_total_cycles),
        .memory_wait_cycles(engine_memory_wait_cycles),
        .compute_cycles(engine_compute_cycles), .node_tests(engine_node_tests),
        .queries_completed(engine_queries_completed), .axi_reads(engine_axi_reads),
        .tta_source_operations(engine_tta_source_operations),
        .interconnect_transfers(engine_interconnect_transfers),
        .operation_dispatches(engine_operation_dispatches),
        .skipped_operations(engine_skipped_operations),
        .operation_stall_cycles(engine_operation_stall_cycles),
        .scalar_transfers(engine_scalar_transfers),
        .early_return_count(engine_early_returns),
        .box_normal_tests(engine_box_normal_tests),
        .edge_edge_tests(engine_edge_edge_tests),
        .m_axi_awaddr(M_AXI_AWADDR), .m_axi_awvalid(M_AXI_AWVALID),
        .m_axi_awready(M_AXI_AWREADY), .m_axi_wdata(M_AXI_WDATA),
        .m_axi_wstrb(M_AXI_WSTRB), .m_axi_wlast(M_AXI_WLAST),
        .m_axi_wvalid(M_AXI_WVALID), .m_axi_wready(M_AXI_WREADY),
        .m_axi_bresp(M_AXI_BRESP), .m_axi_bvalid(M_AXI_BVALID),
        .m_axi_bready(M_AXI_BREADY), .m_axi_araddr(M_AXI_ARADDR),
        .m_axi_arvalid(M_AXI_ARVALID), .m_axi_arready(M_AXI_ARREADY),
        .m_axi_rdata(M_AXI_RDATA), .m_axi_rresp(M_AXI_RRESP),
        .m_axi_rvalid(M_AXI_RVALID), .m_axi_rready(M_AXI_RREADY)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r <= STATE_IDLE;
            tree_base_r <= 32'd0;
            tree_count_r <= 32'd0;
            obb_base_r <= 32'd0;
            obb_stride_r <= 32'd0;
            result_base_r <= 32'd0;
            result_stride_r <= 32'd0;
            num_queries_r <= 32'd0;
            status_r <= STATUS_READY;
            accel_cycles_r <= 32'd0;
            engine_start_r <= 1'b0;
            NPU_out <= 32'd0;
            NPU_done <= 1'b0;
        end else begin
            NPU_done <= 1'b0;
            engine_start_r <= 1'b0;
            case (state_r)
                STATE_IDLE: begin
                    if (NPU_start) begin
                        if (funct3_i[2:0] != FUNCT3_COLLISION) begin
                            NPU_out <= 32'd0;
                            status_r <= STATUS_READY | STATUS_ERROR;
                            state_r <= STATE_RESPONSE;
                        end else begin
                            case (funct7_i[6:0])
                                CMD_SET_TREE_BASE: begin
                                    tree_base_r <= rs1_i;
                                    tree_count_r <= rs2_i;
                                    status_r <= STATUS_READY;
                                    NPU_out <= 32'd0;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_SET_OBB_BASE: begin
                                    obb_base_r <= rs1_i;
                                    obb_stride_r <= rs2_i;
                                    status_r <= STATUS_READY;
                                    NPU_out <= 32'd0;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_SET_RESULT_BASE: begin
                                    result_base_r <= rs1_i;
                                    result_stride_r <= rs2_i;
                                    status_r <= STATUS_READY;
                                    NPU_out <= 32'd0;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_SET_NUM_QUERIES: begin
                                    num_queries_r <= rs1_i;
                                    status_r <= STATUS_READY;
                                    NPU_out <= 32'd0;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_START: begin
                                    if (tree_base_r == 0 || tree_count_r == 0 ||
                                        obb_base_r == 0 || result_base_r == 0 ||
                                        obb_stride_r < 32'd64 ||
                                        result_stride_r < 32'd4 ||
                                        num_queries_r == 32'd0 ||
                                        tree_base_r[1:0] != 2'b00 ||
                                        obb_base_r[1:0] != 2'b00 ||
                                        result_base_r[1:0] != 2'b00) begin
                                        status_r <= STATUS_READY | STATUS_ERROR;
                                        NPU_out <= 32'd0;
                                        state_r <= STATE_RESPONSE;
                                    end else begin
                                        status_r <= STATUS_BUSY;
                                        engine_start_r <= 1'b1;
                                        state_r <= STATE_RUN;
                                    end
                                end
                                CMD_GET_STATUS: begin
                                    NPU_out <= status_r;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_CYCLES: begin
                                    NPU_out <= accel_cycles_r;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_ARCH_ID: begin
                                    NPU_out <= ARCH_ID;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_MEMORY_WAIT: begin
                                    NPU_out <= engine_memory_wait_cycles;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_COMPUTE_CYCLES: begin
                                    NPU_out <= engine_compute_cycles;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_NODE_TESTS: begin
                                    NPU_out <= engine_node_tests;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_QUERIES: begin
                                    NPU_out <= engine_queries_completed;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_AXI_READS: begin
                                    NPU_out <= engine_axi_reads;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_ARCH_METRIC0: begin
                                    NPU_out <= COLLISION_ARCH == 1 ?
                                        engine_tta_source_operations :
                                        engine_early_returns;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_ARCH_METRIC1: begin
                                    NPU_out <= COLLISION_ARCH == 1 ?
                                        engine_interconnect_transfers :
                                        engine_box_normal_tests;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_ARCH_METRIC2: begin
                                    NPU_out <= COLLISION_ARCH == 1 ?
                                        engine_scalar_transfers :
                                        engine_edge_edge_tests;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_OPERATION_DISPATCHES: begin
                                    NPU_out <= engine_operation_dispatches;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_SKIPPED_OPERATIONS: begin
                                    NPU_out <= engine_skipped_operations;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_OPERATION_STALLS: begin
                                    NPU_out <= engine_operation_stall_cycles;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_SCALAR_TRANSFERS: begin
                                    NPU_out <= engine_scalar_transfers;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_CONFIG_SIGNATURE: begin
                                    NPU_out <= COLLISION_ARCH == 1 ?
                                        32'h54544108 : 32'h524f4208;
                                    state_r <= STATE_RESPONSE;
                                end
                                CMD_GET_IMPLEMENTATION_CONFIG: begin
                                    NPU_out <= IMPLEMENTATION_CONFIG;
                                    state_r <= STATE_RESPONSE;
                                end
                                default: begin
                                    NPU_out <= 32'd0;
                                    status_r <= STATUS_READY | STATUS_ERROR;
                                    state_r <= STATE_RESPONSE;
                                end
                            endcase
                        end
                    end
                end
                STATE_RESPONSE: begin
                    NPU_done <= 1'b1;
                    state_r <= STATE_IDLE;
                end
                STATE_RUN: begin
                    if (engine_done) begin
                        accel_cycles_r <= engine_total_cycles;
                        if (engine_error) begin
                            status_r <= STATUS_READY | STATUS_ERROR;
                            NPU_out <= 32'd0;
                        end else begin
                            status_r <= STATUS_READY | STATUS_DONE;
                            NPU_out <= engine_collision_count;
                        end
                        NPU_done <= 1'b1;
                        state_r <= STATE_IDLE;
                    end
                end
                default: begin
                    status_r <= STATUS_READY | STATUS_ERROR;
                    state_r <= STATE_IDLE;
                end
            endcase
        end
    end

    wire unused_axi_inputs = &{1'b0, M_AXI_RID, M_AXI_RLAST};
    wire unused_engine_busy = &{1'b0, engine_busy};
endmodule
