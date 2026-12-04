module traversal_engine #(
    parameter integer COLLISION_ARCH = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [31:0] tree_base,
    input  wire [31:0] tree_count,
    input  wire [31:0] obb_base,
    input  wire [31:0] obb_stride,
    input  wire [31:0] result_base,
    input  wire [31:0] result_stride,
    input  wire [31:0] num_queries,
    output reg         busy,
    output reg         done,
    output reg         error,
    output reg  [31:0] collision_count,
    output reg  [31:0] total_cycles,
    output reg  [31:0] memory_wait_cycles,
    output reg  [31:0] compute_cycles,
    output reg  [31:0] node_tests,
    output reg  [31:0] queries_completed,
    output reg  [31:0] axi_reads,
    output reg  [31:0] tta_source_operations,
    output reg  [31:0] interconnect_transfers,
    output reg  [31:0] operation_dispatches,
    output reg  [31:0] skipped_operations,
    output reg  [31:0] operation_stall_cycles,
    output reg  [31:0] scalar_transfers,
    output reg  [31:0] early_return_count,
    output reg  [31:0] box_normal_tests,
    output reg  [31:0] edge_edge_tests,

    output reg  [31:0] m_axi_awaddr,
    output reg         m_axi_awvalid,
    input  wire        m_axi_awready,
    output reg  [31:0] m_axi_wdata,
    output reg   [3:0] m_axi_wstrb,
    output reg         m_axi_wlast,
    output reg         m_axi_wvalid,
    input  wire        m_axi_wready,
    input  wire  [1:0] m_axi_bresp,
    input  wire        m_axi_bvalid,
    output wire        m_axi_bready,
    output reg  [31:0] m_axi_araddr,
    output reg         m_axi_arvalid,
    input  wire        m_axi_arready,
    input  wire [31:0] m_axi_rdata,
    input  wire  [1:0] m_axi_rresp,
    input  wire        m_axi_rvalid,
    output wire        m_axi_rready
);
    localparam [1:0] CHILD_EMPTY    = 2'd0;
    localparam [1:0] CHILD_INTERNAL = 2'd1;
    localparam [1:0] CHILD_LEAF     = 2'd2;

    localparam [4:0] STATE_IDLE           = 5'd0;
    localparam [4:0] STATE_OBB_READ_ADDR  = 5'd1;
    localparam [4:0] STATE_OBB_READ_DATA  = 5'd2;
    localparam [4:0] STATE_QUEUE_INIT     = 5'd3;
    localparam [4:0] STATE_QUEUE_READ     = 5'd4;
    localparam [4:0] STATE_QUEUE_POP      = 5'd5;
    localparam [4:0] STATE_NODE_READ_ADDR = 5'd6;
    localparam [4:0] STATE_NODE_READ_DATA = 5'd7;
    localparam [4:0] STATE_CHILD_SELECT   = 5'd8;
    localparam [4:0] STATE_TTA_START      = 5'd9;
    localparam [4:0] STATE_TTA_WAIT       = 5'd10;
    localparam [4:0] STATE_QUERY_RESULT   = 5'd11;
    localparam [4:0] STATE_WRITE_SEND     = 5'd12;
    localparam [4:0] STATE_WRITE_RESPONSE = 5'd13;

    reg [4:0] state_r;
    reg [31:0] current_obb_addr_r;
    reg [31:0] current_result_addr_r;
    reg [31:0] query_index_r;
    reg [4:0] obb_word_index_r;
    reg [5:0] node_word_index_r;
    reg [2:0] child_index_r;
    reg [3:0] internal_offset_r;
    reg query_result_r;
    reg aw_sent_r;
    reg w_sent_r;
    reg tta_start_r;

    reg [10:0] queue_head_r;
    reg [10:0] queue_tail_r;
    reg [11:0] queue_count_r;
    (* ram_style = "block" *) reg [31:0] queue_memory [0:2047];
    reg [31:0] queue_read_data_r;
    reg [31:0] obb_word_r [0:14];
    reg [31:0] node_word_r [0:51];

    wire [1:0] child_status =
        node_word_r[1][({1'b0, child_index_r} * 2) +: 2];
    wire [31:0] child_node_index =
        node_word_r[0] + {28'd0, internal_offset_r};
    wire [479:0] obb_words;
    reg [191:0] selected_aabb_words;
    wire collision_busy;
    wire collision_done;
    wire collision_overlap;
    wire [31:0] collision_cycle_count;
    wire [31:0] collision_tta_source_operations;
    wire [31:0] collision_interconnect_transfers;
    wire [31:0] collision_operation_dispatches;
    wire [31:0] collision_skipped_operations;
    wire [31:0] collision_operation_stall_cycles;
    wire [31:0] collision_scalar_transfers;
    wire [31:0] collision_early_returns;
    wire [31:0] collision_box_tests;
    wire [31:0] collision_edge_tests;
    wire queue_push_internal = state_r == STATE_TTA_WAIT && collision_done &&
        child_status == CHILD_INTERNAL && collision_overlap &&
        queue_count_r != 12'd2048;
    wire queue_write_enable = state_r == STATE_QUEUE_INIT ||
                              queue_push_internal;
    wire [10:0] queue_write_address =
        state_r == STATE_QUEUE_INIT ? 11'd0 : queue_tail_r;
    wire [31:0] queue_write_data =
        state_r == STATE_QUEUE_INIT ? 32'd0 : child_node_index;

    genvar packed_word;
    generate
        for (packed_word = 0; packed_word < 15;
             packed_word = packed_word + 1) begin : pack_obb
            assign obb_words[packed_word * 32 +: 32] =
                obb_word_r[packed_word];
        end
    endgenerate

    integer aabb_word;
    always @* begin
        selected_aabb_words = 192'd0;
        for (aabb_word = 0; aabb_word < 6; aabb_word = aabb_word + 1)
            selected_aabb_words[aabb_word * 32 +: 32] =
                node_word_r[4 + child_index_r * 6 + aabb_word];
    end

    generate
        if (COLLISION_ARCH == 2) begin : robocore_datapath
            robocore_core collision_core (
                .clk(clk), .rst_n(rst_n), .start(tta_start_r),
                .obb_words(obb_words), .aabb_words(selected_aabb_words),
                .busy(collision_busy), .done(collision_done),
                .overlap(collision_overlap),
                .cycle_count(collision_cycle_count),
                .early_return_count(collision_early_returns),
                .box_normal_tests(collision_box_tests),
                .edge_edge_tests(collision_edge_tests),
                .operation_dispatch_count(collision_operation_dispatches),
                .skipped_operation_count(collision_skipped_operations)
            );
            assign collision_tta_source_operations = 32'd0;
            assign collision_interconnect_transfers = 32'd0;
            assign collision_operation_stall_cycles = 32'd0;
            assign collision_scalar_transfers = 32'd0;
        end else begin : tta_datapath
            tta_core collision_core (
                .clk(clk), .rst_n(rst_n), .start(tta_start_r),
                .obb_words(obb_words), .aabb_words(selected_aabb_words),
                .busy(collision_busy), .done(collision_done),
                .overlap(collision_overlap),
                .cycle_count(collision_cycle_count),
                .source_operation_count(collision_tta_source_operations),
                .operation_dispatch_count(collision_operation_dispatches),
                .interconnect_transition_count(collision_interconnect_transfers),
                .scalar_transfer_count(collision_scalar_transfers),
                .skipped_operation_count(collision_skipped_operations),
                .operation_stall_cycles(collision_operation_stall_cycles)
            );
            assign collision_early_returns = 32'd0;
            assign collision_box_tests = 32'd0;
            assign collision_edge_tests = 32'd0;
        end
    endgenerate

    assign m_axi_bready = state_r == STATE_WRITE_RESPONSE;
    assign m_axi_rready = state_r == STATE_OBB_READ_DATA ||
                          state_r == STATE_NODE_READ_DATA;

    always @(posedge clk) begin
        if (queue_write_enable)
            queue_memory[queue_write_address] <= queue_write_data;
        queue_read_data_r <= queue_memory[queue_head_r];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r               <= STATE_IDLE;
            current_obb_addr_r    <= 32'd0;
            current_result_addr_r <= 32'd0;
            query_index_r         <= 32'd0;
            obb_word_index_r      <= 5'd0;
            node_word_index_r     <= 6'd0;
            child_index_r         <= 3'd0;
            internal_offset_r     <= 4'd0;
            query_result_r        <= 1'b0;
            aw_sent_r             <= 1'b0;
            w_sent_r              <= 1'b0;
            tta_start_r           <= 1'b0;
            queue_head_r          <= 11'd0;
            queue_tail_r          <= 11'd0;
            queue_count_r         <= 12'd0;
            busy                  <= 1'b0;
            done                  <= 1'b0;
            error                 <= 1'b0;
            collision_count       <= 32'd0;
            total_cycles          <= 32'd0;
            memory_wait_cycles    <= 32'd0;
            compute_cycles        <= 32'd0;
            node_tests            <= 32'd0;
            queries_completed     <= 32'd0;
            axi_reads             <= 32'd0;
            tta_source_operations <= 32'd0;
            interconnect_transfers <= 32'd0;
            operation_dispatches   <= 32'd0;
            skipped_operations     <= 32'd0;
            operation_stall_cycles <= 32'd0;
            scalar_transfers       <= 32'd0;
            early_return_count    <= 32'd0;
            box_normal_tests      <= 32'd0;
            edge_edge_tests       <= 32'd0;
            m_axi_awaddr          <= 32'd0;
            m_axi_awvalid         <= 1'b0;
            m_axi_wdata           <= 32'd0;
            m_axi_wstrb           <= 4'd0;
            m_axi_wlast           <= 1'b1;
            m_axi_wvalid          <= 1'b0;
            m_axi_araddr          <= 32'd0;
            m_axi_arvalid         <= 1'b0;
        end else begin
            done        <= 1'b0;
            tta_start_r <= 1'b0;

            if (busy)
                total_cycles <= total_cycles + 32'd1;
            if (state_r == STATE_OBB_READ_ADDR ||
                state_r == STATE_OBB_READ_DATA ||
                state_r == STATE_NODE_READ_ADDR ||
                state_r == STATE_NODE_READ_DATA ||
                state_r == STATE_WRITE_SEND ||
                state_r == STATE_WRITE_RESPONSE)
                memory_wait_cycles <= memory_wait_cycles + 32'd1;
            if (state_r == STATE_TTA_WAIT)
                compute_cycles <= compute_cycles + 32'd1;

            case (state_r)
                STATE_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        current_obb_addr_r     <= obb_base;
                        current_result_addr_r  <= result_base;
                        query_index_r          <= 32'd0;
                        obb_word_index_r       <= 5'd0;
                        collision_count        <= 32'd0;
                        total_cycles           <= 32'd0;
                        memory_wait_cycles     <= 32'd0;
                        compute_cycles         <= 32'd0;
                        node_tests             <= 32'd0;
                        queries_completed      <= 32'd0;
                        axi_reads              <= 32'd0;
                        tta_source_operations  <= 32'd0;
                        interconnect_transfers <= 32'd0;
                        operation_dispatches   <= 32'd0;
                        skipped_operations     <= 32'd0;
                        operation_stall_cycles <= 32'd0;
                        scalar_transfers       <= 32'd0;
                        early_return_count     <= 32'd0;
                        box_normal_tests       <= 32'd0;
                        edge_edge_tests        <= 32'd0;
                        error                   <= 1'b0;
                        m_axi_araddr            <= obb_base;
                        m_axi_arvalid           <= 1'b1;
                        busy                    <= 1'b1;
                        state_r                 <= STATE_OBB_READ_ADDR;
                    end
                end

                STATE_OBB_READ_ADDR: begin
                    if (m_axi_arvalid && m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        state_r       <= STATE_OBB_READ_DATA;
                    end
                end

                STATE_OBB_READ_DATA: begin
                    if (m_axi_rvalid) begin
                        axi_reads <= axi_reads + 32'd1;
                        if (m_axi_rresp != 2'b00) begin
                            error         <= 1'b1;
                            busy          <= 1'b0;
                            done          <= 1'b1;
                            m_axi_arvalid <= 1'b0;
                            state_r       <= STATE_IDLE;
                        end else begin
                            obb_word_r[obb_word_index_r] <= m_axi_rdata;
                            if (obb_word_index_r == 5'd14) begin
                                state_r <= STATE_QUEUE_INIT;
                            end else begin
                                obb_word_index_r <= obb_word_index_r + 5'd1;
                                m_axi_araddr     <= m_axi_araddr + 32'd4;
                                m_axi_arvalid    <= 1'b1;
                                state_r          <= STATE_OBB_READ_ADDR;
                            end
                        end
                    end
                end

                STATE_QUEUE_INIT: begin
                    queue_head_r    <= 11'd0;
                    queue_tail_r    <= 11'd1;
                    queue_count_r   <= 12'd1;
                    query_result_r  <= 1'b0;
                    state_r         <= STATE_QUEUE_READ;
                end

                STATE_QUEUE_READ: begin
                    if (queue_count_r == 12'd0) begin
                        query_result_r <= 1'b0;
                        state_r        <= STATE_QUERY_RESULT;
                    end else begin
                        queue_head_r  <= queue_head_r + 11'd1;
                        queue_count_r <= queue_count_r - 12'd1;
                        state_r       <= STATE_QUEUE_POP;
                    end
                end

                STATE_QUEUE_POP: begin
                    if (queue_read_data_r >= tree_count) begin
                        error <= 1'b1;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state_r <= STATE_IDLE;
                    end else begin
                        node_word_index_r <= 6'd0;
                        m_axi_araddr      <= tree_base +
                            (queue_read_data_r << 8);
                        m_axi_arvalid     <= 1'b1;
                        state_r           <= STATE_NODE_READ_ADDR;
                    end
                end

                STATE_NODE_READ_ADDR: begin
                    if (m_axi_arvalid && m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        state_r       <= STATE_NODE_READ_DATA;
                    end
                end

                STATE_NODE_READ_DATA: begin
                    if (m_axi_rvalid) begin
                        axi_reads <= axi_reads + 32'd1;
                        if (m_axi_rresp != 2'b00) begin
                            error         <= 1'b1;
                            busy          <= 1'b0;
                            done          <= 1'b1;
                            m_axi_arvalid <= 1'b0;
                            state_r       <= STATE_IDLE;
                        end else begin
                            node_word_r[node_word_index_r] <= m_axi_rdata;
                            if (node_word_index_r == 6'd51) begin
                                child_index_r     <= 3'd0;
                                internal_offset_r <= 4'd0;
                                state_r           <= STATE_CHILD_SELECT;
                            end else begin
                                node_word_index_r <= node_word_index_r + 6'd1;
                                m_axi_araddr      <= m_axi_araddr + 32'd4;
                                m_axi_arvalid     <= 1'b1;
                                state_r           <= STATE_NODE_READ_ADDR;
                            end
                        end
                    end
                end

                STATE_CHILD_SELECT: begin
                    if (child_status == 2'd3) begin
                        error   <= 1'b1;
                        busy    <= 1'b0;
                        done    <= 1'b1;
                        state_r <= STATE_IDLE;
                    end else if (child_status == CHILD_EMPTY) begin
                        if (child_index_r == 3'd7)
                            state_r <= STATE_QUEUE_READ;
                        else
                            child_index_r <= child_index_r + 3'd1;
                    end else begin
                        state_r <= STATE_TTA_START;
                    end
                end

                STATE_TTA_START: begin
                    tta_start_r <= 1'b1;
                    node_tests  <= node_tests + 32'd1;
                    state_r     <= STATE_TTA_WAIT;
                end

                STATE_TTA_WAIT: begin
                    if (collision_done) begin
                        tta_source_operations <= tta_source_operations +
                            collision_tta_source_operations;
                        interconnect_transfers <= interconnect_transfers +
                            collision_interconnect_transfers;
                        operation_dispatches <= operation_dispatches +
                            collision_operation_dispatches;
                        skipped_operations <= skipped_operations +
                            collision_skipped_operations;
                        operation_stall_cycles <= operation_stall_cycles +
                            collision_operation_stall_cycles;
                        scalar_transfers <= scalar_transfers +
                            collision_scalar_transfers;
                        early_return_count <= early_return_count +
                            collision_early_returns;
                        box_normal_tests <= box_normal_tests +
                            collision_box_tests;
                        edge_edge_tests <= edge_edge_tests +
                            collision_edge_tests;
                        if (child_status == CHILD_LEAF && collision_overlap) begin
                            query_result_r <= 1'b1;
                            state_r        <= STATE_QUERY_RESULT;
                        end else if (child_status == CHILD_INTERNAL) begin
                            internal_offset_r <= internal_offset_r + 4'd1;
                            if (collision_overlap) begin
                                if (queue_count_r == 12'd2048) begin
                                    error <= 1'b1;
                                    busy  <= 1'b0;
                                    done  <= 1'b1;
                                    state_r <= STATE_IDLE;
                                end else begin
                                    queue_tail_r  <= queue_tail_r + 11'd1;
                                    queue_count_r <= queue_count_r + 12'd1;
                                    if (child_index_r == 3'd7)
                                        state_r <= STATE_QUEUE_READ;
                                    else begin
                                        child_index_r <= child_index_r + 3'd1;
                                        state_r <= STATE_CHILD_SELECT;
                                    end
                                end
                            end else if (child_index_r == 3'd7) begin
                                state_r <= STATE_QUEUE_READ;
                            end else begin
                                child_index_r <= child_index_r + 3'd1;
                                state_r <= STATE_CHILD_SELECT;
                            end
                        end else if (child_index_r == 3'd7) begin
                            state_r <= STATE_QUEUE_READ;
                        end else begin
                            child_index_r <= child_index_r + 3'd1;
                            state_r <= STATE_CHILD_SELECT;
                        end
                    end
                end

                STATE_QUERY_RESULT: begin
                    m_axi_awaddr  <= current_result_addr_r;
                    m_axi_awvalid <= 1'b1;
                    m_axi_wdata   <= {31'd0, query_result_r};
                    m_axi_wstrb   <= 4'hf;
                    m_axi_wlast   <= 1'b1;
                    m_axi_wvalid  <= 1'b1;
                    aw_sent_r     <= 1'b0;
                    w_sent_r      <= 1'b0;
                    state_r       <= STATE_WRITE_SEND;
                end

                STATE_WRITE_SEND: begin
                    if (!aw_sent_r && m_axi_awvalid && m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                        aw_sent_r     <= 1'b1;
                    end
                    if (!w_sent_r && m_axi_wvalid && m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        w_sent_r     <= 1'b1;
                    end
                    if ((aw_sent_r || (m_axi_awvalid && m_axi_awready)) &&
                        (w_sent_r || (m_axi_wvalid && m_axi_wready)))
                        state_r <= STATE_WRITE_RESPONSE;
                end

                STATE_WRITE_RESPONSE: begin
                    if (m_axi_bvalid) begin
                        if (m_axi_bresp != 2'b00) begin
                            error <= 1'b1;
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state_r <= STATE_IDLE;
                        end else begin
                            collision_count <= collision_count +
                                {31'd0, query_result_r};
                            queries_completed <= queries_completed + 32'd1;
                            if (query_index_r + 32'd1 == num_queries) begin
                                busy    <= 1'b0;
                                done    <= 1'b1;
                                state_r <= STATE_IDLE;
                            end else begin
                                query_index_r <= query_index_r + 32'd1;
                                current_obb_addr_r <= current_obb_addr_r +
                                    obb_stride;
                                current_result_addr_r <= current_result_addr_r +
                                    result_stride;
                                obb_word_index_r <= 5'd0;
                                m_axi_araddr <= current_obb_addr_r + obb_stride;
                                m_axi_arvalid <= 1'b1;
                                state_r <= STATE_OBB_READ_ADDR;
                            end
                        end
                    end
                end

                default: begin
                    error   <= 1'b1;
                    busy    <= 1'b0;
                    done    <= 1'b1;
                    state_r <= STATE_IDLE;
                end
            endcase
        end
    end

    wire unused_collision_status = &{1'b0, collision_busy,
        collision_cycle_count};
endmodule
