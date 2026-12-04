module robocore_core (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          start,
    input  wire [479:0]  obb_words,
    input  wire [191:0]  aabb_words,
    output reg           busy,
    output reg           done,
    output reg           overlap,
    output reg  [31:0]   cycle_count,
    output reg  [31:0]   early_return_count,
    output reg  [31:0]   box_normal_tests,
    output reg  [31:0]   edge_edge_tests,
    output reg  [31:0]   operation_dispatch_count,
    output reg  [31:0]   skipped_operation_count,
    output reg           trace_dispatch_valid,
    output reg  [4:0]    trace_dispatch_type
);
    localparam [4:0] RT_OP_CLUSTER_A = 5'd15;
    localparam [4:0] RT_OP_CLUSTER_B = 5'd16;
    localparam [4:0] RT_OP_CLUSTER_C = 5'd17;
    localparam [4:0] RT_RETURN       = 5'd14;
    localparam [5:0] STATE_IDLE             = 6'd0;
    localparam [5:0] STATE_DELTA_ISSUE      = 6'd1;
    localparam [5:0] STATE_DELTA_WAIT       = 6'd2;
    localparam [5:0] STATE_TRANS_MUL_ISSUE  = 6'd3;
    localparam [5:0] STATE_TRANS_MUL_WAIT   = 6'd4;
    localparam [5:0] STATE_TRANS_ADD1_ISSUE = 6'd5;
    localparam [5:0] STATE_TRANS_ADD1_WAIT  = 6'd6;
    localparam [5:0] STATE_TRANS_ADD2_ISSUE = 6'd7;
    localparam [5:0] STATE_TRANS_ADD2_WAIT  = 6'd8;
    localparam [5:0] STATE_BF_ISSUE         = 6'd9;
    localparam [5:0] STATE_BF_WAIT          = 6'd10;
    localparam [5:0] STATE_BOX_DISPATCH     = 6'd11;
    localparam [5:0] STATE_BOX_A_MUL_ISSUE  = 6'd12;
    localparam [5:0] STATE_BOX_A_MUL_WAIT   = 6'd13;
    localparam [5:0] STATE_BOX_A_ADD1_ISSUE = 6'd14;
    localparam [5:0] STATE_BOX_A_ADD1_WAIT  = 6'd15;
    localparam [5:0] STATE_BOX_A_ADD2_ISSUE = 6'd16;
    localparam [5:0] STATE_BOX_A_ADD2_WAIT  = 6'd17;
    localparam [5:0] STATE_BOX_A_RHS_ISSUE  = 6'd18;
    localparam [5:0] STATE_BOX_A_RHS_WAIT   = 6'd19;
    localparam [5:0] STATE_BOX_B_MUL_ISSUE  = 6'd20;
    localparam [5:0] STATE_BOX_B_MUL_WAIT   = 6'd21;
    localparam [5:0] STATE_BOX_B_ADD1_ISSUE = 6'd22;
    localparam [5:0] STATE_BOX_B_ADD1_WAIT  = 6'd23;
    localparam [5:0] STATE_BOX_B_ADD2_ISSUE = 6'd24;
    localparam [5:0] STATE_BOX_B_ADD2_WAIT  = 6'd25;
    localparam [5:0] STATE_BOX_BP_MUL_ISSUE = 6'd26;
    localparam [5:0] STATE_BOX_BP_MUL_WAIT  = 6'd27;
    localparam [5:0] STATE_BOX_BP_ADD1_ISSUE = 6'd28;
    localparam [5:0] STATE_BOX_BP_ADD1_WAIT = 6'd29;
    localparam [5:0] STATE_BOX_BP_ADD2_ISSUE = 6'd30;
    localparam [5:0] STATE_BOX_BP_ADD2_WAIT = 6'd31;
    localparam [5:0] STATE_BOX_B_RHS_ISSUE  = 6'd32;
    localparam [5:0] STATE_BOX_B_RHS_WAIT   = 6'd33;
    localparam [5:0] STATE_BOX_CMP_ISSUE    = 6'd34;
    localparam [5:0] STATE_BOX_CMP_WAIT     = 6'd35;
    localparam [5:0] STATE_EDGE_DISPATCH    = 6'd36;
    localparam [5:0] STATE_EDGE_MUL1_ISSUE  = 6'd37;
    localparam [5:0] STATE_EDGE_MUL1_WAIT   = 6'd38;
    localparam [5:0] STATE_EDGE_MUL2_ISSUE  = 6'd39;
    localparam [5:0] STATE_EDGE_MUL2_WAIT   = 6'd40;
    localparam [5:0] STATE_EDGE_ADD1_ISSUE  = 6'd41;
    localparam [5:0] STATE_EDGE_ADD1_WAIT   = 6'd42;
    localparam [5:0] STATE_EDGE_ADD2_ISSUE  = 6'd43;
    localparam [5:0] STATE_EDGE_ADD2_WAIT   = 6'd44;
    localparam [5:0] STATE_EDGE_ADD3_ISSUE  = 6'd45;
    localparam [5:0] STATE_EDGE_ADD3_WAIT   = 6'd46;
    localparam [5:0] STATE_EDGE_CMP_ISSUE   = 6'd47;
    localparam [5:0] STATE_EDGE_CMP_WAIT    = 6'd48;
    localparam [5:0] STATE_RETURN_DISPATCH  = 6'd49;

    localparam [31:0] SACT_EPSILON = 32'h358637bd;

    reg [5:0] state_r;
    reg [1:0] preprocess_axis_r;
    reg [3:0] bf_index_r;
    reg [2:0] box_index_r;
    reg [3:0] edge_index_r;

    reg [31:0] obb_u_r [0:8];
    reg [31:0] obb_center_r [0:2];
    reg [31:0] obb_extent_r [0:2];
    reg [31:0] aabb_center_r [0:2];
    reg [31:0] aabb_extent_r [0:2];
    reg [31:0] b_matrix_r [0:8];
    reg [31:0] bf_matrix_r [0:8];
    reg [31:0] delta_r [0:2];
    reg [31:0] translation_r [0:2];

    reg [31:0] product_r [0:3];
    reg [31:0] sum_r;
    reg [31:0] lhs_r;
    reg [31:0] rhs_r;
    reg [3:0] mul_seen_r;
    reg [3:0] mul_wait_mask_r;
    reg edge_lhs_done_r;

    reg addsub_start_r;
    reg addsub_subtract_r;
    reg [31:0] addsub_operand_a_r;
    reg [31:0] addsub_operand_b_r;
    wire addsub_busy;
    wire addsub_done;
    wire [31:0] addsub_result;

    reg [3:0] mul_start_r;
    reg [31:0] mul_operand_a_r [0:3];
    reg [31:0] mul_operand_b_r [0:3];
    wire [3:0] mul_busy;
    wire [3:0] mul_done;
    wire [31:0] mul_result [0:3];

    reg cmp_start_r;
    reg [31:0] cmp_operand_a_r;
    reg [31:0] cmp_operand_b_r;
    wire cmp_busy;
    wire cmp_done;
    wire cmp_greater_than;

    reg box_is_a;
    reg [1:0] box_axis;
    wire [1:0] edge_axis_a = edge_index_r < 4'd3 ? 2'd0 :
                             edge_index_r < 4'd6 ? 2'd1 : 2'd2;
    wire [1:0] edge_axis_b = edge_index_r < 4'd3 ? edge_index_r[1:0] :
                             edge_index_r < 4'd6 ? edge_index_r[1:0] - 2'd3 :
                                                   edge_index_r[1:0] - 2'd2;
    wire [1:0] edge_next_a = edge_axis_a == 2'd2 ? 2'd0 : edge_axis_a + 2'd1;
    wire [1:0] edge_other_a = edge_axis_a == 2'd0 ? 2'd2 : edge_axis_a - 2'd1;
    wire [1:0] edge_next_b = edge_axis_b == 2'd2 ? 2'd0 : edge_axis_b + 2'd1;
    wire [1:0] edge_other_b = edge_axis_b == 2'd0 ? 2'd2 : edge_axis_b - 2'd1;
    wire [3:0] mul_completed = mul_seen_r | mul_done;

    integer index;
    integer row;
    integer column;

    function automatic [31:0] fp_abs(input [31:0] value);
        fp_abs = {1'b0, value[30:0]};
    endfunction

    always @* begin
        box_is_a = 1'b0;
        box_axis = 2'd0;
        case (box_index_r)
            3'd0: begin box_is_a = 1'b1; box_axis = 2'd0; end
            3'd1: begin box_is_a = 1'b0; box_axis = 2'd0; end
            3'd2: begin box_is_a = 1'b1; box_axis = 2'd1; end
            3'd3: begin box_is_a = 1'b1; box_axis = 2'd2; end
            3'd4: begin box_is_a = 1'b0; box_axis = 2'd1; end
            default: begin box_is_a = 1'b0; box_axis = 2'd2; end
        endcase
    end

    fp32_addsub addsub_unit (
        .clk(clk), .rst_n(rst_n), .start(addsub_start_r),
        .subtract(addsub_subtract_r), .operand_a(addsub_operand_a_r),
        .operand_b(addsub_operand_b_r), .busy(addsub_busy),
        .done(addsub_done), .result(addsub_result)
    );

    genvar lane;
    generate
        for (lane = 0; lane < 4; lane = lane + 1) begin : multiplier_lanes
            fp32_mul multiply_unit (
                .clk(clk), .rst_n(rst_n), .start(mul_start_r[lane]),
                .operand_a(mul_operand_a_r[lane]),
                .operand_b(mul_operand_b_r[lane]), .busy(mul_busy[lane]),
                .done(mul_done[lane]), .result(mul_result[lane])
            );
        end
    endgenerate

    fp32_cmp compare_unit (
        .clk(clk), .rst_n(rst_n), .start(cmp_start_r),
        .operand_a(cmp_operand_a_r), .operand_b(cmp_operand_b_r),
        .busy(cmp_busy), .done(cmp_done),
        .greater_than(cmp_greater_than)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r            <= STATE_IDLE;
            preprocess_axis_r  <= 2'd0;
            bf_index_r         <= 4'd0;
            box_index_r        <= 3'd0;
            edge_index_r       <= 4'd0;
            sum_r              <= 32'd0;
            lhs_r              <= 32'd0;
            rhs_r              <= 32'd0;
            mul_seen_r         <= 4'd0;
            mul_wait_mask_r    <= 4'd0;
            edge_lhs_done_r    <= 1'b0;
            addsub_start_r     <= 1'b0;
            addsub_subtract_r  <= 1'b0;
            addsub_operand_a_r <= 32'd0;
            addsub_operand_b_r <= 32'd0;
            mul_start_r        <= 4'd0;
            cmp_start_r        <= 1'b0;
            cmp_operand_a_r    <= 32'd0;
            cmp_operand_b_r    <= 32'd0;
            busy               <= 1'b0;
            done               <= 1'b0;
            overlap            <= 1'b0;
            cycle_count        <= 32'd0;
            early_return_count <= 32'd0;
            box_normal_tests   <= 32'd0;
            edge_edge_tests    <= 32'd0;
            operation_dispatch_count <= 32'd0;
            skipped_operation_count  <= 32'd0;
            trace_dispatch_valid     <= 1'b0;
            trace_dispatch_type      <= 5'd0;
            for (index = 0; index < 9; index = index + 1) begin
                obb_u_r[index]     <= 32'd0;
                b_matrix_r[index]  <= 32'd0;
                bf_matrix_r[index] <= 32'd0;
            end
            for (index = 0; index < 3; index = index + 1) begin
                obb_center_r[index]  <= 32'd0;
                obb_extent_r[index]  <= 32'd0;
                aabb_center_r[index] <= 32'd0;
                aabb_extent_r[index] <= 32'd0;
                delta_r[index]       <= 32'd0;
                translation_r[index] <= 32'd0;
            end
            for (index = 0; index < 4; index = index + 1) begin
                product_r[index]       <= 32'd0;
                mul_operand_a_r[index] <= 32'd0;
                mul_operand_b_r[index] <= 32'd0;
            end
        end else begin
            done           <= 1'b0;
            addsub_start_r <= 1'b0;
            mul_start_r    <= 4'd0;
            cmp_start_r    <= 1'b0;
            trace_dispatch_valid <= 1'b0;
            if (busy)
                cycle_count <= cycle_count + 32'd1;

            case (state_r)
                STATE_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        for (index = 0; index < 9; index = index + 1)
                            obb_u_r[index] <= obb_words[index * 32 +: 32];
                        for (row = 0; row < 3; row = row + 1)
                            for (column = 0; column < 3; column = column + 1)
                                b_matrix_r[row * 3 + column] <=
                                    obb_words[(column * 3 + row) * 32 +: 32];
                        for (index = 0; index < 3; index = index + 1) begin
                            obb_center_r[index] <=
                                obb_words[(9 + index) * 32 +: 32];
                            obb_extent_r[index] <=
                                obb_words[(12 + index) * 32 +: 32];
                            aabb_center_r[index] <=
                                aabb_words[index * 32 +: 32];
                            aabb_extent_r[index] <=
                                aabb_words[(3 + index) * 32 +: 32];
                        end
                        preprocess_axis_r  <= 2'd0;
                        bf_index_r         <= 4'd0;
                        box_index_r        <= 3'd0;
                        edge_index_r       <= 4'd0;
                        cycle_count        <= 32'd0;
                        early_return_count <= 32'd0;
                        box_normal_tests   <= 32'd0;
                        edge_edge_tests    <= 32'd0;
                        operation_dispatch_count <= 32'd1;
                        skipped_operation_count  <= 32'd0;
                        trace_dispatch_valid     <= 1'b1;
                        trace_dispatch_type      <= RT_OP_CLUSTER_C;
                        overlap            <= 1'b0;
                        busy               <= 1'b1;
                        state_r            <= STATE_DELTA_ISSUE;
                    end
                end

                STATE_DELTA_ISSUE: begin
                    addsub_subtract_r  <= 1'b1;
                    addsub_operand_a_r <= aabb_center_r[preprocess_axis_r];
                    addsub_operand_b_r <= obb_center_r[preprocess_axis_r];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_DELTA_WAIT;
                end
                STATE_DELTA_WAIT: begin
                    if (addsub_done) begin
                        delta_r[preprocess_axis_r] <= addsub_result;
                        if (preprocess_axis_r == 2'd2) begin
                            preprocess_axis_r <= 2'd0;
                            state_r <= STATE_TRANS_MUL_ISSUE;
                        end else begin
                            preprocess_axis_r <= preprocess_axis_r + 2'd1;
                            state_r <= STATE_DELTA_ISSUE;
                        end
                    end
                end

                STATE_TRANS_MUL_ISSUE: begin
                    mul_operand_a_r[0] <= obb_u_r[preprocess_axis_r * 3 + 2];
                    mul_operand_b_r[0] <= delta_r[2];
                    mul_operand_a_r[1] <= obb_u_r[preprocess_axis_r * 3 + 1];
                    mul_operand_b_r[1] <= delta_r[1];
                    mul_operand_a_r[2] <= obb_u_r[preprocess_axis_r * 3];
                    mul_operand_b_r[2] <= delta_r[0];
                    mul_start_r        <= 4'b0111;
                    mul_seen_r         <= 4'd0;
                    mul_wait_mask_r    <= 4'b0111;
                    state_r            <= STATE_TRANS_MUL_WAIT;
                end
                STATE_TRANS_MUL_WAIT: begin
                    if (mul_done[0]) product_r[0] <= mul_result[0];
                    if (mul_done[1]) product_r[1] <= mul_result[1];
                    if (mul_done[2]) product_r[2] <= mul_result[2];
                    mul_seen_r <= mul_completed;
                    if ((mul_completed & mul_wait_mask_r) == mul_wait_mask_r)
                        state_r <= STATE_TRANS_ADD1_ISSUE;
                end
                STATE_TRANS_ADD1_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= product_r[0];
                    addsub_operand_b_r <= product_r[1];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_TRANS_ADD1_WAIT;
                end
                STATE_TRANS_ADD1_WAIT: begin
                    if (addsub_done) begin
                        sum_r  <= addsub_result;
                        state_r <= STATE_TRANS_ADD2_ISSUE;
                    end
                end
                STATE_TRANS_ADD2_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= sum_r;
                    addsub_operand_b_r <= product_r[2];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_TRANS_ADD2_WAIT;
                end
                STATE_TRANS_ADD2_WAIT: begin
                    if (addsub_done) begin
                        translation_r[preprocess_axis_r] <= addsub_result;
                        if (preprocess_axis_r == 2'd2) begin
                            bf_index_r <= 4'd0;
                            state_r <= STATE_BF_ISSUE;
                        end else begin
                            preprocess_axis_r <= preprocess_axis_r + 2'd1;
                            state_r <= STATE_TRANS_MUL_ISSUE;
                        end
                    end
                end

                STATE_BF_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= fp_abs(b_matrix_r[bf_index_r]);
                    addsub_operand_b_r <= SACT_EPSILON;
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BF_WAIT;
                end
                STATE_BF_WAIT: begin
                    if (addsub_done) begin
                        bf_matrix_r[bf_index_r] <= addsub_result;
                        if (bf_index_r == 4'd8) begin
                            box_index_r <= 3'd0;
                            state_r <= STATE_BOX_DISPATCH;
                        end else begin
                            bf_index_r <= bf_index_r + 4'd1;
                            state_r <= STATE_BF_ISSUE;
                        end
                    end
                end

                STATE_BOX_DISPATCH: begin
                    operation_dispatch_count <= operation_dispatch_count + 32'd1;
                    trace_dispatch_valid <= 1'b1;
                    trace_dispatch_type <= RT_OP_CLUSTER_A;
                    if (box_is_a)
                        state_r <= STATE_BOX_A_MUL_ISSUE;
                    else
                        state_r <= STATE_BOX_B_MUL_ISSUE;
                end
                STATE_BOX_A_MUL_ISSUE: begin
                    lhs_r <= fp_abs(translation_r[box_axis]);
                    mul_operand_a_r[0] <= bf_matrix_r[box_axis * 3 + 2];
                    mul_operand_b_r[0] <= aabb_extent_r[2];
                    mul_operand_a_r[1] <= bf_matrix_r[box_axis * 3 + 1];
                    mul_operand_b_r[1] <= aabb_extent_r[1];
                    mul_operand_a_r[2] <= bf_matrix_r[box_axis * 3];
                    mul_operand_b_r[2] <= aabb_extent_r[0];
                    mul_start_r     <= 4'b0111;
                    mul_seen_r      <= 4'd0;
                    mul_wait_mask_r <= 4'b0111;
                    state_r         <= STATE_BOX_A_MUL_WAIT;
                end
                STATE_BOX_A_MUL_WAIT: begin
                    if (mul_done[0]) product_r[0] <= mul_result[0];
                    if (mul_done[1]) product_r[1] <= mul_result[1];
                    if (mul_done[2]) product_r[2] <= mul_result[2];
                    mul_seen_r <= mul_completed;
                    if ((mul_completed & mul_wait_mask_r) == mul_wait_mask_r)
                        state_r <= STATE_BOX_A_ADD1_ISSUE;
                end
                STATE_BOX_A_ADD1_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= product_r[0];
                    addsub_operand_b_r <= product_r[1];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_A_ADD1_WAIT;
                end
                STATE_BOX_A_ADD1_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_BOX_A_ADD2_ISSUE;
                    end
                end
                STATE_BOX_A_ADD2_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= sum_r;
                    addsub_operand_b_r <= product_r[2];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_A_ADD2_WAIT;
                end
                STATE_BOX_A_ADD2_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_BOX_A_RHS_ISSUE;
                    end
                end
                STATE_BOX_A_RHS_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= obb_extent_r[box_axis];
                    addsub_operand_b_r <= sum_r;
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_A_RHS_WAIT;
                end
                STATE_BOX_A_RHS_WAIT: begin
                    if (addsub_done) begin
                        rhs_r <= addsub_result;
                        state_r <= STATE_BOX_CMP_ISSUE;
                    end
                end

                STATE_BOX_B_MUL_ISSUE: begin
                    mul_operand_a_r[0] <= b_matrix_r[6 + box_axis];
                    mul_operand_b_r[0] <= translation_r[2];
                    mul_operand_a_r[1] <= b_matrix_r[3 + box_axis];
                    mul_operand_b_r[1] <= translation_r[1];
                    mul_operand_a_r[2] <= b_matrix_r[box_axis];
                    mul_operand_b_r[2] <= translation_r[0];
                    mul_start_r     <= 4'b0111;
                    mul_seen_r      <= 4'd0;
                    mul_wait_mask_r <= 4'b0111;
                    state_r         <= STATE_BOX_B_MUL_WAIT;
                end
                STATE_BOX_B_MUL_WAIT: begin
                    if (mul_done[0]) product_r[0] <= mul_result[0];
                    if (mul_done[1]) product_r[1] <= mul_result[1];
                    if (mul_done[2]) product_r[2] <= mul_result[2];
                    mul_seen_r <= mul_completed;
                    if ((mul_completed & mul_wait_mask_r) == mul_wait_mask_r)
                        state_r <= STATE_BOX_B_ADD1_ISSUE;
                end
                STATE_BOX_B_ADD1_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= product_r[0];
                    addsub_operand_b_r <= product_r[1];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_B_ADD1_WAIT;
                end
                STATE_BOX_B_ADD1_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_BOX_B_ADD2_ISSUE;
                    end
                end
                STATE_BOX_B_ADD2_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= sum_r;
                    addsub_operand_b_r <= product_r[2];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_B_ADD2_WAIT;
                end
                STATE_BOX_B_ADD2_WAIT: begin
                    if (addsub_done) begin
                        lhs_r <= fp_abs(addsub_result);
                        state_r <= STATE_BOX_BP_MUL_ISSUE;
                    end
                end
                STATE_BOX_BP_MUL_ISSUE: begin
                    mul_operand_a_r[0] <= bf_matrix_r[6 + box_axis];
                    mul_operand_b_r[0] <= obb_extent_r[2];
                    mul_operand_a_r[1] <= bf_matrix_r[3 + box_axis];
                    mul_operand_b_r[1] <= obb_extent_r[1];
                    mul_operand_a_r[2] <= bf_matrix_r[box_axis];
                    mul_operand_b_r[2] <= obb_extent_r[0];
                    mul_start_r     <= 4'b0111;
                    mul_seen_r      <= 4'd0;
                    mul_wait_mask_r <= 4'b0111;
                    state_r         <= STATE_BOX_BP_MUL_WAIT;
                end
                STATE_BOX_BP_MUL_WAIT: begin
                    if (mul_done[0]) product_r[0] <= mul_result[0];
                    if (mul_done[1]) product_r[1] <= mul_result[1];
                    if (mul_done[2]) product_r[2] <= mul_result[2];
                    mul_seen_r <= mul_completed;
                    if ((mul_completed & mul_wait_mask_r) == mul_wait_mask_r)
                        state_r <= STATE_BOX_BP_ADD1_ISSUE;
                end
                STATE_BOX_BP_ADD1_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= product_r[0];
                    addsub_operand_b_r <= product_r[1];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_BP_ADD1_WAIT;
                end
                STATE_BOX_BP_ADD1_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_BOX_BP_ADD2_ISSUE;
                    end
                end
                STATE_BOX_BP_ADD2_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= sum_r;
                    addsub_operand_b_r <= product_r[2];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_BP_ADD2_WAIT;
                end
                STATE_BOX_BP_ADD2_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_BOX_B_RHS_ISSUE;
                    end
                end
                STATE_BOX_B_RHS_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= aabb_extent_r[box_axis];
                    addsub_operand_b_r <= sum_r;
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_BOX_B_RHS_WAIT;
                end
                STATE_BOX_B_RHS_WAIT: begin
                    if (addsub_done) begin
                        rhs_r <= addsub_result;
                        state_r <= STATE_BOX_CMP_ISSUE;
                    end
                end
                STATE_BOX_CMP_ISSUE: begin
                    cmp_operand_a_r <= lhs_r;
                    cmp_operand_b_r <= rhs_r;
                    cmp_start_r     <= 1'b1;
                    state_r         <= STATE_BOX_CMP_WAIT;
                end
                STATE_BOX_CMP_WAIT: begin
                    if (cmp_done) begin
                        box_normal_tests <= box_normal_tests + 32'd1;
                        if (cmp_greater_than) begin
                            early_return_count <= early_return_count + 32'd1;
                            skipped_operation_count <= 32'd14 -
                                {29'd0, box_index_r};
                            overlap <= 1'b0;
                            state_r <= STATE_RETURN_DISPATCH;
                        end else if (box_index_r == 3'd5) begin
                            edge_index_r <= 4'd0;
                            state_r <= STATE_EDGE_DISPATCH;
                        end else begin
                            box_index_r <= box_index_r + 3'd1;
                            state_r <= STATE_BOX_DISPATCH;
                        end
                    end
                end

                STATE_EDGE_DISPATCH: begin
                    operation_dispatch_count <= operation_dispatch_count + 32'd1;
                    trace_dispatch_valid <= 1'b1;
                    trace_dispatch_type <= RT_OP_CLUSTER_B;
                    state_r <= STATE_EDGE_MUL1_ISSUE;
                end
                STATE_EDGE_MUL1_ISSUE: begin
                    mul_operand_a_r[0] <= translation_r[edge_other_a];
                    mul_operand_b_r[0] <=
                        b_matrix_r[edge_next_a * 3 + edge_axis_b];
                    mul_operand_a_r[1] <= translation_r[edge_next_a];
                    mul_operand_b_r[1] <=
                        b_matrix_r[edge_other_a * 3 + edge_axis_b];
                    mul_operand_a_r[2] <= obb_extent_r[edge_next_a];
                    mul_operand_b_r[2] <=
                        bf_matrix_r[edge_other_a * 3 + edge_axis_b];
                    mul_operand_a_r[3] <= obb_extent_r[edge_other_a];
                    mul_operand_b_r[3] <=
                        bf_matrix_r[edge_next_a * 3 + edge_axis_b];
                    mul_start_r     <= 4'b1111;
                    mul_seen_r      <= 4'd0;
                    mul_wait_mask_r <= 4'b1111;
                    state_r         <= STATE_EDGE_MUL1_WAIT;
                end
                STATE_EDGE_MUL1_WAIT: begin
                    if (mul_done[0]) product_r[0] <= mul_result[0];
                    if (mul_done[1]) product_r[1] <= mul_result[1];
                    if (mul_done[2]) product_r[2] <= mul_result[2];
                    if (mul_done[3]) product_r[3] <= mul_result[3];
                    mul_seen_r <= mul_completed;
                    if ((mul_completed & mul_wait_mask_r) == mul_wait_mask_r)
                        state_r <= STATE_EDGE_MUL2_ISSUE;
                end
                STATE_EDGE_MUL2_ISSUE: begin
                    addsub_subtract_r  <= 1'b1;
                    addsub_operand_a_r <= product_r[0];
                    addsub_operand_b_r <= product_r[1];
                    addsub_start_r     <= 1'b1;
                    mul_operand_a_r[0] <= aabb_extent_r[edge_next_b];
                    mul_operand_b_r[0] <=
                        bf_matrix_r[edge_axis_a * 3 + edge_other_b];
                    mul_operand_a_r[1] <= aabb_extent_r[edge_other_b];
                    mul_operand_b_r[1] <=
                        bf_matrix_r[edge_axis_a * 3 + edge_next_b];
                    mul_start_r       <= 4'b0011;
                    mul_seen_r        <= 4'd0;
                    mul_wait_mask_r   <= 4'b0011;
                    edge_lhs_done_r   <= 1'b0;
                    state_r           <= STATE_EDGE_MUL2_WAIT;
                end
                STATE_EDGE_MUL2_WAIT: begin
                    if (addsub_done) begin
                        lhs_r <= fp_abs(addsub_result);
                        edge_lhs_done_r <= 1'b1;
                    end
                    if (mul_done[0]) product_r[0] <= mul_result[0];
                    if (mul_done[1]) product_r[1] <= mul_result[1];
                    mul_seen_r <= mul_completed;
                    if ((edge_lhs_done_r || addsub_done) &&
                        (mul_completed & mul_wait_mask_r) == mul_wait_mask_r)
                        state_r <= STATE_EDGE_ADD1_ISSUE;
                end
                STATE_EDGE_ADD1_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= product_r[2];
                    addsub_operand_b_r <= product_r[3];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_EDGE_ADD1_WAIT;
                end
                STATE_EDGE_ADD1_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_EDGE_ADD2_ISSUE;
                    end
                end
                STATE_EDGE_ADD2_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= sum_r;
                    addsub_operand_b_r <= product_r[0];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_EDGE_ADD2_WAIT;
                end
                STATE_EDGE_ADD2_WAIT: begin
                    if (addsub_done) begin
                        sum_r <= addsub_result;
                        state_r <= STATE_EDGE_ADD3_ISSUE;
                    end
                end
                STATE_EDGE_ADD3_ISSUE: begin
                    addsub_subtract_r  <= 1'b0;
                    addsub_operand_a_r <= sum_r;
                    addsub_operand_b_r <= product_r[1];
                    addsub_start_r     <= 1'b1;
                    state_r            <= STATE_EDGE_ADD3_WAIT;
                end
                STATE_EDGE_ADD3_WAIT: begin
                    if (addsub_done) begin
                        rhs_r <= addsub_result;
                        state_r <= STATE_EDGE_CMP_ISSUE;
                    end
                end
                STATE_EDGE_CMP_ISSUE: begin
                    cmp_operand_a_r <= lhs_r;
                    cmp_operand_b_r <= rhs_r;
                    cmp_start_r     <= 1'b1;
                    state_r         <= STATE_EDGE_CMP_WAIT;
                end
                STATE_EDGE_CMP_WAIT: begin
                    if (cmp_done) begin
                        edge_edge_tests <= edge_edge_tests + 32'd1;
                        if (cmp_greater_than) begin
                            // RoboGPU has conditional-return records for axes
                            // 1-14.  Axis 15 is normal completion because no
                            // collision work remains to skip.
                            if (edge_index_r != 4'd8)
                                early_return_count <= early_return_count + 32'd1;
                            if (edge_index_r != 4'd8)
                                skipped_operation_count <= 32'd8 -
                                    {28'd0, edge_index_r};
                            overlap <= 1'b0;
                            if (edge_index_r != 4'd8) begin
                                state_r <= STATE_RETURN_DISPATCH;
                            end else begin
                                busy    <= 1'b0;
                                done    <= 1'b1;
                                state_r <= STATE_IDLE;
                            end
                        end else if (edge_index_r == 4'd8) begin
                            overlap <= 1'b1;
                            busy    <= 1'b0;
                            done    <= 1'b1;
                            state_r <= STATE_IDLE;
                        end else begin
                            edge_index_r <= edge_index_r + 4'd1;
                            state_r <= STATE_EDGE_DISPATCH;
                        end
                    end
                end

                // With allow_return=1 and predicate_return=0, RoboGPU sends
                // RT_RETURN through its operation unit with predicate=false.
                // That operation has one cycle of modeled latency.
                STATE_RETURN_DISPATCH: begin
                    operation_dispatch_count <= operation_dispatch_count + 32'd1;
                    trace_dispatch_valid <= 1'b1;
                    trace_dispatch_type <= RT_RETURN;
                    busy    <= 1'b0;
                    done    <= 1'b1;
                    state_r <= STATE_IDLE;
                end

                default: begin
                    busy    <= 1'b0;
                    overlap <= 1'b0;
                    done    <= 1'b1;
                    state_r <= STATE_IDLE;
                end
            endcase
        end
    end

    wire unused_busy_signals = &{1'b0, addsub_busy, mul_busy, cmp_busy};
endmodule
