module fp32_cmp (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [31:0] operand_a,
    input  wire [31:0] operand_b,
    output reg         busy,
    output reg         done,
    output reg         greater_than
);
    localparam [1:0] STATE_IDLE = 2'd0;
    localparam [1:0] STATE_SEND = 2'd1;
    localparam [1:0] STATE_WAIT = 2'd2;

    reg [1:0] state_r;
    reg [31:0] operand_a_r;
    reg [31:0] operand_b_r;
    reg a_sent_r;
    reg b_sent_r;
    wire a_ready;
    wire b_ready;
    wire result_valid;
    wire [7:0] result_data;
    wire a_valid = state_r == STATE_SEND && !a_sent_r;
    wire b_valid = state_r == STATE_SEND && !b_sent_r;

    collision_fp_gt compare_core (
        .aclk(clk),
        .aresetn(rst_n),
        .s_axis_a_tvalid(a_valid),
        .s_axis_a_tready(a_ready),
        .s_axis_a_tdata(operand_a_r),
        .s_axis_b_tvalid(b_valid),
        .s_axis_b_tready(b_ready),
        .s_axis_b_tdata(operand_b_r),
        .m_axis_result_tvalid(result_valid),
        .m_axis_result_tready(1'b1),
        .m_axis_result_tdata(result_data)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r     <= STATE_IDLE;
            operand_a_r <= 32'd0;
            operand_b_r <= 32'd0;
            a_sent_r    <= 1'b0;
            b_sent_r    <= 1'b0;
            busy        <= 1'b0;
            done        <= 1'b0;
            greater_than <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state_r)
                STATE_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        operand_a_r <= operand_a;
                        operand_b_r <= operand_b;
                        a_sent_r    <= 1'b0;
                        b_sent_r    <= 1'b0;
                        busy        <= 1'b1;
                        state_r     <= STATE_SEND;
                    end
                end
                STATE_SEND: begin
                    if (!a_sent_r && a_ready)
                        a_sent_r <= 1'b1;
                    if (!b_sent_r && b_ready)
                        b_sent_r <= 1'b1;
                    if ((a_sent_r || a_ready) && (b_sent_r || b_ready))
                        state_r <= STATE_WAIT;
                end
                STATE_WAIT: begin
                    if (result_valid) begin
                        greater_than <= result_data[0];
                        busy         <= 1'b0;
                        done         <= 1'b1;
                        state_r      <= STATE_IDLE;
                    end
                end
                default: state_r <= STATE_IDLE;
            endcase
        end
    end
endmodule
