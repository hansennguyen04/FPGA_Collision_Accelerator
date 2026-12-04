module fp32_addsub (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        subtract,
    input  wire [31:0] operand_a,
    input  wire [31:0] operand_b,
    output reg         busy,
    output reg         done,
    output reg  [31:0] result
);
    localparam [1:0] STATE_IDLE = 2'd0;
    localparam [1:0] STATE_SEND = 2'd1;
    localparam [1:0] STATE_WAIT = 2'd2;

    reg [1:0] state_r;
    reg subtract_r;
    reg [31:0] operand_a_r;
    reg [31:0] operand_b_r;
    reg a_sent_r;
    reg b_sent_r;

    wire add_a_ready;
    wire add_b_ready;
    wire add_result_valid;
    wire [31:0] add_result;
    wire sub_a_ready;
    wire sub_b_ready;
    wire sub_result_valid;
    wire [31:0] sub_result;

    wire selected_a_ready = subtract_r ? sub_a_ready : add_a_ready;
    wire selected_b_ready = subtract_r ? sub_b_ready : add_b_ready;
    wire selected_result_valid = subtract_r ? sub_result_valid : add_result_valid;
    wire [31:0] selected_result = subtract_r ? sub_result : add_result;

    wire add_a_valid = state_r == STATE_SEND && !a_sent_r && !subtract_r;
    wire add_b_valid = state_r == STATE_SEND && !b_sent_r && !subtract_r;
    wire sub_a_valid = state_r == STATE_SEND && !a_sent_r && subtract_r;
    wire sub_b_valid = state_r == STATE_SEND && !b_sent_r && subtract_r;

    collision_fp_add add_core (
        .aclk(clk),
        .aresetn(rst_n),
        .s_axis_a_tvalid(add_a_valid),
        .s_axis_a_tready(add_a_ready),
        .s_axis_a_tdata(operand_a_r),
        .s_axis_b_tvalid(add_b_valid),
        .s_axis_b_tready(add_b_ready),
        .s_axis_b_tdata(operand_b_r),
        .m_axis_result_tvalid(add_result_valid),
        .m_axis_result_tready(1'b1),
        .m_axis_result_tdata(add_result)
    );

    collision_fp_sub sub_core (
        .aclk(clk),
        .aresetn(rst_n),
        .s_axis_a_tvalid(sub_a_valid),
        .s_axis_a_tready(sub_a_ready),
        .s_axis_a_tdata(operand_a_r),
        .s_axis_b_tvalid(sub_b_valid),
        .s_axis_b_tready(sub_b_ready),
        .s_axis_b_tdata(operand_b_r),
        .m_axis_result_tvalid(sub_result_valid),
        .m_axis_result_tready(1'b1),
        .m_axis_result_tdata(sub_result)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_r     <= STATE_IDLE;
            subtract_r  <= 1'b0;
            operand_a_r <= 32'd0;
            operand_b_r <= 32'd0;
            a_sent_r    <= 1'b0;
            b_sent_r    <= 1'b0;
            busy        <= 1'b0;
            done        <= 1'b0;
            result      <= 32'd0;
        end else begin
            done <= 1'b0;
            case (state_r)
                STATE_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        subtract_r  <= subtract;
                        operand_a_r <= operand_a;
                        operand_b_r <= operand_b;
                        a_sent_r    <= 1'b0;
                        b_sent_r    <= 1'b0;
                        busy        <= 1'b1;
                        state_r     <= STATE_SEND;
                    end
                end
                STATE_SEND: begin
                    if (!a_sent_r && selected_a_ready)
                        a_sent_r <= 1'b1;
                    if (!b_sent_r && selected_b_ready)
                        b_sent_r <= 1'b1;
                    if ((a_sent_r || selected_a_ready) &&
                        (b_sent_r || selected_b_ready))
                        state_r <= STATE_WAIT;
                end
                STATE_WAIT: begin
                    if (selected_result_valid) begin
                        result  <= selected_result;
                        busy    <= 1'b0;
                        done    <= 1'b1;
                        state_r <= STATE_IDLE;
                    end
                end
                default: state_r <= STATE_IDLE;
            endcase
        end
    end
endmodule
