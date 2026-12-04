module tta_interconnect (
    input  wire [2:0]  operation,
    input  wire        abs_valid,
    input  wire [31:0] abs_operand,
    input  wire        addsub_done,
    input  wire [31:0] addsub_result,
    input  wire        multiply_done,
    input  wire [31:0] multiply_result,
    input  wire        compare_done,
    input  wire        compare_greater_than,
    output reg         transfer_valid,
    output reg  [31:0] transfer_data,
    output reg         compare_transfer
);
    localparam [2:0] MICRO_ABS = 3'd1;
    localparam [2:0] MICRO_ADD = 3'd2;
    localparam [2:0] MICRO_SUB = 3'd3;
    localparam [2:0] MICRO_MUL = 3'd4;
    localparam [2:0] MICRO_CMP = 3'd5;

    always @* begin
        transfer_valid   = 1'b0;
        transfer_data    = 32'd0;
        compare_transfer = 1'b0;
        case (operation)
            MICRO_ABS: begin
                transfer_valid = abs_valid;
                transfer_data  = {1'b0, abs_operand[30:0]};
            end
            MICRO_ADD, MICRO_SUB: begin
                transfer_valid = addsub_done;
                transfer_data  = addsub_result;
            end
            MICRO_MUL: begin
                transfer_valid = multiply_done;
                transfer_data  = multiply_result;
            end
            MICRO_CMP: begin
                transfer_valid   = compare_done;
                transfer_data    = {31'd0, compare_greater_than};
                compare_transfer = compare_greater_than;
            end
            default: begin
                transfer_valid = 1'b0;
                transfer_data  = 32'd0;
            end
        endcase
    end
endmodule
