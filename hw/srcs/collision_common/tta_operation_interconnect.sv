module tta_operation_interconnect (
    input wire clk, input wire rst_n, input wire start,
    input wire [4:0] source_type, input wire [4:0] destination_type,
    output reg busy, output reg done, output reg [4:0] routed_type
);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy <= 1'b0; done <= 1'b0; routed_type <= 5'd0;
        end else begin
            done <= 1'b0;
            if (start && !busy && source_type != destination_type) begin
                busy <= 1'b1;
                routed_type <= destination_type;
            end else if (busy) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end
endmodule
