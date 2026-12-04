`timescale 1ns / 1ps

module robogpu_fifo_bank #(
    parameter integer DEPTH = 8,
    parameter integer ADDRESS_WIDTH = 3
) (
    input  wire                     clk,
    input  wire                     write_enable,
    input  wire [ADDRESS_WIDTH-1:0] write_address,
    input  wire               [7:0] write_data,
    input  wire [ADDRESS_WIDTH-1:0] read_address,
    output wire               [7:0] read_data
);
    (* ram_style = "distributed" *) reg [7:0] memory [0:DEPTH-1];

    assign read_data = memory[read_address];

    always @(posedge clk) begin
        if (write_enable)
            memory[write_address] <= write_data;
    end
endmodule

module robogpu_context_fifo #(
    parameter integer DEPTH = 32,
    parameter integer MAX_PUSH = 8
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire  [3:0]  push_count,
    input  wire [63:0]  push_contexts,
    output wire         pop_valid,
    output wire  [7:0]  pop_context,
    output reg   [7:0]  occupancy,
    output reg          overflow
);
    localparam integer POINTER_WIDTH = $clog2(DEPTH);
    localparam integer BANK_COUNT = MAX_PUSH;
    localparam integer BANK_WIDTH = $clog2(BANK_COUNT);
    localparam integer ROW_COUNT = DEPTH / BANK_COUNT;
    localparam integer ROW_WIDTH = ROW_COUNT > 1 ? $clog2(ROW_COUNT) : 1;

    reg [POINTER_WIDTH-1:0] head;
    reg [POINTER_WIDTH-1:0] tail;
    reg [BANK_COUNT-1:0] bank_write_enable;
    reg [ROW_WIDTH-1:0] bank_write_row [0:BANK_COUNT-1];
    reg [7:0] bank_write_data [0:BANK_COUNT-1];
    wire [BANK_COUNT*8-1:0] bank_read_data;
    wire [ROW_WIDTH-1:0] bank_read_row = head >> BANK_WIDTH;
    reg [7:0] next_occupancy;
    reg next_overflow;

    integer index;
    integer write_address;
    always @* begin
        bank_write_enable = 0;
        for (index = 0; index < BANK_COUNT; index = index + 1) begin
            bank_write_row[index] = 0;
            bank_write_data[index] = 0;
        end
        for (index = 0; index < BANK_COUNT; index = index + 1) begin
            if (index < push_count) begin
                write_address = (tail + index) & (DEPTH - 1);
                bank_write_enable[write_address & (BANK_COUNT - 1)] = 1'b1;
                bank_write_row[write_address & (BANK_COUNT - 1)] =
                    write_address >> BANK_WIDTH;
                bank_write_data[write_address & (BANK_COUNT - 1)] =
                    push_contexts[index*8 +: 8];
            end
        end
        next_occupancy = occupancy + push_count - pop_valid;
        next_overflow = occupancy + push_count - pop_valid > DEPTH;
    end

    assign pop_valid = occupancy != 0;
    assign pop_context = bank_read_data[head[BANK_WIDTH-1:0]*8 +: 8];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head <= 0;
            tail <= 0;
            occupancy <= 0;
            overflow <= 1'b0;
        end else begin
            if (pop_valid)
                head <= head + 1'b1;
            if (push_count != 0)
                tail <= tail + push_count;
            occupancy <= next_occupancy;
            overflow <= next_overflow;
        end
    end

    genvar bank;
    generate
        for (bank = 0; bank < BANK_COUNT; bank = bank + 1) begin : banks
            robogpu_fifo_bank #(
                .DEPTH(ROW_COUNT), .ADDRESS_WIDTH(ROW_WIDTH)
            ) memory (
                .clk(clk), .write_enable(bank_write_enable[bank]),
                .write_address(bank_write_row[bank]),
                .write_data(bank_write_data[bank]),
                .read_address(bank_read_row),
                .read_data(bank_read_data[bank*8 +: 8])
            );
        end
    endgenerate
endmodule

module robogpu_op_pipeline #(
    parameter integer LATENCY = 1,
    parameter integer QUEUE_DEPTH = 32,
    parameter integer MAX_EARLY_INPUTS = 2,
    parameter integer MAX_LATE_INPUTS = 2
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire  [3:0]  early_count,
    input  wire [63:0]  early_contexts,
    input  wire  [3:0]  late_count,
    input  wire [63:0]  late_contexts,
    input  wire  [3:0]  start_metadata,
    output wire         start_valid,
    output wire  [7:0]  start_context,
    output wire         complete_valid,
    output wire  [7:0]  complete_context,
    output wire  [3:0]  complete_metadata,
    output reg   [7:0]  queue_occupancy,
    output reg   [7:0]  execution_occupancy,
    output reg          overflow
);
    localparam integer POINTER_WIDTH = $clog2(QUEUE_DEPTH);
    localparam integer BANK_COUNT = MAX_EARLY_INPUTS + MAX_LATE_INPUTS;
    localparam integer BANK_WIDTH = $clog2(BANK_COUNT);
    localparam integer ROW_COUNT = QUEUE_DEPTH / BANK_COUNT;
    localparam integer ROW_WIDTH = ROW_COUNT > 1 ? $clog2(ROW_COUNT) : 1;

    reg [POINTER_WIDTH-1:0] queue_head;
    reg [BANK_COUNT-1:0] bank_write_enable;
    reg [ROW_WIDTH-1:0] bank_write_row [0:BANK_COUNT-1];
    reg [7:0] bank_write_data [0:BANK_COUNT-1];
    reg [7:0] next_queue_occupancy;
    reg next_queue_overflow;
    wire [BANK_COUNT*8-1:0] bank_read_data;
    wire [ROW_WIDTH-1:0] bank_read_row = queue_head >> BANK_WIDTH;
    reg [7:0] pipeline_context [0:LATENCY-1];
    reg [3:0] pipeline_metadata [0:LATENCY-1];
    reg pipeline_valid [0:LATENCY-1];

    wire start_from_queue = queue_occupancy != 0;
    wire consume_early = !start_from_queue && early_count != 0;
    wire [POINTER_WIDTH-1:0] queue_tail =
        queue_head + queue_occupancy[POINTER_WIDTH-1:0];
    assign start_valid = start_from_queue || early_count != 0;
    assign start_context = start_from_queue ?
                           bank_read_data[
                               queue_head[BANK_WIDTH-1:0]*8 +: 8] :
                           early_contexts[7:0];
    assign complete_valid = pipeline_valid[0];
    assign complete_context = pipeline_context[0];
    assign complete_metadata = pipeline_metadata[0];

    integer index;
    integer input_index;
    integer next_count;
    integer next_execution_count;
    integer write_rank;
    integer available_slots;
    integer write_address;
    integer bank_index;

    always @* begin
        bank_write_enable = 0;
        for (bank_index = 0; bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin
            bank_write_row[bank_index] = 0;
            bank_write_data[bank_index] = 0;
        end

        next_count = queue_occupancy - start_from_queue;
        available_slots = QUEUE_DEPTH - next_count;
        write_rank = 0;
        next_queue_overflow = 1'b0;
        for (input_index = 0; input_index < MAX_EARLY_INPUTS;
             input_index = input_index + 1) begin
            if (input_index < early_count &&
                !(consume_early && input_index == 0)) begin
                if (write_rank < available_slots) begin
                    write_address = (queue_tail + write_rank) &
                                    (QUEUE_DEPTH - 1);
                    bank_write_enable[write_address & (BANK_COUNT - 1)] =
                        1'b1;
                    bank_write_row[write_address & (BANK_COUNT - 1)] =
                        write_address >> BANK_WIDTH;
                    bank_write_data[write_address & (BANK_COUNT - 1)] =
                        early_contexts[input_index * 8 +: 8];
                    next_count = next_count + 1;
                end else begin
                    next_queue_overflow = 1'b1;
                end
                write_rank = write_rank + 1;
            end
        end
        for (input_index = 0; input_index < MAX_LATE_INPUTS;
             input_index = input_index + 1) begin
            if (input_index < late_count) begin
                if (write_rank < available_slots) begin
                    write_address = (queue_tail + write_rank) &
                                    (QUEUE_DEPTH - 1);
                    bank_write_enable[write_address & (BANK_COUNT - 1)] =
                        1'b1;
                    bank_write_row[write_address & (BANK_COUNT - 1)] =
                        write_address >> BANK_WIDTH;
                    bank_write_data[write_address & (BANK_COUNT - 1)] =
                        late_contexts[input_index * 8 +: 8];
                    next_count = next_count + 1;
                end else begin
                    next_queue_overflow = 1'b1;
                end
                write_rank = write_rank + 1;
            end
        end
        next_queue_occupancy = next_count[7:0];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            queue_occupancy <= 8'd0;
            queue_head <= 0;
            execution_occupancy <= 8'd0;
            overflow <= 1'b0;
            for (index = 0; index < LATENCY; index = index + 1) begin
                pipeline_context[index] <= 8'd0;
                pipeline_metadata[index] <= 4'd0;
                pipeline_valid[index] <= 1'b0;
            end
        end else begin
            overflow <= next_queue_overflow;

            for (index = 0; index < LATENCY - 1; index = index + 1) begin
                pipeline_context[index] <= pipeline_context[index + 1];
                pipeline_metadata[index] <= pipeline_metadata[index + 1];
                pipeline_valid[index] <= pipeline_valid[index + 1];
            end
            pipeline_context[LATENCY - 1] <= start_context;
            pipeline_metadata[LATENCY - 1] <= start_metadata;
            pipeline_valid[LATENCY - 1] <= start_valid;

            next_execution_count = execution_occupancy;
            if (complete_valid)
                next_execution_count = next_execution_count - 1;
            if (start_valid)
                next_execution_count = next_execution_count + 1;
            execution_occupancy <= next_execution_count[7:0];

            if (start_from_queue)
                queue_head <= queue_head + 1'b1;
            queue_occupancy <= next_queue_occupancy;
        end
    end

    genvar bank;
    generate
        for (bank = 0; bank < BANK_COUNT; bank = bank + 1) begin : queue_banks
            robogpu_fifo_bank #(
                .DEPTH(ROW_COUNT), .ADDRESS_WIDTH(ROW_WIDTH)
            ) memory (
                .clk(clk), .write_enable(bank_write_enable[bank]),
                .write_address(bank_write_row[bank]),
                .write_data(bank_write_data[bank]),
                .read_address(bank_read_row),
                .read_data(bank_read_data[bank*8 +: 8])
            );
        end
    endgenerate
endmodule
