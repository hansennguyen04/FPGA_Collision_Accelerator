`timescale 1ns / 1ps

module robogpu_rt_scheduler #(
    parameter integer FUNC_TYPE = 1,
    parameter integer MAX_CONTEXTS = 128,
    parameter integer FUNCTION_UNITS = 4,
    parameter integer TRACE_ENABLE = 0
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire  [3:0]  submit_count,
    input  wire [63:0]  submit_context_ids,
    input  wire [31:0]  submit_return_axes,
    output reg          busy,
    output reg          done,
    output reg  [31:0]  cycle_count,
    output reg  [31:0]  accepted_count,
    output reg  [31:0]  completed_count,
    output reg  [31:0]  operation_dispatch_count,
    output reg  [31:0]  interconnect_transition_count,
    output reg  [31:0]  failed_arbitration_count
);
    localparam integer FUNCTION_BANDWIDTH = 2;
    localparam integer OP_COUNT = 18;
    localparam integer ACTIVE_OPS = FUNC_TYPE == 1 ? 5 :
                                    (FUNC_TYPE == 0 ? 4 : 3);
    localparam integer PENDING_DEPTH = MAX_CONTEXTS;
    localparam integer QUEUE_DEPTH = (MAX_CONTEXTS + FUNCTION_UNITS - 1) /
                                     FUNCTION_UNITS;
    localparam integer RT_RETURN = 14;
    localparam integer RT_CLUSTER_A = 15;
    localparam integer RT_CLUSTER_B = 16;
    localparam integer RT_CLUSTER_C = 17;

    localparam integer EVENT_ACCEPT = 0;
    localparam integer EVENT_START = 1;
    localparam integer EVENT_COMPLETE = 2;
    localparam integer EVENT_DONE = 3;
    localparam integer EVENT_IC_ENTER = 4;
    localparam integer EVENT_ARB_FAIL = 5;
    localparam integer EVENT_IC_EXIT = 6;
    localparam integer EVENT_IC_START = 7;

    reg [7:0] pending_memory [0:PENDING_DEPTH-1];
    integer pending_head, pending_tail, pending_count;

    reg [5:0] context_pc [0:MAX_CONTEXTS-1];
    reg [3:0] context_axis [0:MAX_CONTEXTS-1];
    reg context_predicate [0:MAX_CONTEXTS-1];

    reg [7:0] op_queue_memory [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1][0:QUEUE_DEPTH-1];
    integer op_queue_head [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];
    integer op_queue_tail [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];
    integer op_queue_count [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];
    integer op_cooldown [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];

    reg [7:0] op_execution_context [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1][0:QUEUE_DEPTH-1];
    reg [31:0] op_execution_due [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1][0:QUEUE_DEPTH-1];
    integer op_execution_head [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];
    integer op_execution_tail [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];
    integer op_execution_count [0:FUNCTION_UNITS-1][0:ACTIVE_OPS-1];

    reg [7:0] ic_input_memory [0:FUNCTION_UNITS-1][0:QUEUE_DEPTH-1];
    integer ic_input_head [0:FUNCTION_UNITS-1];
    integer ic_input_tail [0:FUNCTION_UNITS-1];
    integer ic_input_count [0:FUNCTION_UNITS-1];
    reg [7:0] ic_output_memory [0:FUNCTION_UNITS-1][0:QUEUE_DEPTH-1];
    integer ic_output_head [0:FUNCTION_UNITS-1];
    integer ic_output_tail [0:FUNCTION_UNITS-1];
    integer ic_output_count [0:FUNCTION_UNITS-1];
    reg [7:0] ic_execution_context [0:FUNCTION_UNITS-1][0:OP_COUNT-1];
    reg ic_execution_valid [0:FUNCTION_UNITS-1][0:OP_COUNT-1];

    integer active_count [0:FUNCTION_UNITS-1];
    integer last_operation [0:FUNCTION_UNITS-1];
    integer last_function_unit;
    integer total_active;
    reg running_r;

    integer fu, fu_offset, op, op_slot_r, active_offset, first_active_slot;
    integer lane, slot;
    integer uid, next_op, start_uid, complete_uid, latency;
    integer original_outputs, arbitration [0:OP_COUNT-1];
    reg start_valid, complete_valid;

`ifndef SYNTHESIS
`define ROBOGPU_TRACE_EVENT(a, b, c, d) emit_event(a, b, c, d)
`define ROBOGPU_TRACE_SNAPSHOT emit_snapshot()
    integer trace_file;
    initial begin
        if (TRACE_ENABLE != 0) begin
            if (FUNC_TYPE == 1)
                trace_file = $fopen("/tmp/robogpu_rtl_tta.csv", "w");
            else if (FUNC_TYPE == 0)
                trace_file = $fopen("/tmp/robogpu_rtl_robocore.csv", "w");
            else
                trace_file = $fopen("/tmp/robogpu_rtl_contention.csv", "w");
        end
    end

    task automatic emit_event;
        input integer event_code;
        input integer event_fu;
        input integer event_uid;
        input integer event_op;
        begin
            if (TRACE_ENABLE != 0)
                $fdisplay(trace_file, "%0d,%0d,%0d,%0d,%0d,0,0,0,0",
                          cycle_count, event_fu, event_code, event_uid, event_op);
        end
    endtask

    task automatic emit_snapshot;
        integer snap_fu, snap_op, snap_lane;
        integer op_inputs, op_execution, interconnect_occupancy;
        begin
            if (TRACE_ENABLE != 0) begin
                op_inputs = 0;
                op_execution = 0;
                interconnect_occupancy = 0;
                for (snap_fu = 0; snap_fu < FUNCTION_UNITS;
                     snap_fu = snap_fu + 1) begin
                    interconnect_occupancy = interconnect_occupancy +
                        ic_input_count[snap_fu] + ic_output_count[snap_fu];
                    for (snap_lane = 0; snap_lane < OP_COUNT;
                         snap_lane = snap_lane + 1)
                        if (ic_execution_valid[snap_fu][snap_lane])
                            interconnect_occupancy = interconnect_occupancy + 1;
                    for (snap_op = 0; snap_op < ACTIVE_OPS;
                         snap_op = snap_op + 1) begin
                        op_inputs = op_inputs + op_queue_count[snap_fu][snap_op];
                        op_execution = op_execution +
                            op_execution_count[snap_fu][snap_op];
                    end
                end
                $fdisplay(trace_file, "%0d,-1,8,-1,-1,%0d,%0d,%0d,%0d",
                          cycle_count, op_inputs, op_execution,
                          interconnect_occupancy, pending_count);
            end
        end
    endtask
`else
`define ROBOGPU_TRACE_EVENT(a, b, c, d)
`define ROBOGPU_TRACE_SNAPSHOT
`endif

    function automatic integer operation_latency;
        input integer operation;
        begin
            case (operation)
                0: operation_latency = 1;
                1: operation_latency = 3;
                2: operation_latency = 4;
                3: operation_latency = 5;
                4: operation_latency = 2;
                5: operation_latency = 2;
                6: operation_latency = 1;
                7: operation_latency = 1;
                8: operation_latency = 12;
                9: operation_latency = 12;
                10: operation_latency = 11;
                11: operation_latency = 13;
                12: operation_latency = 37;
                13: operation_latency = 14;
                14: operation_latency = 1;
                15, 16, 17: operation_latency = 16;
                default: operation_latency = 1;
            endcase
        end
    endfunction

    function automatic integer queue_next;
        input integer pointer;
        begin
            queue_next = pointer == QUEUE_DEPTH - 1 ? 0 : pointer + 1;
        end
    endfunction

    function automatic integer pending_next;
        input integer pointer;
        begin
            pending_next = pointer == PENDING_DEPTH - 1 ? 0 : pointer + 1;
        end
    endfunction

    function automatic integer function_unit_offset;
        input integer base;
        input integer offset;
        integer sum;
        begin
            sum = base + offset;
            function_unit_offset = sum >= FUNCTION_UNITS ?
                                   sum - FUNCTION_UNITS : sum;
        end
    endfunction

    function automatic integer operation_initiation;
        input integer operation;
        begin
            operation_initiation = operation == 2 ? 3 : 1;
        end
    endfunction

    function automatic integer operation_slot;
        input integer operation;
        begin
            operation_slot = -1;
            if (FUNC_TYPE == 1) begin
                case (operation)
                    1: operation_slot = 0;
                    6: operation_slot = 1;
                    8: operation_slot = 2;
                    9: operation_slot = 3;
                    13: operation_slot = 4;
                    default: operation_slot = -1;
                endcase
            end else if (FUNC_TYPE == 0) begin
                case (operation)
                    14: operation_slot = 0;
                    15: operation_slot = 1;
                    16: operation_slot = 2;
                    17: operation_slot = 3;
                    default: operation_slot = -1;
                endcase
            end else begin
                case (operation)
                    6: operation_slot = 0;
                    8: operation_slot = 1;
                    9: operation_slot = 2;
                    default: operation_slot = -1;
                endcase
            end
        end
    endfunction

    function automatic integer slot_operation;
        input integer active_slot;
        begin
            if (FUNC_TYPE == 1) begin
                case (active_slot)
                    0: slot_operation = 1;
                    1: slot_operation = 6;
                    2: slot_operation = 8;
                    3: slot_operation = 9;
                    default: slot_operation = 13;
                endcase
            end else if (FUNC_TYPE == 0) begin
                slot_operation = RT_RETURN + active_slot;
            end else begin
                case (active_slot)
                    0: slot_operation = 6;
                    1: slot_operation = 8;
                    default: slot_operation = 9;
                endcase
            end
        end
    endfunction

    function automatic integer tta_operation;
        input integer pc;
        begin
            case (pc)
                0: tta_operation = 1;
                1: tta_operation = 13;
                2, 3, 4, 6, 10, 13, 16, 20, 24: tta_operation = 1;
                5, 8, 9, 12, 15, 18, 19, 22, 23: tta_operation = 9;
                7, 11, 14, 17, 21, 25, 27, 29, 31, 33, 35, 37, 39, 41, 43:
                    tta_operation = 6;
                26, 28, 30, 32, 34, 36, 38, 40, 42: tta_operation = 8;
                default: tta_operation = 0;
            endcase
        end
    endfunction

    function automatic integer context_length;
        input integer axis;
        begin
            if (FUNC_TYPE == 1)
                context_length = 44;
            else if (FUNC_TYPE == 2)
                context_length = 2;
            else if (axis < 15)
                context_length = axis + 2;
            else
                context_length = 16;
        end
    endfunction

    function automatic integer context_operation;
        input integer ctx;
        input integer pc;
        integer axis;
        begin
            if (FUNC_TYPE == 1) begin
                context_operation = tta_operation(pc);
            end else if (FUNC_TYPE == 2) begin
                if (pc == 0)
                    context_operation = ctx[0] ? 8 : 9;
                else
                    context_operation = 6;
            end else begin
                axis = context_axis[ctx];
                if (pc == 0)
                    context_operation = RT_CLUSTER_C;
                else if (pc <= 6 && pc <= axis)
                    context_operation = RT_CLUSTER_A;
                else if (pc <= axis)
                    context_operation = RT_CLUSTER_B;
                else
                    context_operation = RT_RETURN;
            end
        end
    endfunction

    task automatic enqueue_operation;
        input integer unit_id;
        input integer operation;
        input integer ctx;
        integer active_slot;
        begin
            active_slot = operation_slot(operation);
            op_queue_memory[unit_id][active_slot]
                [op_queue_tail[unit_id][active_slot]] = ctx;
            op_queue_tail[unit_id][active_slot] =
                queue_next(op_queue_tail[unit_id][active_slot]);
            op_queue_count[unit_id][active_slot] =
                op_queue_count[unit_id][active_slot] + 1;
        end
    endtask

    task automatic enqueue_interconnect;
        input integer unit_id;
        input integer ctx;
        begin
            ic_input_memory[unit_id][ic_input_tail[unit_id]] = ctx;
            ic_input_tail[unit_id] = queue_next(ic_input_tail[unit_id]);
            ic_input_count[unit_id] = ic_input_count[unit_id] + 1;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy = 1'b0;
            done = 1'b0;
            cycle_count = 32'd0;
            accepted_count = 32'd0;
            completed_count = 32'd0;
            operation_dispatch_count = 32'd0;
            interconnect_transition_count = 32'd0;
            failed_arbitration_count = 32'd0;
            pending_head = 0;
            pending_tail = 0;
            pending_count = 0;
            last_function_unit = 0;
            total_active = 0;
            running_r = 1'b0;
            for (uid = 0; uid < MAX_CONTEXTS; uid = uid + 1) begin
                context_pc[uid] = 0;
                context_axis[uid] = 15;
                context_predicate[uid] = 1'b1;
            end
            for (fu = 0; fu < FUNCTION_UNITS; fu = fu + 1) begin
                active_count[fu] = 0;
                last_operation[fu] = 0;
                ic_input_head[fu] = 0;
                ic_input_tail[fu] = 0;
                ic_input_count[fu] = 0;
                ic_output_head[fu] = 0;
                ic_output_tail[fu] = 0;
                ic_output_count[fu] = 0;
                for (lane = 0; lane < OP_COUNT; lane = lane + 1)
                    ic_execution_valid[fu][lane] = 1'b0;
                for (op = 0; op < ACTIVE_OPS; op = op + 1) begin
                    op_queue_head[fu][op] = 0;
                    op_queue_tail[fu][op] = 0;
                    op_queue_count[fu][op] = 0;
                    op_cooldown[fu][op] = 0;
                    op_execution_head[fu][op] = 0;
                    op_execution_tail[fu][op] = 0;
                    op_execution_count[fu][op] = 0;
                end
            end
        end else begin
            done = 1'b0;
            if (submit_count != 0)
                running_r = 1'b1;

            // The shared queue is filled before the four function units drain it,
            // matching rt_unit::cycle and rt_func_unit::cycle call ordering.
            for (slot = 0; slot < 8; slot = slot + 1) begin
                if (slot < submit_count) begin
                uid = submit_context_ids[slot * 8 +: 8];
                pending_memory[pending_tail] = uid;
                pending_tail = pending_next(pending_tail);
                pending_count = pending_count + 1;
                context_pc[uid] = 0;
                context_axis[uid] = submit_return_axes[slot * 4 +: 4];
                context_predicate[uid] = 1'b1;
                end
            end

            for (fu_offset = 0; fu_offset < FUNCTION_UNITS;
                 fu_offset = fu_offset + 1) begin
                fu = function_unit_offset(last_function_unit, fu_offset);

                for (lane = 0; lane < FUNCTION_BANDWIDTH; lane = lane + 1) begin
                    if (pending_count > 0) begin
                        uid = pending_memory[pending_head];
                        pending_head = pending_next(pending_head);
                        pending_count = pending_count - 1;
                        next_op = context_operation(uid, 0);
                        enqueue_operation(fu, next_op, uid);
                        active_count[fu] = active_count[fu] + 1;
                        total_active = total_active + 1;
                        accepted_count = accepted_count + 1;
                        `ROBOGPU_TRACE_EVENT(EVENT_ACCEPT, fu, uid, next_op);
                    end
                end

                // Visit only instantiated operations, preserving their order
                // in RoboGPU's rotating 18-operation scan.
                if (FUNC_TYPE == 1) begin
                    if (last_operation[fu] >= 2 && last_operation[fu] <= 6)
                        first_active_slot = 1;
                    else if (last_operation[fu] >= 7 && last_operation[fu] <= 8)
                        first_active_slot = 2;
                    else if (last_operation[fu] == 9)
                        first_active_slot = 3;
                    else if (last_operation[fu] >= 10 &&
                             last_operation[fu] <= 13)
                        first_active_slot = 4;
                    else
                        first_active_slot = 0;
                end else if (FUNC_TYPE == 0) begin
                    if (last_operation[fu] >= RT_CLUSTER_A)
                        first_active_slot = last_operation[fu] - RT_RETURN;
                    else
                        first_active_slot = 0;
                end else begin
                    if (last_operation[fu] >= 7 && last_operation[fu] <= 8)
                        first_active_slot = 1;
                    else if (last_operation[fu] == 9)
                        first_active_slot = 2;
                    else
                        first_active_slot = 0;
                end
                for (active_offset = 0; active_offset < ACTIVE_OPS;
                     active_offset = active_offset + 1) begin
                    op_slot_r = first_active_slot + active_offset;
                    if (op_slot_r >= ACTIVE_OPS)
                        op_slot_r = op_slot_r - ACTIVE_OPS;
                    op = slot_operation(op_slot_r);
                    start_valid = 1'b0;
                    if (op_cooldown[fu][op_slot_r] > 0) begin
                        op_cooldown[fu][op_slot_r] =
                            op_cooldown[fu][op_slot_r] - 1;
                    end else if (op_queue_count[fu][op_slot_r] > 0) begin
                        start_uid = op_queue_memory[fu][op_slot_r]
                            [op_queue_head[fu][op_slot_r]];
                        op_queue_head[fu][op_slot_r] =
                            queue_next(op_queue_head[fu][op_slot_r]);
                        op_queue_count[fu][op_slot_r] =
                            op_queue_count[fu][op_slot_r] - 1;
                        op_cooldown[fu][op_slot_r] =
                            operation_initiation(op) - 1;
                        start_valid = 1'b1;
                        operation_dispatch_count = operation_dispatch_count + 1;
                        `ROBOGPU_TRACE_EVENT(EVENT_START, fu, start_uid, op);
                    end

                    if (start_valid) begin
                        latency = context_predicate[start_uid] ?
                                  operation_latency(op) : 1;
                        op_execution_context[fu][op_slot_r]
                            [op_execution_tail[fu][op_slot_r]] = start_uid;
                        op_execution_due[fu][op_slot_r]
                            [op_execution_tail[fu][op_slot_r]] =
                                cycle_count + latency;
                        op_execution_tail[fu][op_slot_r] = queue_next(
                            op_execution_tail[fu][op_slot_r]);
                        op_execution_count[fu][op_slot_r] =
                            op_execution_count[fu][op_slot_r] + 1;
                    end

                    complete_valid = 1'b0;
                    if (op_execution_count[fu][op_slot_r] > 0 &&
                        op_execution_due[fu][op_slot_r]
                            [op_execution_head[fu][op_slot_r]] == cycle_count) begin
                        complete_valid = 1'b1;
                        complete_uid = op_execution_context[fu][op_slot_r]
                            [op_execution_head[fu][op_slot_r]];
                        op_execution_head[fu][op_slot_r] = queue_next(
                            op_execution_head[fu][op_slot_r]);
                        op_execution_count[fu][op_slot_r] =
                            op_execution_count[fu][op_slot_r] - 1;
                    end

                    if (complete_valid) begin
                        `ROBOGPU_TRACE_EVENT(EVENT_COMPLETE, fu, complete_uid, op);
                        context_pc[complete_uid] = context_pc[complete_uid] + 1;
                        if (context_pc[complete_uid] ==
                            context_length(context_axis[complete_uid])) begin
                            active_count[fu] = active_count[fu] - 1;
                            total_active = total_active - 1;
                            completed_count = completed_count + 1;
                            `ROBOGPU_TRACE_EVENT(EVENT_DONE, fu, complete_uid, op);
                        end else begin
                            next_op = context_operation(
                                complete_uid, context_pc[complete_uid]);
                            if (next_op == RT_RETURN)
                                context_predicate[complete_uid] = 1'b0;
                            if (next_op == op || FUNC_TYPE == 0) begin
                                enqueue_operation(fu, next_op, complete_uid);
                            end else begin
                                enqueue_interconnect(fu, complete_uid);
                                interconnect_transition_count =
                                    interconnect_transition_count + 1;
                                `ROBOGPU_TRACE_EVENT(EVENT_IC_ENTER, fu,
                                                     complete_uid, next_op);
                            end
                        end
                    end
                end
                last_operation[fu] = last_operation[fu] == OP_COUNT - 1 ?
                                     0 : last_operation[fu] + 1;

                for (op = 0; op < OP_COUNT; op = op + 1)
                    arbitration[op] = 1;
                original_outputs = ic_output_count[fu];
                for (slot = 0; slot < QUEUE_DEPTH; slot = slot + 1) begin
                    if (slot < original_outputs) begin
                        uid = ic_output_memory[fu][ic_output_head[fu]];
                        ic_output_head[fu] = queue_next(ic_output_head[fu]);
                        ic_output_count[fu] = ic_output_count[fu] - 1;
                        next_op = context_operation(uid, context_pc[uid]);
                        if (arbitration[next_op] == 0) begin
                            ic_output_memory[fu][ic_output_tail[fu]] = uid;
                            ic_output_tail[fu] = queue_next(ic_output_tail[fu]);
                            ic_output_count[fu] = ic_output_count[fu] + 1;
                            failed_arbitration_count =
                                failed_arbitration_count + 1;
                            `ROBOGPU_TRACE_EVENT(EVENT_ARB_FAIL, fu, uid,
                                                 next_op);
                        end else begin
                            arbitration[next_op] = arbitration[next_op] - 1;
                            enqueue_operation(fu, next_op, uid);
                            `ROBOGPU_TRACE_EVENT(EVENT_IC_EXIT, fu, uid,
                                                 next_op);
                        end
                    end
                end

                // Interconnect outputs become visible to arbitration next cycle.
                for (lane = 0; lane < OP_COUNT; lane = lane + 1) begin
                    if (ic_execution_valid[fu][lane]) begin
                        ic_output_memory[fu][ic_output_tail[fu]] =
                            ic_execution_context[fu][lane];
                        ic_output_tail[fu] = queue_next(ic_output_tail[fu]);
                        ic_output_count[fu] = ic_output_count[fu] + 1;
                        ic_execution_valid[fu][lane] = 1'b0;
                    end
                    if (ic_input_count[fu] > 0) begin
                        uid = ic_input_memory[fu][ic_input_head[fu]];
                        ic_input_head[fu] = queue_next(ic_input_head[fu]);
                        ic_input_count[fu] = ic_input_count[fu] - 1;
                        ic_execution_context[fu][lane] = uid;
                        ic_execution_valid[fu][lane] = 1'b1;
                        next_op = context_operation(uid, context_pc[uid]);
                        `ROBOGPU_TRACE_EVENT(EVENT_IC_START, fu, uid, next_op);
                    end
                end
            end
            last_function_unit = last_function_unit == FUNCTION_UNITS - 1 ?
                                 0 : last_function_unit + 1;
            if (running_r)
                `ROBOGPU_TRACE_SNAPSHOT;

            busy = running_r;
            if (running_r)
                cycle_count = cycle_count + 1;
            if (running_r && submit_count == 0 && pending_count == 0 &&
                total_active == 0 && accepted_count != 0) begin
                done = 1'b1;
                busy = 1'b0;
                running_r = 1'b0;
            end
        end
    end
endmodule

`undef ROBOGPU_TRACE_EVENT
`undef ROBOGPU_TRACE_SNAPSHOT
