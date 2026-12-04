// Generated from RoboGPU/src/cuda-sim/vulkan_ray_tracing.cc.
// Regenerate with hw/tools/generate_robogpu_source_traces.py.
localparam integer SOURCE_TTA_TRACE_COUNT = 44;

function automatic [4:0] expected_source_tta_type(input integer index);
    begin
        case (index)
            0: expected_source_tta_type = 5'd1;
            1: expected_source_tta_type = 5'd13;
            2: expected_source_tta_type = 5'd1;
            3: expected_source_tta_type = 5'd1;
            4: expected_source_tta_type = 5'd1;
            5: expected_source_tta_type = 5'd9;
            6: expected_source_tta_type = 5'd1;
            7: expected_source_tta_type = 5'd6;
            8: expected_source_tta_type = 5'd9;
            9: expected_source_tta_type = 5'd9;
            10: expected_source_tta_type = 5'd1;
            11: expected_source_tta_type = 5'd6;
            12: expected_source_tta_type = 5'd9;
            13: expected_source_tta_type = 5'd1;
            14: expected_source_tta_type = 5'd6;
            15: expected_source_tta_type = 5'd9;
            16: expected_source_tta_type = 5'd1;
            17: expected_source_tta_type = 5'd6;
            18: expected_source_tta_type = 5'd9;
            19: expected_source_tta_type = 5'd9;
            20: expected_source_tta_type = 5'd1;
            21: expected_source_tta_type = 5'd6;
            22: expected_source_tta_type = 5'd9;
            23: expected_source_tta_type = 5'd9;
            24: expected_source_tta_type = 5'd1;
            25: expected_source_tta_type = 5'd6;
            26: expected_source_tta_type = 5'd8;
            27: expected_source_tta_type = 5'd6;
            28: expected_source_tta_type = 5'd8;
            29: expected_source_tta_type = 5'd6;
            30: expected_source_tta_type = 5'd8;
            31: expected_source_tta_type = 5'd6;
            32: expected_source_tta_type = 5'd8;
            33: expected_source_tta_type = 5'd6;
            34: expected_source_tta_type = 5'd8;
            35: expected_source_tta_type = 5'd6;
            36: expected_source_tta_type = 5'd8;
            37: expected_source_tta_type = 5'd6;
            38: expected_source_tta_type = 5'd8;
            39: expected_source_tta_type = 5'd6;
            40: expected_source_tta_type = 5'd8;
            41: expected_source_tta_type = 5'd6;
            42: expected_source_tta_type = 5'd8;
            43: expected_source_tta_type = 5'd6;
            default: expected_source_tta_type = 5'd0;
        endcase
    end
endfunction

function automatic [4:0] expected_source_robocore_type(
    input integer return_axis, input integer index);
    begin
        expected_source_robocore_type = 5'd0;
        case (return_axis)
            1: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            2: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            3: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            4: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            5: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            6: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            7: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            8: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            9: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            10: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd16;
                11: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            11: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd16;
                11: expected_source_robocore_type = 5'd16;
                12: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            12: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd16;
                11: expected_source_robocore_type = 5'd16;
                12: expected_source_robocore_type = 5'd16;
                13: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            13: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd16;
                11: expected_source_robocore_type = 5'd16;
                12: expected_source_robocore_type = 5'd16;
                13: expected_source_robocore_type = 5'd16;
                14: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            14: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd16;
                11: expected_source_robocore_type = 5'd16;
                12: expected_source_robocore_type = 5'd16;
                13: expected_source_robocore_type = 5'd16;
                14: expected_source_robocore_type = 5'd16;
                15: expected_source_robocore_type = 5'd14;
                default: expected_source_robocore_type = 5'd0;
            endcase
            15: case (index)
                0: expected_source_robocore_type = 5'd17;
                1: expected_source_robocore_type = 5'd15;
                2: expected_source_robocore_type = 5'd15;
                3: expected_source_robocore_type = 5'd15;
                4: expected_source_robocore_type = 5'd15;
                5: expected_source_robocore_type = 5'd15;
                6: expected_source_robocore_type = 5'd15;
                7: expected_source_robocore_type = 5'd16;
                8: expected_source_robocore_type = 5'd16;
                9: expected_source_robocore_type = 5'd16;
                10: expected_source_robocore_type = 5'd16;
                11: expected_source_robocore_type = 5'd16;
                12: expected_source_robocore_type = 5'd16;
                13: expected_source_robocore_type = 5'd16;
                14: expected_source_robocore_type = 5'd16;
                15: expected_source_robocore_type = 5'd16;
                default: expected_source_robocore_type = 5'd0;
            endcase
            default: begin end
        endcase
    end
endfunction
