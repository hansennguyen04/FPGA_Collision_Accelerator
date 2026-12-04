proc create_collision_fp_ips {} {
    foreach {module operation option} {
        collision_fp_add Add_Subtract Add
        collision_fp_sub Add_Subtract Subtract
        collision_fp_mul Multiply {}
        collision_fp_gt  Compare Greater_Than
    } {
        if {[llength [get_ips -quiet $module]] == 0} {
            create_ip -name floating_point -vendor xilinx.com -library ip \
                -version 7.1 -module_name $module
        }

        set properties [list \
            CONFIG.Operation_Type $operation \
            CONFIG.A_Precision_Type Single \
            CONFIG.Result_Precision_Type Single \
            CONFIG.Has_ARESETn true]
        if {$operation eq "Add_Subtract"} {
            lappend properties CONFIG.Add_Sub_Value $option
        }
        if {$operation eq "Compare"} {
            lappend properties CONFIG.C_Compare_Operation $option
        }
        set_property -dict $properties [get_ips $module]
        generate_target all [get_ips $module]
    }
}
