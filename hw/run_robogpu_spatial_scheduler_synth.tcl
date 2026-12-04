set hw_dir [file normalize [file dirname [info script]]]
set func_type 1
set max_contexts 128
set function_units 4
set queue_depth 32
if {$argc > 0} {
    set func_type [lindex $argv 0]
}
if {$argc > 1} {
    set max_contexts [lindex $argv 1]
}
if {$argc > 2} {
    set function_units [lindex $argv 2]
}
if {$argc > 3} {
    set queue_depth [lindex $argv 3]
}

create_project robogpu_spatial_scheduler_synth \
    /tmp/robogpu_spatial_scheduler_synth -part xc7a100tcsg324-1 -force
add_files -norecurse [list \
    "$hw_dir/srcs/collision_common/robogpu_op_pipeline.sv" \
    "$hw_dir/srcs/collision_common/robogpu_tta_function_unit.sv" \
    "$hw_dir/srcs/collision_common/robogpu_robocore_function_unit.sv" \
    "$hw_dir/srcs/collision_common/robogpu_spatial_scheduler.sv"]
set_property top robogpu_spatial_scheduler [current_fileset]
set_property generic \
    "FUNC_TYPE=$func_type MAX_CONTEXTS=$max_contexts FUNCTION_UNITS=$function_units QUEUE_DEPTH=$queue_depth" \
    [current_fileset]
update_compile_order -fileset sources_1

synth_design -top robogpu_spatial_scheduler -part xc7a100tcsg324-1
create_clock -name scheduler_clock -period 14.286 [get_ports clk]

set report_dir [file normalize "$hw_dir/../build/reports"]
file mkdir $report_dir
set stem "robogpu_spatial_f${func_type}_c${max_contexts}_u${function_units}_q${queue_depth}"
report_utilization -file "$report_dir/${stem}_utilization.rpt"
report_timing_summary -delay_type min_max -max_paths 10 \
    -file "$report_dir/${stem}_timing_summary.rpt"
write_checkpoint -force "$report_dir/${stem}.dcp"
puts ">> RoboGPU full spatial scheduler synthesis completed"
exit
