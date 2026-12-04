set hw_dir [file normalize [file dirname [info script]]]
set max_contexts 8
set queue_depth 8
if {$argc > 0} {
    set max_contexts [lindex $argv 0]
}
if {$argc > 1} {
    set queue_depth [lindex $argv 1]
}

create_project robogpu_spatial_synth /tmp/robogpu_spatial_synth \
    -part xc7a100tcsg324-1 -force
add_files -norecurse [list \
    "$hw_dir/srcs/collision_common/robogpu_op_pipeline.sv" \
    "$hw_dir/srcs/collision_common/robogpu_tta_function_unit.sv"]
set_property top robogpu_tta_function_unit [current_fileset]
set_property generic \
    "MAX_CONTEXTS=$max_contexts QUEUE_DEPTH=$queue_depth" [current_fileset]
update_compile_order -fileset sources_1

synth_design -top robogpu_tta_function_unit -part xc7a100tcsg324-1
create_clock -name scheduler_clock -period 14.286 [get_ports clk]

set report_dir [file normalize "$hw_dir/../build/reports"]
file mkdir $report_dir
set stem "robogpu_tta_spatial_c${max_contexts}_q${queue_depth}"
report_utilization -file "$report_dir/${stem}_utilization.rpt"
report_timing_summary -delay_type min_max -max_paths 10 \
    -file "$report_dir/${stem}_timing_summary.rpt"
write_checkpoint -force "$report_dir/${stem}.dcp"
puts ">> RoboGPU TTA spatial synthesis completed"
exit
