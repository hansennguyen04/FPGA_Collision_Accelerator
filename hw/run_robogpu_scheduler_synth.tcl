set hw_dir [file normalize [file dirname [info script]]]
set source_file [file normalize \
    "$hw_dir/srcs/collision_common/robogpu_rt_scheduler.sv"]
set max_contexts 128
set function_units 4
set func_type 1
if {$argc > 0} {
    set max_contexts [lindex $argv 0]
}
if {$argc > 1} {
    set function_units [lindex $argv 1]
}
if {$argc > 2} {
    set func_type [lindex $argv 2]
}

create_project robogpu_scheduler_synth /tmp/robogpu_scheduler_synth \
    -part xc7a100tcsg324-1 -force
add_files -norecurse $source_file
set_property top robogpu_rt_scheduler [current_fileset]
set_property generic "FUNC_TYPE=$func_type MAX_CONTEXTS=$max_contexts FUNCTION_UNITS=$function_units TRACE_ENABLE=0" \
    [current_fileset]
update_compile_order -fileset sources_1

synth_design -top robogpu_rt_scheduler -part xc7a100tcsg324-1
create_clock -name scheduler_clock -period 14.286 [get_ports clk]

set report_dir [file normalize "$hw_dir/../build/reports"]
file mkdir $report_dir
set report_stem "robogpu_scheduler_f${func_type}_c${max_contexts}_u${function_units}"
report_utilization -file \
    "$report_dir/${report_stem}_utilization.rpt"
report_timing_summary -delay_type min_max -max_paths 10 -file \
    "$report_dir/${report_stem}_timing_summary.rpt"
write_checkpoint -force "$report_dir/${report_stem}.dcp"
puts ">> RoboGPU-equivalent scheduler synthesis completed"
puts ">> Utilization: $report_dir/${report_stem}_utilization.rpt"
puts ">> Timing: $report_dir/${report_stem}_timing_summary.rpt"
exit
