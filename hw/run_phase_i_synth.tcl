set origin_dir [file normalize [file dirname [info script]]]
set root_dir [file normalize "$origin_dir/.."]
set src_dir [file normalize "$origin_dir/srcs"]
set common_dir [file normalize "$src_dir/collision_common"]

create_project phase_i_synth /tmp/tinyriscv_phase_i_synth \
    -part xc7a100tcsg324-1 -force

source [file normalize "$origin_dir/create_collision_fp_ips.tcl"]
create_collision_fp_ips

add_files -norecurse [glob "$common_dir/*.sv"]
add_files -norecurse [file normalize "$common_dir/sact_microcode.svh"]
set_property file_type "Verilog Header" \
    [get_files [file normalize "$common_dir/sact_microcode.svh"]]
add_files -norecurse [file normalize "$src_dir/NPU.v"]
set_property include_dirs [list $common_dir] [get_filesets sources_1]
set_property top NPU [current_fileset]
set_property generic {COLLISION_ARCH=2} [current_fileset]
update_compile_order -fileset sources_1

set ip_runs [get_runs -quiet *_synth_1]
if {[llength $ip_runs] > 0} {
    launch_runs $ip_runs -jobs 4
    foreach ip_run $ip_runs {
        wait_on_run $ip_run
    }
}
launch_runs synth_1 -jobs 4
wait_on_run synth_1
open_run synth_1
create_clock -name npu_clock -period 14.286 [get_ports clk]

set report_dir [file normalize "$root_dir/build/reports"]
file mkdir $report_dir
report_utilization -hierarchical \
    -file "$report_dir/phase_i_synth_utilization.rpt"
report_timing_summary -delay_type min_max -max_paths 10 \
    -file "$report_dir/phase_i_synth_timing_summary.rpt"
write_checkpoint -force "$report_dir/phase_i_synth.dcp"
puts ">> Phase I RoboCore synthesis completed"
puts ">> Utilization: $report_dir/phase_i_synth_utilization.rpt"
puts ">> Timing: $report_dir/phase_i_synth_timing_summary.rpt"
exit
