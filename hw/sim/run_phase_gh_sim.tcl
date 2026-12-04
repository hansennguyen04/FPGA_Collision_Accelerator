set script_dir [file normalize [file dirname [info script]]]
set hw_dir [file normalize "$script_dir/.."]
set src_dir [file normalize "$hw_dir/srcs"]
set common_dir [file normalize "$src_dir/collision_common"]

create_project phase_gh_sim /tmp/tinyriscv_phase_gh_sim \
    -part xc7a100tcsg324-1 -force

source [file normalize "$hw_dir/create_collision_fp_ips.tcl"]
create_collision_fp_ips

add_files -norecurse [glob "$common_dir/*.sv"]
add_files -norecurse [file normalize "$common_dir/sact_microcode.svh"]
set_property file_type "Verilog Header" \
    [get_files [file normalize "$common_dir/sact_microcode.svh"]]
add_files -norecurse [file normalize "$src_dir/NPU.v"]
add_files -fileset sim_1 -norecurse \
    [file normalize "$script_dir/phase_f_vectors.svh"]
set_property file_type "Verilog Header" \
    [get_files [file normalize "$script_dir/phase_f_vectors.svh"]]
add_files -fileset sim_1 -norecurse \
    [file normalize "$script_dir/collision_phase_gh_tb.sv"]

set_property include_dirs [list $common_dir $script_dir] [get_filesets sources_1]
set_property include_dirs [list $common_dir $script_dir] [get_filesets sim_1]
set_property top collision_phase_i_tb [get_filesets sim_1]
set_property generic {COLLISION_ARCH=1} [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
launch_simulation -simset sim_1 -mode behavioral
run all
close_sim
exit
