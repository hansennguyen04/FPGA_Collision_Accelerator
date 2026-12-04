set script_dir [file normalize [file dirname [info script]]]
set hw_dir [file normalize "$script_dir/.."]
set scheduler [file normalize "$hw_dir/srcs/collision_common/robogpu_rt_scheduler.sv"]

create_project robogpu_cycle_equivalence /tmp/robogpu_cycle_equivalence \
    -part xc7a100tcsg324-1 -force
add_files -norecurse $scheduler
add_files -fileset sim_1 -norecurse \
    [file normalize "$script_dir/robogpu_cycle_equivalence_tb.sv"]
set_property top robogpu_cycle_equivalence_tb [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
launch_simulation -simset sim_1 -mode behavioral
run all
close_sim
exit
