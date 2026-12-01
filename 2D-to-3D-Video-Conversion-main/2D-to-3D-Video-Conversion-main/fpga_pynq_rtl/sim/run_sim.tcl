# ==============================================================================
# Vivado 2018.2 xsim Simulation & SAIF Power Capture Script
# ==============================================================================
create_project -force sim_proj ./sim_proj -part xc7z020clg400-1
add_files -norecurse [list \
    ../rtl/log_lut_rom.v \
    ../rtl/neuro_axi_lite_ctrl.v \
    ../rtl/neuro_3d_core_rtl.v \
    ../rtl/neuro_3d_rtl_top.v \
]
add_files -fileset sim_1 -norecurse ../sim/tb_neuro_3d_rtl.v
set_property top tb_neuro_3d_rtl [get_filesets sim_1]
update_compile_order -fileset sim_1

launch_simulation -mode behavioral
run all
close_sim
exit
