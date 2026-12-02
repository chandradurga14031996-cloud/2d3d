# ==============================================================================
# Vivado 2018.2 Tcl Script: Post-Implementation SAIF Power Benchmark
# Compares Dense Synchronous Mode (power_gate_en=0) vs.
# Neuromorphic Event-Gated Mode (power_gate_en=1) on neuro_3d_rtl_top IP.
# ==============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]
set rtl_dir    "$root_dir/rtl"
set sim_dir    "$root_dir/sim"
set report_dir "$root_dir/reports"
set work_dir   [file normalize "$::env(TEMP)/vivado_neuro_saif"]

file delete -force $work_dir
file mkdir $work_dir
file mkdir $report_dir

# 1. Implement neuro_3d_rtl_top standalone (out-of-context clock @ 100 MHz)
create_project -force neuro_saif_proj $work_dir -part xc7z020clg400-1
add_files -norecurse [list \
    "$rtl_dir/log_lut_rom.v" \
    "$rtl_dir/neuro_axi_lite_ctrl.v" \
    "$rtl_dir/neuro_3d_core_rtl.v" \
    "$rtl_dir/neuro_3d_rtl_top.v" \
]
set_property top neuro_3d_rtl_top [current_fileset]
update_compile_order -fileset sources_1

# Create 100 MHz clock constraint XDC
set xdc_file "$work_dir/clocks.xdc"
set fp [open $xdc_file w]
puts $fp "create_clock -period 10.000 -name aclk \[get_ports aclk\]"
close $fp
add_files -fileset constrs_1 -norecurse $xdc_file

synth_design -top neuro_3d_rtl_top -part xc7z020clg400-1 -mode out_of_context -gated_clock_conversion auto
opt_design
power_opt_design
place_design
route_design

# Export routed functional netlist for exact-node SAIF matching
set netlist_v "$work_dir/neuro_3d_rtl_top_funcsim.v"
write_verilog -mode funcsim -force $netlist_v
report_utilization -file "$report_dir/ip_core_utilization.rpt"

# 2. Run xsim on routed netlist + glbl for Sparse & Dense SAIF capture
set glbl_v "C:/Xilinx/Vivado/2018.2/data/verilog/src/glbl.v"
set sim_work "$work_dir/xsim_saif"
file mkdir $sim_work
cd $sim_work

exec cmd /c "C:/Xilinx/Vivado/2018.2/bin/xvlog.bat $netlist_v $glbl_v $sim_dir/tb_neuro_3d_saif.v"
exec cmd /c "C:/Xilinx/Vivado/2018.2/bin/xelab.bat -L unisims_ver -L unimacro_ver -L secureip -debug typical tb_neuro_3d_saif glbl -s saif_snap"

# Sparse SAIF run
set fp_s [open "$sim_work/run_sparse.tcl" w]
puts $fp_s "open_saif $work_dir/sparse.saif"
puts $fp_s "log_saif \[get_objects -r /tb_neuro_3d_saif/dut/*\]"
puts $fp_s "run all"
puts $fp_s "close_saif"
puts $fp_s "exit"
close $fp_s
exec cmd /c "C:/Xilinx/Vivado/2018.2/bin/xsim.bat saif_snap -tclbatch $sim_work/run_sparse.tcl"

# Dense SAIF run
set fp_d [open "$sim_work/run_dense.tcl" w]
puts $fp_d "open_saif $work_dir/dense.saif"
puts $fp_d "log_saif \[get_objects -r /tb_neuro_3d_saif/dut/*\]"
puts $fp_d "run all"
puts $fp_d "close_saif"
puts $fp_d "exit"
close $fp_d
exec cmd /c "C:/Xilinx/Vivado/2018.2/bin/xsim.bat saif_snap -testplusarg DENSE -tclbatch $sim_work/run_dense.tcl"

# 3. Evaluate Power in Vivado with both SAIF files
read_saif -strip_path tb_neuro_3d_saif/dut -file "$work_dir/sparse.saif"
report_power -file "$report_dir/power_sparse_saif.rpt"

reset_switching_activity -all
read_saif -strip_path tb_neuro_3d_saif/dut -file "$work_dir/dense.saif"
report_power -file "$report_dir/power_dense_saif.rpt"

puts "\n(SUCCESS) SAIF power reports generated in $report_dir"
close_project
exit
