# ==============================================================================
# Vivado 2018.2 Tcl Script: Implement Neuromorphic 3D Overlay for PYNQ-Z2
# Pure RTL (No HLS) | Target: xc7z020clg400-1 (tul.com.tw:pynq-z2:part0:1.0)
# ==============================================================================
set script_dir [file dirname [file normalize [info script]]]
set root_dir   [file normalize "$script_dir/.."]

# 1. Package Pure-RTL IP
source "$script_dir/package_ip.tcl"

set project_name "pynq_neuro_3d"
set project_dir  "$::env(TEMP)/vivado_neuro_3d_impl"
set part_number  "xc7z020clg400-1"
set bd_name      "neuro_3d_bd"
set ip_repo_dir  "$root_dir/ip_repo"
set deploy_dir   "$root_dir/deploy"
set report_dir   "$root_dir/reports"

file mkdir $deploy_dir
file mkdir $report_dir

puts "\n(INFO) Creating Vivado 2018.2 Implementation Project at $project_dir..."
create_project -force $project_name $project_dir -part $part_number
set_property board_part tul.com.tw:pynq-z2:part0:1.0 [current_project]

set_property ip_repo_paths [list $ip_repo_dir] [current_project]
update_ip_catalog

# 2. Create Block Design
create_bd_design $bd_name

# Zynq Processing System
create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7:5.5 ps7_0
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 -config { \
    make_external "FIXED_IO, DDR" \
    apply_board_preset "1" \
    Master "Disable" \
    Slave "Disable" \
} [get_bd_cells ps7_0]

set_property -dict [list \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_S_AXI_HP0 {1} \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
] [get_bd_cells ps7_0]

# AXI DMA (Simple Mode, 32-bit, single frame transfer up to 16MB)
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 axi_dma_0
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_sg_length_width {24} \
    CONFIG.c_m_axi_mm2s_data_width {32} \
    CONFIG.c_m_axis_mm2s_tdata_width {32} \
    CONFIG.c_mm2s_burst_size {64} \
    CONFIG.c_m_axi_s2mm_data_width {32} \
    CONFIG.c_s_axis_s2mm_tdata_width {32} \
    CONFIG.c_s2mm_burst_size {64} \
] [get_bd_cells axi_dma_0]

# Pure-RTL Neuromorphic 3D IP Core
create_bd_cell -type ip -vlnv user.org:user:neuro_3d_rtl_top:1.0 neuro_3d_ip_0

# Connect AXI4-Stream Pipeline: DMA MM2S -> Neuro RTL IP -> DMA S2MM
connect_bd_intf_net [get_bd_intf_pins axi_dma_0/M_AXIS_MM2S] [get_bd_intf_pins neuro_3d_ip_0/s_axis]
connect_bd_intf_net [get_bd_intf_pins neuro_3d_ip_0/m_axis] [get_bd_intf_pins axi_dma_0/S_AXIS_S2MM]

# Connect AXI4-Lite Control & AXI HP0 High-Performance Memory Interfaces
apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config { \
    Clk_master {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Clk_slave {Auto} \
    Clk_xbar {Auto} \
    Master {/ps7_0/M_AXI_GP0} \
    Slave {/axi_dma_0/S_AXI_LITE} \
    intc_ip {New AXI Interconnect} \
    master_apm {0} \
} [get_bd_intf_pins axi_dma_0/S_AXI_LITE]

apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config { \
    Clk_master {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Clk_slave {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Clk_xbar {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Master {/ps7_0/M_AXI_GP0} \
    Slave {/neuro_3d_ip_0/s_axi_ctrl} \
    intc_ip {/ps7_0_axi_periph} \
    master_apm {0} \
} [get_bd_intf_pins neuro_3d_ip_0/s_axi_ctrl]

apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config { \
    Clk_master {Auto} \
    Clk_slave {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Clk_xbar {Auto} \
    Master {/axi_dma_0/M_AXI_MM2S} \
    Slave {/ps7_0/S_AXI_HP0} \
    intc_ip {New AXI SmartConnect} \
    master_apm {0} \
} [get_bd_intf_pins ps7_0/S_AXI_HP0]

apply_bd_automation -rule xilinx.com:bd_rule:axi4 -config { \
    Clk_master {Auto} \
    Clk_slave {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Clk_xbar {/ps7_0/FCLK_CLK0 (100 MHz)} \
    Master {/axi_dma_0/M_AXI_S2MM} \
    Slave {/ps7_0/S_AXI_HP0} \
    intc_ip {/axi_smc} \
    master_apm {0} \
} [get_bd_intf_pins axi_dma_0/M_AXI_S2MM]

regenerate_bd_layout
validate_bd_design
save_bd_design

# 3. Generate HDL Wrapper
set bd_file [get_files "${bd_name}.bd"]
generate_target all $bd_file
set wrapper_file [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper_file
set_property top "${bd_name}_wrapper" [current_fileset]
update_compile_order -fileset sources_1

# 4. Low-Power Synthesis & Implementation -> Bitstream
set_property STEPS.SYNTH_DESIGN.ARGS.GATED_CLOCK_CONVERSION auto [get_runs synth_1]
set_property STEPS.POWER_OPT_DESIGN.IS_ENABLED true [get_runs impl_1]

puts "\n(INFO) Running Synthesis, Implementation (power_opt_design), and Bitstream..."
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1

if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    error "(ERROR) Implementation failed! Check Vivado run logs."
}

# 5. Export Reports & PYNQ Deployment Files (.bit and .hwh)
open_run impl_1
report_utilization -file "$report_dir/utilization.rpt"
report_timing_summary -file "$report_dir/timing_summary.rpt"

set bit_src "$project_dir/$project_name.runs/impl_1/${bd_name}_wrapper.bit"
set hwh_src "$project_dir/$project_name.srcs/sources_1/bd/$bd_name/hw_handoff/${bd_name}.hwh"

file copy -force $bit_src "$deploy_dir/neuro_3d.bit"
file copy -force $hwh_src "$deploy_dir/neuro_3d.hwh"

puts "\n(SUCCESS) Implementation complete!"
puts "  Bitstream : $deploy_dir/neuro_3d.bit"
puts "  HWH       : $deploy_dir/neuro_3d.hwh"
puts "  Reports   : $report_dir/"
