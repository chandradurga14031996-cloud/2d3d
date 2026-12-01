# ==============================================================================
# Vivado 2018.2 Tcl Script: Package Pure-RTL Neuromorphic IP
# ==============================================================================
set script_dir [file dirname [file normalize [info script]]]
set rtl_dir    [file normalize "$script_dir/../rtl"]
set ip_out_dir [file normalize "$script_dir/../ip_repo/neuro_3d_rtl_ip"]
set tmp_proj   [file normalize "$::env(TEMP)/neuro_ip_pkg_tmp"]

file delete -force $ip_out_dir
file mkdir $ip_out_dir

create_project -force neuro_ip_pkg $tmp_proj -part xc7z020clg400-1
add_files -norecurse [list \
    "$rtl_dir/log_lut_rom.v" \
    "$rtl_dir/neuro_axi_lite_ctrl.v" \
    "$rtl_dir/neuro_3d_core_rtl.v" \
    "$rtl_dir/neuro_3d_rtl_top.v" \
]
set_property top neuro_3d_rtl_top [current_fileset]
update_compile_order -fileset sources_1

ipx::package_project -root_dir $ip_out_dir -vendor user.org -library user -taxonomy /UserIP -import_files -force
set core [ipx::current_core]
set_property name neuro_3d_rtl_top $core
set_property display_name "Neuromorphic 2D-to-3D RTL Core (Low-Power)" $core
set_property description "Pure-RTL multiplier-free activity-gated DVS + Time-Surface + LIF SNN 2D-to-3D core" $core
set_property version 1.0 $core
set_property supported_families {zynq Production} $core

# Ensure clock & reset associations are clean
ipx::associate_bus_interfaces -busif s_axi_ctrl -clock aclk $core
ipx::associate_bus_interfaces -busif s_axis     -clock aclk $core
ipx::associate_bus_interfaces -busif m_axis     -clock aclk $core

ipx::create_xgui_files $core
ipx::update_checksums $core
ipx::save_core $core

close_project
file delete -force $tmp_proj
puts "\n(SUCCESS) Packaged RTL IP at: $ip_out_dir"
