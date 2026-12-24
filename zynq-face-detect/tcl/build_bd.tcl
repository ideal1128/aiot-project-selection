# build_bd.tcl -- AX7020 PS7 + AXI DMA + cnn_accel_top -> bitstream
# Run: vivado -mode batch -source build_bd.tcl
set part xc7z020clg400-2
set here E:/ds_workplace/projects/zynq-face-detect/vivado
set root E:/ds_workplace/projects/zynq-face-detect/vivado
source [file join $here ps7_params.tcl]

create_project cnn_prj [file join $root prj] -part $part -force
# Module references (create_bd_cell -type module -reference) require automatic
# hierarchy. Update the compile order first so the top is parsed, then set it.
set_property ip_repo_paths [list [file join $here ip_repo]] [current_project]
update_ip_catalog -rebuild
add_files -fileset constrs_1 [file join $here ax7020_min.xdc]

create_bd_design cnn_sys
current_bd_design cnn_sys

# ---------------- PS7 ----------------
create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7 ps7
set valid [list_property [get_bd_cells ps7]]
set dict {}
set skipped 0
foreach {k v} $ps7_params {
    if {[lsearch -exact $valid CONFIG.$k] >= 0} {
        lappend dict CONFIG.$k $v
    } else {
        incr skipped
    }
}
puts "PS7: applying [expr {[llength $dict]/2}] params, skipped $skipped"
set_property -dict $dict [get_bd_cells ps7]

# PL-only bitstream: PS MIO/DDR come from BOOT.BIN; here only PL-facing
# FCLK/HP/GP ports matter. 50 MHz keeps the 230k-cycle CNN near 4.6 ms.
foreach kv {
    {PCW_USE_M_AXI_GP0 1}
    {PCW_USE_S_AXI_HP0 1}
    {PCW_USE_S_AXI_HP1 1}
    {PCW_EN_CLK0_PORT 1}
    {PCW_EN_RST0_PORT 1}
    {PCW_FPGA0_PERIPHERAL_FREQMHZ 50}
} {
    lassign $kv k v
    if {[catch {set_property CONFIG.$k $v [get_bd_cells ps7]} err]} {
        puts "PS7-OVERRIDE-FAIL $k=$v : $err"
    }
}

# ---------------- DMA ----------------
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma dma
set_property -dict [list \
    CONFIG.c_include_sg {0} \
    CONFIG.c_sg_include_stscntrl_strm {0} \
    CONFIG.c_include_mm2s {1} \
    CONFIG.c_include_s2mm {1} \
    CONFIG.c_m_axi_mm2s_data_width {32} \
    CONFIG.c_m_axis_mm2s_tdata_width {32} \
    CONFIG.c_m_axi_s2mm_data_width {32} \
    CONFIG.c_s_axis_s2mm_tdata_width {32} \
    CONFIG.c_addr_width {32} \
    CONFIG.c_include_mm2s_dre {0} \
    CONFIG.c_include_s2mm_dre {0} \
    CONFIG.c_sg_length_width {26} \
    CONFIG.c_mm2s_burst_size {256} \
    CONFIG.c_s2mm_burst_size {256} \
    CONFIG.c_include_mm2s_sf {0} \
    CONFIG.c_include_s2mm_sf {0} \
] [get_bd_cells dma]

# ---------------- core ----------------
create_bd_cell -type ip -vlnv user:ip:cnn_accel_top:1.0 core

# ---------------- SmartConnect ----------------
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect smc
set_property -dict [list CONFIG.NUM_SI {3} CONFIG.NUM_MI {4}] [get_bd_cells smc]

# ---------------- reset ----------------
create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset rst

# ---------------- interfaces ----------------
connect_bd_intf_net [get_bd_intf_pins ps7/M_AXI_GP0] [get_bd_intf_pins smc/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins smc/M00_AXI] [get_bd_intf_pins dma/S_AXI_LITE]
connect_bd_intf_net [get_bd_intf_pins smc/M01_AXI] [get_bd_intf_pins ps7/S_AXI_HP0]
connect_bd_intf_net [get_bd_intf_pins smc/M02_AXI] [get_bd_intf_pins ps7/S_AXI_HP1]
connect_bd_intf_net [get_bd_intf_pins smc/M03_AXI] [get_bd_intf_pins core/s_axi]

connect_bd_intf_net [get_bd_intf_pins dma/M_AXI_MM2S] [get_bd_intf_pins smc/S01_AXI]
connect_bd_intf_net [get_bd_intf_pins dma/M_AXI_S2MM] [get_bd_intf_pins smc/S02_AXI]

connect_bd_intf_net [get_bd_intf_pins dma/M_AXIS_MM2S] [get_bd_intf_pins core/s_axis]
connect_bd_intf_net [get_bd_intf_pins core/m_axis] [get_bd_intf_pins dma/S_AXIS_S2MM]

# ---------------- clocks / resets ----------------
set clk_pins {}
foreach p {ps7/FCLK_CLK0 smc/aclk dma/m_axi_mm2s_aclk dma/m_axi_s2mm_aclk \
           dma/s_axi_lite_aclk core/aclk rst/slowest_sync_clk \
           ps7/M_AXI_GP0_ACLK ps7/S_AXI_HP0_ACLK ps7/S_AXI_HP1_ACLK} {
    set o [get_bd_pins -quiet $p]
    if {[llength $o]} { lappend clk_pins $o } else { puts "NOPIN $p" }
}
connect_bd_net {*}$clk_pins

connect_bd_net [get_bd_pins ps7/FCLK_RESET0_N] [get_bd_pins rst/ext_reset_in]

set rst_pins {}
foreach p {rst/peripheral_aresetn smc/aresetn dma/axi_resetn core/aresetn} {
    set o [get_bd_pins -quiet $p]
    if {[llength $o]} { lappend rst_pins $o } else { puts "NOPIN $p" }
}
connect_bd_net {*}$rst_pins

# ---------------- external ----------------
make_bd_intf_pins_external [get_bd_intf_pins ps7/DDR]
make_bd_intf_pins_external [get_bd_intf_pins ps7/FIXED_IO]

assign_bd_address
validate_bd_design
save_bd_design
puts "=== BD VALIDATED ==="

generate_target all [get_files cnn_sys.bd]
set wf [make_wrapper -files [get_files cnn_sys.bd] -top]
add_files -norecurse $wf
set_property top [file rootname [file tail [lindex $wf 0]]] [current_fileset]
update_compile_order -fileset sources_1

launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    puts "=== IMPL FAILED ==="
    exit 1
}
open_run impl_1
report_utilization -file [file join $root util.rpt]
report_timing_summary -file [file join $root timing.rpt] -max_paths 8
write_bitstream -force [file join $root cnn_sys.bit]
puts "=== BITSTREAM OK ==="
exit 0
