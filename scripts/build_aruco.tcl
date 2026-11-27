set root [file normalize [file join [file dirname [info script]] ..]]
set version v4
if {[llength $argv]} {set version [lindex $argv 0]}
if {[llength $argv]>1 || $version ni {v3 v4}} {error "Expected v3 or v4"}
set out [file join $root build aruco-${version}-release]
set report_name [expr {$version eq "v4" ? "aruco-corners-v4" : "aruco-retry-v3"}]
set reports [file join $root reports $report_name]
file mkdir $out $reports
create_project -force a7lite_aruco [file join $out project] -part xc7a35tfgg484-2
set_property XPM_LIBRARIES {XPM_FIFO} [current_project]
foreach src {ethernet/eth_crc_pkg.sv uart_rx.sv uart_tx.sv aruco/aruco_frame_rx.sv ethernet/mdio_master.sv ethernet/rgmii_100_rx.sv aruco/aruco_projective_grid.sv aruco/aruco_detector.sv aruco/aruco_pipeline.sv aruco/a7lite_aruco_top.sv} {
 add_files [file join $root rtl $src]
}
add_files -fileset constrs_1 [file join $root constraints a7lite_eth_r11.xdc]
set_property top a7lite_aruco_top [current_fileset]
if {$version eq "v4"} {set_property generic {OUTER_CORNERS=1} [current_fileset]}
foreach rom {dictionary.hex quads.hex} {add_files [file join $root aruco rtl-model $rom]}
update_compile_order -fileset sources_1
set_property STEPS.SYNTH_DESIGN.TCL.PRE [file join $root scripts copy_aruco_roms.tcl] [get_runs synth_1]
launch_runs synth_1 -jobs 4
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} { error "Synthesis failed" }
launch_runs impl_1 -to_step route_design -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { error "Implementation failed" }
open_run impl_1
report_timing_summary -report_unconstrained -file [file join $reports timing.rpt]
report_utilization -file [file join $reports utilization.rpt]
report_cdc -file [file join $reports cdc.rpt]
report_drc -file [file join $reports drc.rpt]
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
set whs [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
if {$wns < 0 || $whs < 0} { error "Timing failed WNS=$wns WHS=$whs" }
foreach v [get_drc_violations -quiet] {
 if {[get_property SEVERITY $v] in {Error {Critical Warning}}} {error "DRC failed: $v"}
}
write_bitstream -force [file join $out a7lite_aruco_top.bit]
file copy -force [file join $out a7lite_aruco_top.bit] [file join $root firmware a7lite_aruco_top.bit]
file copy -force [file join $out a7lite_aruco_top.bit] [file join $root firmware a7lite_aruco_${version}.bit]
file copy -force [file join $out project a7lite_aruco.runs impl_1 a7lite_aruco_top_bus_skew_routed.rpt] [file join $reports bus_skew.rpt]
set f [open [file join $reports build_summary.txt] w]
puts $f "ARUCO_BUILD_PASS WNS=$wns WHS=$whs (hardware test pending)"
close $f
exit
