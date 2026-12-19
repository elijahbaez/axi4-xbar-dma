#===============================================================================
# File: build_vivado.tcl
# Description: Headless Vivado 2026.2 batch build script for Digilent Basys 3
#              (xc7a35tcpg236-1): synthesis, implementation, timing/CDC/
#              utilization reports, and bitstream generation.
#===============================================================================
set script_dir [file dirname [file normalize [info script]]]
set repo_root  [file normalize [file join $script_dir ".."]]
set out_dir    [file join $repo_root "build" "vivado_basys3"]
file mkdir $out_dir

set part_name "xc7a35tcpg236-1"
set top_name  "basys3_hil_top"

puts "=== \[1/5\] Reading RTL sources & XDC ==="
read_verilog -sv [list \
    [file join $repo_root "rtl" "axi4_lite_xbar_2x2.sv"] \
    [file join $repo_root "rtl" "async_axis_fifo.sv"] \
    [file join $repo_root "rtl" "bram_axi_slave.sv"] \
    [file join $repo_root "rtl" "axi_sg_dma.sv"] \
    [file join $repo_root "rtl" "basys3_hil_top.sv"] \
]
read_xdc [list [file join $repo_root "constraints" "basys3_axi_hil.xdc"]]

cd $out_dir

puts "=== \[2/5\] Running Synthesis ==="
synth_design -top $top_name -part $part_name
write_checkpoint -force "post_synth.dcp"
report_utilization -file "synth_utilization.rpt"
report_cdc -details -file "synth_cdc.rpt"

puts "=== \[3/5\] Running Implementation ==="
opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force "post_route.dcp"

puts "=== \[4/5\] Generating Timing, Utilization, and CDC Reports ==="
report_timing_summary -delay_type max -max_paths 10 -file "timing_summary.rpt"
report_utilization -file "impl_utilization.rpt"
report_cdc -details -file "impl_cdc.rpt"
report_drc -file "impl_drc.rpt"

puts "=== \[5/5\] Writing Bitstream ==="
write_bitstream -force "${top_name}.bit"
puts "=== BUILD COMPLETE: [file join $out_dir "${top_name}.bit"] ==="
exit 0
