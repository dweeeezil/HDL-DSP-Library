# synth_ooc.tcl -- a library block synthesized on its own (out of context),
# for its resources and timing before a platform uses it.
#   vivado -mode batch -source scripts/synth_ooc.tcl -tclargs <top> <part> <period_ns> <file> ...
# Writes build/ooc_<top>_util.rpt and build/ooc_<top>_timing.rpt.
set top    [lindex $argv 0]
set part   [lindex $argv 1]
set period [lindex $argv 2]
set files  [lrange $argv 3 end]
file mkdir build
foreach f $files { read_verilog -sv $f }
synth_design -top $top -part $part -mode out_of_context
create_clock -name mclk -period $period [get_ports mclk]
if {[llength [get_ports -quiet aclk]]} { create_clock -name aclk -period 10.0 [get_ports aclk] }
opt_design
place_design
route_design
report_utilization -file build/ooc_${top}_util.rpt
report_timing_summary -file build/ooc_${top}_timing.rpt
puts "RESULT: [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] ns WNS"
