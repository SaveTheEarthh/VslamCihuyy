# Vivado out-of-context synthesis (and optional P&R) for Kria K26.
#   vivado -mode batch -source scripts/synth_k26_ooc.tcl                 ;# vslam_pl_top synth
#   vivado -mode batch -source scripts/synth_k26_ooc.tcl -tclargs impl   ;# + opt/place/route
#   Optional -tclargs overrides: top:<module> outdir:<rel_or_abs_dir> impl (avoid '=' on Windows vivado.bat)
# Reads scripts/rtl.f directly (single source of compile order). Reports go to build/vivado_ooc/.
# Provisional clock: constraints/vslam_pl_top_ooc.xdc (200 MHz, board clock undecided).

set part   xck26-sfvc784-2LV-c
set top    vslam_pl_top
set do_impl 0

set root   [file normalize [file join [file dirname [info script]] ..]]
set outdir [file join $root build vivado_ooc]

for {set idx 0} {$idx < [llength $argv]} {incr idx} {
    set a [lindex $argv $idx]
    if {$a eq "impl"} {
        set do_impl 1
    } elseif {$a eq "top" && $idx + 1 < [llength $argv]} {
        incr idx
        set top [lindex $argv $idx]
    } elseif {[string match "top:*" $a] || [string match "top=*" $a]} {
        set top [string range $a 4 end]
    } elseif {$a eq "outdir" && $idx + 1 < [llength $argv]} {
        incr idx
        set d [lindex $argv $idx]
        set outdir [expr {[file pathtype $d] eq "absolute" ? $d : [file join $root $d]}]
    } elseif {[string match "outdir:*" $a] || [string match "outdir=*" $a]} {
        set d [string range $a 7 end]
        set outdir [expr {[file pathtype $d] eq "absolute" ? $d : [file join $root $d]}]
    }
}
file mkdir $outdir

# Run from hw/rbrief/sim with ../../../ relative paths so Vivado sees NO spaces in file/incdir paths,
# and rbrief.sv's $readmemh("vectors/pattern_rom.hex") resolves in CWD.
set sim_dir [file join $root hw rbrief sim]
set rel_pre "../../.."
set outdir_rel "$rel_pre/[file tail $outdir]"
if {[string match "$root/*" $outdir]} {
    set suffix [string range $outdir [expr {[string length $root] + 1}] end]
    set outdir_rel "$rel_pre/$suffix"
} else {
    set outdir_rel $outdir
}

# ---- parse scripts/rtl.f: "+incdir+<dir>" lines and one source file per line ----
set inc_dirs {}
set srcs     {}
set fh [open [file join $root scripts rtl.f] r]
while {[gets $fh line] >= 0} {
    set line [string trim $line]
    if {$line eq "" || [string match "#*" $line] || [string match "//*" $line]} { continue }
    if {[string match "+incdir+*" $line]} {
        lappend inc_dirs "$rel_pre/[string range $line 8 end]"
    } else {
        lappend srcs "$rel_pre/$line"
    }
}
close $fh

cd $sim_dir
foreach f $srcs { read_verilog -sv $f }
set_property include_dirs $inc_dirs [current_fileset]
if {$top eq "vslam_pl_top"} {
    read_xdc -mode out_of_context "$rel_pre/constraints/vslam_pl_top_ooc.xdc"
}

synth_design -top $top -part $part -mode out_of_context -include_dirs $inc_dirs
write_checkpoint -force "$outdir_rel/post_synth.dcp"
report_utilization              -file "$outdir_rel/util_summary.rpt"
report_utilization -hierarchical -file "$outdir_rel/util_hier.rpt"
report_ram_utilization          -file "$outdir_rel/ram_util.rpt"
if {$top eq "vslam_pl_top"} {
    report_timing_summary -delay_type max -max_paths 20 -file "$outdir_rel/timing_summary.rpt"
}

if {$do_impl} {
    opt_design
    place_design
    route_design
    write_checkpoint -force "$outdir_rel/post_route.dcp"
    report_utilization -file "$outdir_rel/util_summary_impl.rpt"
    report_timing_summary -delay_type max -max_paths 20 -file "$outdir_rel/timing_summary_impl.rpt"
}

puts "VIVADO_OOC: done ($part, top=$top, impl=$do_impl). Reports: $outdir"
puts "CHECK: util_hier.rpt -> rbrief Stage-1 LUTs; ram_util.rpt -> orb_record_writer rec_mem (REC_AW=13) mapped to BRAM/URAM, not LUTRAM/FFs."
puts "CHECK: timing_summary.rpt -> WNS/TNS vs the provisional aclk constraint (synthesis-only timing is optimistic)."
