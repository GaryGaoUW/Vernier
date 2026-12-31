# Vernier timing constraints.
#
# Part 1 is a verbatim copy of LibreLane's base.sdc (librelane/scripts/base.sdc,
# main branch, fetched 2026-12-31), so the normal TT constraints are unchanged.
# Part 2 adds the exceptions needed by the asynchronous delay lines.

# ----------------------------------------------------------------------------
# Part 1: LibreLane base.sdc
# ----------------------------------------------------------------------------
set clock_name __VIRTUAL_CLK__
set port_args ""
if { [info exists ::env(CLOCK_PORT)] && $::env(CLOCK_PORT) ne "" } {
    set port_count [llength $::env(CLOCK_PORT)]

    if { $port_count == "0" } {
        puts "\[WARNING] No CLOCK_PORT found. A dummy clock will be used."
    } elseif { $port_count != "1" } {
        puts "\[WARNING] Multi-clock files are not currently supported by the base SDC file. Only the first clock will be constrained."
    }

    if { $port_count > "0" } {
        set ::clock_name [lindex $::env(CLOCK_PORT) 0]
    }

    set port_args [get_ports $clock_name]
    puts "\[INFO] Using clock $clock_name"

    set clk_input [get_port $clock_name]
    set clk_indx [lsearch [all_inputs] $clk_input]
    set all_inputs_wo_clk [lreplace [all_inputs] $clk_indx $clk_indx ""]
    set all_inputs_wo_clk_rst $all_inputs_wo_clk

    if { ![info exists ::env(SYNTH_CLK_DRIVING_CELL)] } {
        set ::env(SYNTH_CLK_DRIVING_CELL) $::env(SYNTH_DRIVING_CELL)
    }

    set_driving_cell \
      -lib_cell [lindex [split $::env(SYNTH_CLK_DRIVING_CELL) "/"] 0] \
      -pin [lindex [split $::env(SYNTH_CLK_DRIVING_CELL) "/"] 1] \
      $clk_input
} else {
    set all_inputs_wo_clk [all_inputs]
    set all_inputs_wo_clk_rst $all_inputs_wo_clk
}
create_clock {*}$port_args -name $clock_name -period $::env(CLOCK_PERIOD)

set input_delay_value [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100]
set output_delay_value [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100]
puts "\[INFO] Setting output delay to: $output_delay_value"
puts "\[INFO] Setting input delay to: $input_delay_value"

set_max_fanout $::env(MAX_FANOUT_CONSTRAINT) [current_design]
if { [info exists ::env(MAX_TRANSITION_CONSTRAINT)] } {
    set_max_transition $::env(MAX_TRANSITION_CONSTRAINT) [current_design]
}
if { [info exists ::env(MAX_CAPACITANCE_CONSTRAINT)] } {
    set_max_capacitance $::env(MAX_CAPACITANCE_CONSTRAINT) [current_design]
}

set clocks [get_clocks $clock_name]

set_input_delay $input_delay_value -clock $clocks $all_inputs_wo_clk_rst
set_output_delay $output_delay_value -clock $clocks [all_outputs]

set_driving_cell \
    -lib_cell [lindex [split $::env(SYNTH_DRIVING_CELL) "/"] 0] \
    -pin [lindex [split $::env(SYNTH_DRIVING_CELL) "/"] 1] \
    $all_inputs_wo_clk_rst

set cap_load [expr $::env(OUTPUT_CAP_LOAD) / 1000.0]
puts "\[INFO] Setting load to: $cap_load"
set_load $cap_load [all_outputs]

puts "\[INFO] Setting clock uncertainty to: $::env(CLOCK_UNCERTAINTY_CONSTRAINT)"
set_clock_uncertainty $::env(CLOCK_UNCERTAINTY_CONSTRAINT) $clocks

puts "\[INFO] Setting clock transition to: $::env(CLOCK_TRANSITION_CONSTRAINT)"
set_clock_transition $::env(CLOCK_TRANSITION_CONSTRAINT) $clocks

puts "\[INFO] Setting timing derate to: $::env(TIME_DERATING_CONSTRAINT)%"
set_timing_derate -early [expr 1-[expr $::env(TIME_DERATING_CONSTRAINT) / 100.0]]
set_timing_derate -late [expr 1+[expr $::env(TIME_DERATING_CONSTRAINT) / 100.0]]

if { [info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS) } {
    unset_propagated_clock [all_clocks]
} else {
    set_propagated_clock [all_clocks]
}

# ----------------------------------------------------------------------------
# Part 2: Vernier exceptions
# ----------------------------------------------------------------------------
# The delay-line cells are hand-instantiated and keep their hierarchical
# instance names through synthesis (net names do not: flattening renames the
# tap vectors), so the exceptions are anchored on cell names:
#   *tdc_b*     TDC delay-line buffers (incl. tdc_b0, the line input)
#   *fdly_b*    FDLY delay-line buffers
#   *ro_s*, *ro_nand*  ring oscillator stages
# The same names are covered by RSZ_DONT_TOUCH_RX in config.json.
proc vn_false_through {label pattern} {
    set cells [get_cells -quiet $pattern]
    set n [llength $cells]
    if { $n > 0 } {
        puts "\[INFO] Vernier: false paths through $n $label cells ($pattern)"
        set_false_path -through [get_pins -of_objects $cells]
    } else {
        puts "\[WARNING] Vernier: no $label cells match $pattern"
    }
    return $n
}

# TDC: the input is asynchronous to clk and the line deliberately spans more
# than one clock period. Stage-1 flops resolve metastability; everything after
# them is timed normally.
vn_false_through "TDC" "*tdc_b*"

# FDLY: lane pin -> delay line -> tap mux -> uo_out[6]; the delay is the purpose.
# (Tap 0 bypasses the buffers and stays a normally timed path.)
vn_false_through "FDLY" "*fdly_b*"

# Ring oscillator: free-running combinational loop.
vn_false_through "RO stage" "*ro_s*"
vn_false_through "RO NAND" "*ro_nand*"
