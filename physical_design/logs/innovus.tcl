#==============================================================================
# innovus.tcl - Cadence Innovus place & route of the BG2 LDPC decoder to GDSII.
# Written for the legacy (default) Innovus command set, i.e. NOT "innovus -stylus".
#
# Run from LDPC_Decoder/PhysicalDesign/, AFTER synthesis:
#     ./run_innovus.sh      (same as: innovus -files innovus.tcl -log logs/innovus)
#
# Input : ../Synthesis/ldpc_decoder_syn.v, mmmc.tcl, ../constraints.sdc, ../pdk_paths.tcl
# Output: out_pnr/ldpc_decoder.gds       final layout
#         out_pnr/ldpc_decoder_pnr.v     routed netlist (post-layout simulation)
#         out_pnr/ldpc_decoder_lvs.v     netlist with power pins (for LVS)
#         out_pnr/ldpc_decoder_pnr.sdf   post-layout delays
#         out_pnr/ldpc_decoder.spef      extracted parasitics
#         rpt_pnr/*                      timing / DRC / connectivity / power / area
# A checkpoint is saved after each stage (out_pnr/*.enc) so you can reload with
#     restoreDesign out_pnr/03_cts.enc.dat ldpc_decoder
#==============================================================================

source ../pdk_paths.tcl

set DESIGN       ldpc_decoder

# ---- floorplan knobs (safe to tune) ------------------------------------------
set CORE_UTIL    0.60    ;# standard-cell density. Lower (0.5) if routing congests.
set ASPECT       1.0     ;# height / width
set CORE_MARGIN  15      ;# um from core to die edge, room for the power ring
set RING_WIDTH   3.0
set RING_SPACE   1.5
set RING_OFFSET  1.5
set STRIPE_WIDTH 2.0
set STRIPE_SPACE 1.5
set STRIPE_PITCH 60      ;# um between VDD/VSS stripe pairs
set PIN_LAYER    M4

file mkdir out_pnr rpt_pnr logs

#------------------------------------------------------------------------------
# 1. Import the design
#------------------------------------------------------------------------------
setDesignMode -process 65

set init_verilog      ../Synthesis/${DESIGN}_syn.v
set init_top_cell     $DESIGN
set init_lef_file     $LEF_LIST
set init_mmmc_file    mmmc.tcl
set init_pwr_net      $PWR_NET
set init_gnd_net      $GND_NET
init_design

setDesignMode -topRoutingLayer $TOP_ROUTE_LAYER
setAnalysisMode -analysisType onChipVariation -cppr both
setDelayCalMode -SIAware false   ;# turn on (true) later if your lab licence allows SI

# Connect every cell's power pins to the global nets
globalNetConnect $PWR_NET -type pgpin  -pin $PWR_NET -inst * -override
globalNetConnect $GND_NET -type pgpin  -pin $GND_NET -inst * -override
globalNetConnect $PWR_NET -type tiehi  -inst *
globalNetConnect $GND_NET -type tielo  -inst *

#------------------------------------------------------------------------------
# 2. Floorplan
#------------------------------------------------------------------------------
# -r aspect util left bottom right top  (core size is derived from cell area)
floorPlan -site $SITE_NAME -r $ASPECT $CORE_UTIL \
          $CORE_MARGIN $CORE_MARGIN $CORE_MARGIN $CORE_MARGIN

# I/O pins: inputs on the left edge, outputs on the right edge
set IN_PINS  [dbGet [dbGet -p top.terms.isInput  1].name]
set OUT_PINS [dbGet [dbGet -p top.terms.isOutput 1].name]
setPinAssignMode -pinEditInBatch true
editPin -pin $IN_PINS  -side Left  -layer $PIN_LAYER -spreadType center -spacing 4 -unit MICRON -fixOverlap 1
editPin -pin $OUT_PINS -side Right -layer $PIN_LAYER -spreadType center -spacing 4 -unit MICRON -fixOverlap 1
setPinAssignMode -pinEditInBatch false

# If your kit needs well-tap cells (check with the TA), uncomment:
# addWellTap -cell TAPCELLBWP -cellInterval 30 -prefix WELLTAP

#------------------------------------------------------------------------------
# 3. Power plan: core ring, vertical stripes, follow-pin rails on M1
#------------------------------------------------------------------------------
addRing -nets [list $PWR_NET $GND_NET] -type core_rings -follow core \
        -layer [list top $RING_LAYER_H bottom $RING_LAYER_H left $RING_LAYER_V right $RING_LAYER_V] \
        -width $RING_WIDTH -spacing $RING_SPACE -offset $RING_OFFSET

addStripe -nets [list $PWR_NET $GND_NET] -layer $STRIPE_LAYER -direction vertical \
          -width $STRIPE_WIDTH -spacing $STRIPE_SPACE \
          -set_to_set_distance $STRIPE_PITCH -start_from left -start_offset 20

sroute -connect { corePin } -nets [list $PWR_NET $GND_NET] \
       -corePinTarget { ring stripe } -allowJogging 1 -allowLayerChange 1

catch {verify_PG_short -no_routing_blkg}
saveDesign out_pnr/01_floorplan.enc

#------------------------------------------------------------------------------
# 4. Placement + pre-CTS optimisation
#------------------------------------------------------------------------------
# Classic placement (placeDesign + optDesign) instead of place_opt_design: place_opt_design
# builds a PODv2 database that makes the CTS step fail in Innovus 23.
setPlaceMode -place_global_place_io_pins false -place_global_timing_effort high
placeDesign
catch {optDesign -preCTS -outDir rpt_pnr/timing_preCTS_opt -prefix preCTS_opt}
set TIE_OK {}
foreach c $TIE_CELLS { if {[llength [dbGet -p head.libCells.name $c]] > 0} { lappend TIE_OK $c } }
if {[llength $TIE_OK] > 0} { if {[catch {addTieHiLo -cell $TIE_OK -prefix LTIE} msg]} { puts "WARN: addTieHiLo skipped: $msg" } } else { puts "WARN: no tie cells in library, skipping addTieHiLo" }
checkPlace rpt_pnr/check_place.rpt

timeDesign -preCTS -outDir rpt_pnr/timing_preCTS -prefix preCTS
saveDesign out_pnr/02_place.enc

#------------------------------------------------------------------------------
# 5. Clock tree synthesis (CCOpt)
#------------------------------------------------------------------------------
set_ccopt_property buffer_cells   $CTS_BUFS
set_ccopt_property inverter_cells $CTS_INVS
set_ccopt_property target_max_trans 0.15
set_ccopt_property target_skew      0.10
create_ccopt_clock_tree_spec -file out_pnr/ccopt.spec
source out_pnr/ccopt.spec
# CCOpt clock tree. If it fails, the flow still continues to routing and GDS.
if {[catch {ccopt_design} msg]} {
    puts "WARN: ccopt_design failed ($msg). Falling back to a basic clock tree."
    catch {clock_opt_design}
}

# Real clock tree exists now: use propagated clocks and a smaller margin
set_interactive_constraint_modes [all_constraint_modes -active]
set_propagated_clock [all_clocks]
set_clock_uncertainty -setup 0.10 [get_clocks clk]
set_clock_uncertainty -hold  0.03 [get_clocks clk]
set_interactive_constraint_modes {}

catch {report_ccopt_clock_trees -file rpt_pnr/cts_trees.rpt}
catch {report_ccopt_skew_groups -file rpt_pnr/cts_skew.rpt}

catch {optDesign -postCTS       -outDir rpt_pnr/timing_postCTS      -prefix postCTS}
catch {optDesign -postCTS -hold -outDir rpt_pnr/timing_postCTS_hold -prefix postCTS_hold}
saveDesign out_pnr/03_cts.enc

#------------------------------------------------------------------------------
# 6. Routing + post-route optimisation
#------------------------------------------------------------------------------
setNanoRouteMode -routeWithTimingDriven true \
                 -routeWithSiDriven     false \
                 -drouteFixAntenna      true \
                 -routeInsertAntennaDiode false
routeDesign -globalDetail

setExtractRCMode -engine postRoute
catch {optDesign -postRoute -setup -hold -outDir rpt_pnr/timing_postRoute_opt -prefix postRoute_opt}
saveDesign out_pnr/04_route.enc

#------------------------------------------------------------------------------
# 7. Fill empty rows (decap first, then plain filler) and fix any leftovers
#------------------------------------------------------------------------------
addFiller -cell $DECAP_CELLS  -prefix DECAP
addFiller -cell $FILLER_CELLS -prefix FILLER
ecoRoute

#------------------------------------------------------------------------------
# 8. Verification
#------------------------------------------------------------------------------
verify_drc            -report rpt_pnr/drc.rpt -limit 10000
verifyConnectivity    -type all -report rpt_pnr/connectivity.rpt -error 10000
verifyProcessAntenna  -report rpt_pnr/antenna.rpt
catch {verify_PG_short       -no_routing_blkg}
checkDesign -all      -outDir rpt_pnr/check_design

#------------------------------------------------------------------------------
# 9. Final reports (post-route, signoff-style)
#------------------------------------------------------------------------------
timeDesign -postRoute        -outDir rpt_pnr/timing_final      -prefix final
timeDesign -postRoute -hold  -outDir rpt_pnr/timing_final_hold -prefix final_hold
report_timing -max_paths 20                  > rpt_pnr/timing_paths_setup.rpt
report_timing -max_paths 20 -early           > rpt_pnr/timing_paths_hold.rpt
report_constraint -all_violators             > rpt_pnr/violators.rpt

# Power with a default 20 % toggle rate. For a better number, read a VCD from
# a gate-level simulation instead: read_activity_file -format VCD <file>.vcd
set_default_switching_activity -input_activity 0.2 -seq_activity 0.1
set_power_analysis_mode -analysis_view view_setup
report_power -outfile rpt_pnr/power.rpt

reportGateCount -level 5 -limit 100 -outfile rpt_pnr/gate_count.rpt
summaryReport -noHtml -outfile rpt_pnr/summary.rpt
report_area                                   > rpt_pnr/area.rpt

#------------------------------------------------------------------------------
# 10. Outputs
#------------------------------------------------------------------------------
saveNetlist out_pnr/${DESIGN}_pnr.v
saveNetlist -includePowerGround -excludeLeafCell out_pnr/${DESIGN}_lvs.v
write_sdf -view view_setup out_pnr/${DESIGN}_pnr.sdf
rcOut -spef out_pnr/${DESIGN}.spef -rc_corner rc_wc

set STREAM_OPTS [list -libName DesignLib -structureName $DESIGN -mode ALL]
if {[file exists $GDS_CELLS]} { lappend STREAM_OPTS -merge [list $GDS_CELLS] }
if {$GDS_MAP ne "" && [file exists $GDS_MAP]} { lappend STREAM_OPTS -mapFile $GDS_MAP }
eval streamOut out_pnr/${DESIGN}.gds $STREAM_OPTS

saveDesign out_pnr/05_final.enc

puts "========================================================"
puts " Innovus finished. GDS: out_pnr/${DESIGN}.gds"
puts " Check rpt_pnr/drc.rpt, connectivity.rpt, antenna.rpt (0 violations)"
puts " and rpt_pnr/timing_final*/ (WNS >= 0 for setup and hold)."
puts "========================================================"
# Leave the GUI open to look at the layout; type "exit" when done.
