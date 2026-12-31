#!/bin/sh
# run-incisive.sh - POST-SYNTHESIS gate-level simulation with Cadence Xcelium / Incisive.
# Simulates the Genus netlist (../Synthesis/ldpc_decoder_syn.v) with the same testbench
# and test vectors as the RTL simulation, so PASS here means synthesis kept the function.
#
# Run from LDPC_Decoder/Verification/:
#   ./run-incisive.sh                 tc_05, functional netlist check (default, no SDF)
#   ./run-incisive.sh tc_02           any other test case
#   ./run-incisive.sh tc_05 sdf       with the Genus SDF delays (optional, see note)
#
# Why no SDF by default here: the Genus netlist has NO clock tree yet (that is built
# in Innovus), so the "clk" net drives ~25,000 flip-flops directly. With SDF its
# estimated wire delay can give flops different clock arrival times -> hold-time
# violations in the simulator -> X everywhere -> the decoder never finishes (TIMEOUT).
# The timing-accurate simulation is the POST-LAYOUT one, after clock tree synthesis.
# Timing of the synthesised netlist is checked by Genus' timing report instead.
#
# Verilog simulation models of the standard cells (from the TSMC kit).
#     Set for the lab tcbn65gplus kit; check it exists with ls if the simulator complains.
STD_VERILOG=/vlsi/pdk/course_pdk/tsmc_gp_65_stdio/tcbn65gplus_200a/TSMCHOME/digital/Front_End/verilog/tcbn65gplus_200a/tcbn65gplus.v

DESIGN=ldpc_decoder
NETLIST=../Synthesis/${DESIGN}_syn.v
SDF=../Synthesis/${DESIGN}_syn.sdf
TC=${1:-tc_05}
MODE=${2:-nosdf}
EXTRA=$3

# xrun (Xcelium) on newer installs, irun (Incisive) on older ones
if command -v xrun >/dev/null 2>&1; then SIM=xrun; else SIM=irun; fi

TOPS="-top tb_ldpc_decoder"
TCHK=""
FILES="../Verilog/tb_ldpc_decoder.v $NETLIST"
if [ "$MODE" = "sdf" ]; then
    # small helper module that back-annotates the SDF delays onto the DUT
    cat > sdf_annot.v <<EOV
\`timescale 1ns/1ps
module sdf_annot;
    initial \$sdf_annotate("$SDF", tb_ldpc_decoder.dut, , "sdf_annotate.log", "MAXIMUM");
endmodule
EOV
    FILES="$FILES sdf_annot.v"
    TOPS="$TOPS -top sdf_annot"
else
    # functional run: ignore the cells' setup/hold checks (no real delays anyway)
    TCHK="-notimingchecks"
fi

$SIM -64bit -v200x -timescale 1ns/1ps -access +r -mess \
     $FILES -v $STD_VERILOG $TOPS $TCHK \
     +VEC=../vectors/$TC +VCD $EXTRA -l sim_${TC}_${MODE}.log

echo "Look for PASS/FAIL above (also in sim_${TC}_${MODE}.log)."
echo "Waveform: tb_ldpc_decoder.vcd   (gtkwave tb_ldpc_decoder.vcd &   or simvision)"
