#!/bin/sh
# run-iverilog.sh - RTL simulation of the LDPC decoder with Icarus Verilog.
# Built with 12 layers (the GDS build), so it uses the 12-layer vectors .
TC=${1:-tc_05}
RTL="ldpc_decoder.v ldpc_io.v ldpc_ctrl.v bg2_rom.v regfile.v cyclic_shifter.v ldpc_pe.v"

iverilog -g2001 -I. -DLDPC_NLAYERS_MAX=12 -o sim_ldpc tb_ldpc_decoder.v $RTL || exit 1

if [ "$TC" = "all" ]; then
    for c in ../vectors/tc_*_cfg.hex; do
        vvp -n sim_ldpc +VEC=${c%_cfg.hex} | grep -E "PASS|FAIL|MISMATCH|ERROR"
    done
else
    vvp -n sim_ldpc +VEC=../vectors/$TC +VCD
    echo "Waveform: tb_ldpc_decoder.vcd   (open with: gtkwave tb_ldpc_decoder.vcd &)"
fi
