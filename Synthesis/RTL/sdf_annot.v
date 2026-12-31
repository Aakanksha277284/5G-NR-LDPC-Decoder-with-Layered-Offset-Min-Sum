`timescale 1ns/1ps
module sdf_annot;
    initial $sdf_annotate("../Synthesis/ldpc_decoder_syn.sdf", tb_ldpc_decoder.dut, , "sdf_annotate.log", "MAXIMUM");
endmodule
