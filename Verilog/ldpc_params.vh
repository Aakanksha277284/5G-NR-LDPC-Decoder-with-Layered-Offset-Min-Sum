// ldpc_params.vh contains shared constants and functions for the BG2 LDPC decoder.

// NLAYERS_MAX (number of BG2 layers built into the hardware) is a module
// parameter of ldpc_decoder. Its default comes from the macro below:
//   GDS build      : default 12
//   for full simulation: iverilog -DLDPC_NLAYERS_MAX=42 

`ifndef LDPC_NLAYERS_MAX
`define LDPC_NLAYERS_MAX 12
`endif

localparam ZMAX     = 32;   // lanes (parallelly maximum of 32 lanes run)
localparam IW       = 6;    // input LLR width
localparam LW       = 8;    // posterior LLR  width
localparam MW       = 6;    // CN message magnitude width (7-bit signed R)
localparam IDXW     = 4;    // edge index inside a row (max row degree 10)
localparam SW       = 17;   // compressed CN state per row: min1, min2, idx, S
localparam DMAX     = 10;   // max BG2 row degree
localparam KB       = 10;   // information column blocks
localparam ITER_CAP = 16;   // max iterations
localparam BETA     = 1;    // offset 

// Number of BG2 edges in the first n rows
function [7:0] bg2_nedge;
    input [5:0] n;
    begin
        case (n)
            6'd1 : bg2_nedge = 8'd8;   6'd2 : bg2_nedge = 8'd18;  6'd3 : bg2_nedge = 8'd26;
            6'd4 : bg2_nedge = 8'd36;  6'd5 : bg2_nedge = 8'd40;  6'd6 : bg2_nedge = 8'd46;
            6'd7 : bg2_nedge = 8'd52;  6'd8 : bg2_nedge = 8'd58;  6'd9 : bg2_nedge = 8'd62;
            6'd10: bg2_nedge = 8'd67;  6'd11: bg2_nedge = 8'd72;  6'd12: bg2_nedge = 8'd77;
            6'd13: bg2_nedge = 8'd81;  6'd14: bg2_nedge = 8'd86;  6'd15: bg2_nedge = 8'd91;
            6'd16: bg2_nedge = 8'd95;  6'd17: bg2_nedge = 8'd100; 6'd18: bg2_nedge = 8'd105;
            6'd19: bg2_nedge = 8'd109; 6'd20: bg2_nedge = 8'd113; 6'd21: bg2_nedge = 8'd117;
            6'd22: bg2_nedge = 8'd121; 6'd23: bg2_nedge = 8'd124; 6'd24: bg2_nedge = 8'd128;
            6'd25: bg2_nedge = 8'd132; 6'd26: bg2_nedge = 8'd135; 6'd27: bg2_nedge = 8'd140;
            6'd28: bg2_nedge = 8'd143; 6'd29: bg2_nedge = 8'd147; 6'd30: bg2_nedge = 8'd150;
            6'd31: bg2_nedge = 8'd155; 6'd32: bg2_nedge = 8'd158; 6'd33: bg2_nedge = 8'd162;
            6'd34: bg2_nedge = 8'd166; 6'd35: bg2_nedge = 8'd170; 6'd36: bg2_nedge = 8'd174;
            6'd37: bg2_nedge = 8'd178; 6'd38: bg2_nedge = 8'd181; 6'd39: bg2_nedge = 8'd185;
            6'd40: bg2_nedge = 8'd189; 6'd41: bg2_nedge = 8'd193; 6'd42: bg2_nedge = 8'd197;
            default: bg2_nedge = 8'd197;
        endcase
    end
endfunction

// Clamp the runtime layer count to 4 nmax.
function [5:0] clamp_nl;
    input [5:0] nl;
    input [5:0] nmax;
    begin
        if (nl < 6'd4)       clamp_nl = 6'd4;
        else if (nl > nmax)  clamp_nl = nmax;
        else                 clamp_nl = nl;
    end
endfunction

// Iteration limit: 0 or more than 16 means 16.
function [4:0] clamp_it;
    input [4:0] m;
    begin
        if (m == 5'd0 || m > ITER_CAP) clamp_it = ITER_CAP;
        else                           clamp_it = m;
    end
endfunction

// Symmetric saturation of a 10-bit two's complement value to 8 bits [-127, 127].
function [7:0] sat8;
    input [9:0] x;
    begin
        if (!x[9] && (x[8] || x[7]))
            sat8 = 8'h7F;                                   // > 127
        else if (x[9] && ((x[8:7] != 2'b11) || (x[6:0] == 7'd0)))
            sat8 = 8'h81;                                   // <= -128
        else
            sat8 = x[7:0];
    end
endfunction