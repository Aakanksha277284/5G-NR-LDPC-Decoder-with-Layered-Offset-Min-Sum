`timescale 1ns/1ps
// cyclic_shifter.v - Z-reconfigurable cyclic (barrel) rotator, 32 lanes of W bits.
//   dout[i] = din[(i + shift) mod Z],   Z = 32 when z32 = 1, Z = 16 when z32 = 0.

// For Z = 16 the low 16 input lanes are duplicated into the upper 16 and the
// rotation is by shift[3:0]; the low 16 output lanes are then exactly the 16-lane rotation 

// Five log stages: stage k rotates by 2^k when bit k of the shift is 1.
module cyclic_shifter #(
    parameter W = 8 //8 bits to represent posterior LLR values
) (
    input  wire [32*W-1:0] din,
    input  wire [4:0]      shift,
    input  wire            z32,
    output wire [32*W-1:0] dout
);
    wire [32*W-1:0] ext = z32 ? din : {din[16*W-1:0], din[16*W-1:0]};
    wire [4:0]      sh  = z32 ? shift : {1'b0, shift[3:0]};

    // Five log stages, synthesises to 5 x 32 x W 2:1 muxes
    reg [32*W-1:0] stg, nxt;
    reg [32*W-1:0] dout_r;
    integer k, i;
    always @(*) begin
        stg = ext;
        for (k = 0; k < 5; k = k + 1) begin
            for (i = 0; i < 32; i = i + 1)
                nxt[i*W +: W] = sh[k] ? stg[((i + (1 << k)) % 32)*W +: W] : stg[i*W +: W];
            stg = nxt;
        end
        dout_r = stg;
    end
    assign dout = dout_r;
endmodule