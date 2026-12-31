`timescale 1ns/1ps
// regfile.v - generic behavioural flop memory, one write port, one registered read port.
//  Used for the posterior memory, input buffer, CN state memory,
// edge sign memory and Q buffer.

// All words and the read register are cleared by the synchronous reset. The decoder
// does not need this functionally, but without it never-written words read as X in a
// gate-level simulation and the X can leak through the netlist logic.
module regfile #(
    parameter W  = 8,     // word width
    parameter D  = 4,     // depth
    parameter AW = 2      // address width 
) (
    input  wire          clk,
    input  wire          rst_n,      // active-low, synchronous
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [W-1:0]  wdata,
    input  wire [AW-1:0] raddr,
    output reg  [W-1:0]  rdata
);
    reg [W-1:0] mem [0:D-1];

    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            for (i = 0; i < D; i = i + 1)
                mem[i] <= {W{1'b0}};
            rdata <= {W{1'b0}};
        end else begin
            if (we)
                mem[waddr] <= wdata;
            // addresses past the last word read as 0 (instead of X)
            rdata <= (raddr < D) ? mem[raddr] : {W{1'b0}};
        end
    end
endmodule
