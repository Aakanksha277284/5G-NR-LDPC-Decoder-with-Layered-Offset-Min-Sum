`timescale 1ns/1ps
// ldpc_io.v - serial input packer and serial output for the LDPC decoder.

// Input side : accepts one 6-bit LLR per clock, packs Z of them into one word and writes it to the
//              input buffer at word address 0. After the last word, buf_full = 1 and 
//              llr_ready = 0 until the controller has copied the buffer.

// Output side: the controller captures the hard decisions of column blocks 0..9
//              then pulses out_start the 10Z bits are sent one per clock, block 0 lane 0 first.

module ldpc_io #(
    parameter NLAYERS_MAX = 12
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         cfg_z32,
    input  wire [5:0]   cfg_nlayers,
    input  wire [4:0]   cfg_max_iter,
    // configuration and serial LLR input
    input  wire [5:0]   llr_in,
    input  wire         llr_valid,
    output wire         llr_ready,
    // input buffer write port
    output wire         ib_we,
    output wire [5:0]   ib_waddr,
    output wire [191:0] ib_wdata,
    output reg          buf_full,
    input  wire         buf_release,
    // to/from the controller
    output reg          frm_z32,
    output reg  [5:0]   frm_nlayers,
    output reg  [4:0]   frm_max_iter,
    // output side
    input  wire         cap_en,
    input  wire [3:0]   cap_col,
    input  wire [31:0]  cap_hd,
    input  wire         out_z32,
    input  wire         out_start,
    output reg          out_busy,
    output reg          out_bit,
    output reg          out_valid,
    output reg          out_last
);
    `include "ldpc_params.vh"

    // input packer
    reg  [191:0] shreg;
    reg  [4:0]   lane;
    reg  [5:0]   word;

    wire accept     = llr_valid & ~buf_full;
    wire first_llr  = (lane == 5'd0) && (word == 6'd0);
    // the first LLR of a frame uses the live cfg port, later ones the latched copy
    wire cur_z32    = first_llr ? cfg_z32 : frm_z32;
    wire [5:0] cur_nl = clamp_nl(first_llr ? cfg_nlayers : frm_nlayers, NLAYERS_MAX);
    wire lane_last  = (lane == (cur_z32 ? 5'd31 : 5'd15));
    wire word_last  = (word == cur_nl + 6'd7);

    assign llr_ready = ~buf_full;

    // word being completed: shreg with the current lane replaced by llr_in
    genvar i;
    generate
        for (i = 0; i < 32; i = i + 1) begin : g_pack
            assign ib_wdata[i*6 +: 6] = (lane == i) ? llr_in : shreg[i*6 +: 6];
        end
    endgenerate
    assign ib_we    = accept & lane_last;
    assign ib_waddr = word;

    always @(posedge clk) begin
        if (!rst_n) begin
            shreg        <= 192'd0;
            lane         <= 5'd0;
            word         <= 6'd0;
            buf_full     <= 1'b0;
            frm_z32      <= 1'b1;
            frm_nlayers  <= 6'd4;
            frm_max_iter <= 5'd16;
        end else begin
            if (accept) begin
                shreg <= ib_wdata;
                if (first_llr) begin
                    frm_z32      <= cfg_z32;
                    frm_nlayers  <= cfg_nlayers;
                    frm_max_iter <= cfg_max_iter;
                end
                if (lane_last) begin
                    lane <= 5'd0;
                    if (word_last) begin
                        word     <= 6'd0;
                        buf_full <= 1'b1;
                    end else begin
                        word <= word + 6'd1;
                    end
                end else begin
                    lane <= lane + 5'd1;
                end
            end
            if (buf_release)
                buf_full <= 1'b0;
        end
    end

    // output serializer
    reg [319:0] obuf;
    reg         oz32;
    reg [3:0]   ocol;
    reg [4:0]   olane;
    wire        olast = (ocol == 4'd9) && (olane == (oz32 ? 5'd31 : 5'd15));

    integer c;
    always @(posedge clk) begin
        if (!rst_n) begin
            obuf      <= 320'd0;
            oz32      <= 1'b1;
            ocol      <= 4'd0;
            olane     <= 5'd0;
            out_busy  <= 1'b0;
            out_bit   <= 1'b0;
            out_valid <= 1'b0;
            out_last  <= 1'b0;
        end else begin
            if (cap_en) begin
                for (c = 0; c < 10; c = c + 1)
                    if (cap_col == c[3:0])
                        obuf[c*32 +: 32] <= cap_hd;
            end
            out_valid <= 1'b0;
            out_last  <= 1'b0;
            if (out_start) begin
                out_busy <= 1'b1;
                oz32     <= out_z32;
                ocol     <= 4'd0;
                olane    <= 5'd0;
            end else if (out_busy) begin
                out_valid <= 1'b1;
                out_bit   <= obuf[{ocol, 5'd0} + {4'd0, olane}];
                out_last  <= olast;
                if (olast) begin
                    out_busy <= 1'b0;
                end else if (olane == (oz32 ? 5'd31 : 5'd15)) begin
                    olane <= 5'd0;
                    ocol  <= ocol + 4'd1;
                end else begin
                    olane <= olane + 5'd1;
                end
            end
        end
    end
endmodule