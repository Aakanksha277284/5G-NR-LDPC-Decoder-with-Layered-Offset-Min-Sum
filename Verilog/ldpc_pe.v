`timescale 1ns/1ps
// ldpc_pe.v - one lane of the decoder: one check-node row of the current layer.
// State packing (17 bits): [16:11] min1, [10:5] min2, [4:1] idx, [0] S.
module ldpc_pe (
    input  wire        clk,
    input  wire        rst_n,
    // phase 1
    input  wire        p1_valid,     // an edge is present this cycle
    input  wire        p1_init,      // first edge of the layer
    input  wire [3:0]  p1_pos,       // edge position in the row
    input  wire        iter_first,   // iteration 1: R_old = 0
    input  wire [7:0]  l_in,         // shifted posterior L
    input  wire [16:0] old_state,    // compressed state of this row, previous iteration
    input  wire        old_esign,    // sgn(Q) of this edge, previous iteration
    output wire [7:0]  q_out,
    output wire        q_sign,
    output wire        hd_old,       // hard decision of l_in
    output wire [16:0] new_state,    // after offset, valid after the last edge
    // phase 2
    input  wire [3:0]  p2_pos,
    input  wire [7:0]  q_in,         // Q of this edge from the Q buffer
    output wire [7:0]  l_out,
    output wire        hd_new
);
    `include "ldpc_params.vh"

    //  phase 1: rebuild R_old, Q = L - R_old 
    wire [5:0] o_m1  = old_state[16:11];
    wire [5:0] o_m2  = old_state[10:5];
    wire [3:0] o_idx = old_state[4:1];
    wire       o_s   = old_state[0];

    wire [5:0] rold_mag = iter_first ? 6'd0 : ((p1_pos == o_idx) ? o_m2 : o_m1);
    wire       rold_neg = ~iter_first & (o_s ^ old_esign);
    wire [9:0] rold_ext = rold_neg ? (10'd0 - {4'd0, rold_mag}) : {4'd0, rold_mag};
    wire [9:0] l_ext    = {{2{l_in[7]}}, l_in};
    wire [9:0] q_raw    = l_ext - rold_ext;

    assign q_out  = sat8(q_raw);
    assign q_sign = q_out[7];
    assign hd_old = l_in[7];

    wire [7:0] q_abs = q_out[7] ? (8'd0 - q_out) : q_out;      // 0 .. 127
    wire [5:0] q_mag = (q_abs > 8'd63) ? 6'd63 : q_abs[5:0];

    // serial min-finder 
    reg [5:0] min1, min2;
    reg [3:0] idx;
    reg       s;

    always @(posedge clk) begin
        if (!rst_n) begin
            min1 <= 6'd63;
            min2 <= 6'd63;
            idx  <= 4'd0;
            s    <= 1'b0;
        end else if (p1_valid) begin
            if (p1_init) begin
                min1 <= q_mag;
                min2 <= 6'd63;
                idx  <= p1_pos;
                s    <= q_sign;
            end else begin
                if (q_mag < min1) begin
                    min2 <= min1;
                    min1 <= q_mag;
                    idx  <= p1_pos;
                end else if (q_mag < min2) begin
                    min2 <= q_mag;
                end
                s <= s ^ q_sign;
            end
        end
    end

    //  offset
    wire [5:0] m1 = (min1 > BETA) ? (min1 - BETA) : 6'd0;
    wire [5:0] m2 = (min2 > BETA) ? (min2 - BETA) : 6'd0;
    assign new_state = {m1, m2, idx, s};

    // phase 2: L = Q + R_new 
    wire [5:0] rnew_mag = (p2_pos == idx) ? m2 : m1;
    wire       rnew_neg = s ^ q_in[7];
    wire [9:0] rnew_ext = rnew_neg ? (10'd0 - {4'd0, rnew_mag}) : {4'd0, rnew_mag};
    wire [9:0] qin_ext  = {{2{q_in[7]}}, q_in};

    assign l_out  = sat8(qin_ext + rnew_ext);
    assign hd_new = l_out[7];
endmodule