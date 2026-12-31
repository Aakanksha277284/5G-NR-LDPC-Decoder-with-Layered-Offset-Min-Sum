`timescale 1ns/1ps
// ldpc_ctrl.v - main FSM, address generation, pipeline control and early termination.

//
// States: IDLE -> XFER -> { P1 -> P1_DRAIN -> P2 -> P2_DRAIN } per layer -> ITER_END
//         -> (next iteration: P1) or CAP_WAIT -> CAPTURE -> DONE -> IDLE
//
// Phase 1 pipeline (one edge per clock):
//   issue : edge_addr -> bg2_rom; post_mem / edge_sign_mem read addresses
//   s1    : memory data valid; forward shift (in ldpc_decoder) -> stage-2 registers
//   s2    : PEs compute Q, update min-finders; Q buffer and edge signs written
// Phase 2 pipeline:
//   issue : Q buffer read address, ROM gives column and shift
//   t1    : Q valid, PEs compute L_new -> register; flip check
//   t2    : inverse shift, write post_mem
// Cycles per layer = 2*d + 5. XFER = nlayers + 10 cycles.
module ldpc_ctrl #(
    parameter NLAYERS_MAX = 12
) (
    input  wire        clk,
    input  wire        rst_n,
    // input buffer (ldpc_io)
    input  wire        buf_full,
    input  wire        frm_z32,
    input  wire [5:0]  frm_nlayers,
    input  wire [4:0]  frm_max_iter,
    output wire        buf_release,
    output wire [5:0]  ib_raddr,
    // base graph ROM
    output wire [7:0]  edge_addr,
    input  wire [5:0]  rom_col,
    input  wire [4:0]  rom_shift,
    input  wire        rom_last,
    // posterior memory
    output wire [5:0]  pm_raddr,
    output wire        pm_we,
    output wire [5:0]  pm_waddr,
    output wire [1:0]  pm_wsrc,      // 0 = datapath, 1 = input buffer, 2 = zero
    // CN state memory
    output wire [5:0]  csm_raddr,
    output wire        csm_we,
    output wire [5:0]  csm_waddr,
    // edge sign memory
    output wire [7:0]  esm_raddr,
    output wire        esm_we,
    output wire [7:0]  esm_waddr,
    // Q buffer
    output wire        qb_we,
    output wire [3:0]  qb_waddr,
    output wire [3:0]  qb_raddr,
    // shifters
    output wire [4:0]  sh_fwd,
    output wire [4:0]  sh_inv,
    output reg         z32,
    // processing elements
    output wire        p1_valid,
    output wire        p1_init,
    output wire [3:0]  p1_pos,
    output reg         iter_first,
    output wire [3:0]  p2_pos,
    output wire        t1_valid_o,   
    // early termination inputs
    input  wire [31:0] hd_p1,        // hard decisions read in phase 1 
    input  wire [31:0] hd_q,         // old hard decisions from the Q buffer 
    input  wire [31:0] hd_new,       // new hard decisions 
    // output capture
    input  wire        out_busy,
    output reg         cap_en,
    output reg  [3:0]  cap_col,
    output wire        out_start,
    // status
    output reg         dec_done,
    output reg         dec_converged,
    output reg  [4:0]  dec_iters
);
    `include "ldpc_params.vh"

    localparam S_IDLE     = 4'd0,
               S_XFER     = 4'd1,
               S_P1       = 4'd2,
               S_P1_DRAIN = 4'd3,
               S_P2       = 4'd4,
               S_P2_DRAIN = 4'd5,
               S_ITER_END = 4'd6,
               S_CAP_WAIT = 4'd7,
               S_CAPTURE  = 4'd8,
               S_DONE     = 4'd9;

    reg [3:0] state;
    reg [5:0] nl;          // layers for this frame
    reg [4:0] maxit;
    reg [4:0] iter;
    reg [5:0] layer;
    reg [7:0] edge_base;   // first edge of the current layer
    reg [3:0] k;           // edge position being issued
    reg [3:0] deg;         // degree of the current layer
    reg [5:0] cnt;
    reg       fail, flip, conv;
    reg [31:0] parity;

    // phase-1 pipeline control
    reg       s1_valid, s1_init, s2_valid, s2_init;
    reg [3:0] s1_pos, s2_pos;
    reg [4:0] s1_shift;
    reg [7:0] s1_edge, s2_edge;
    // phase-2 pipeline control
    reg       t1_valid, t2_valid;
    reg [3:0] t1_pos;
    reg [5:0] t1_col, t2_col;
    reg [4:0] t1_sinv, t2_sinv;

    wire [31:0] mask = z32 ? 32'hFFFF_FFFF : 32'h0000_FFFF;

    // (Z - s) mod Z for the inverse shift
    wire [4:0] neg_s   = 5'd0 - rom_shift;
    wire [4:0] inv_rom = z32 ? neg_s : {1'b0, neg_s[3:0]};

    //combinational outputs 
    assign edge_addr   = edge_base + {4'd0, k};
    assign esm_raddr   = edge_addr;
    assign csm_raddr   = layer;
    assign pm_raddr    = (state == S_P1)      ? rom_col :
                         (state == S_CAPTURE) ? cnt     : 6'd0;
    assign ib_raddr    = (cnt == 6'd0) ? 6'd0 : cnt - 6'd1;
    assign qb_raddr    = k;

    wire   xfer_last   = (state == S_XFER) && (cnt == nl + 6'd9);
    assign buf_release = xfer_last;

    assign pm_we       = (state == S_XFER) | t2_valid;
    assign pm_waddr    = (state == S_XFER) ? cnt : t2_col;
    assign pm_wsrc     = (state == S_XFER) ? ((cnt < 6'd2) ? 2'd2 : 2'd1) : 2'd0;

    assign csm_we      = (state == S_P1_DRAIN) && (cnt == 6'd2);
    assign csm_waddr   = layer;

    assign esm_we      = s2_valid;
    assign esm_waddr   = s2_edge;
    assign qb_we       = s2_valid;
    assign qb_waddr    = s2_pos;

    assign sh_fwd      = s1_shift;
    assign sh_inv      = t2_sinv;

    assign p1_valid    = s2_valid;
    assign p1_init     = s2_init;
    assign p1_pos      = s2_pos;
    assign p2_pos      = t1_pos;
    assign t1_valid_o  = t1_valid;

    assign out_start   = (state == S_DONE);

    // sequential
    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_IDLE;
            nl <= 6'd4; maxit <= 5'd16; z32 <= 1'b1;
            iter <= 5'd1; layer <= 6'd0; edge_base <= 8'd0; k <= 4'd0; deg <= 4'd0;
            cnt <= 6'd0; fail <= 1'b0; flip <= 1'b0; conv <= 1'b0; parity <= 32'd0;
            iter_first <= 1'b1;
            s1_valid <= 1'b0; s1_init <= 1'b0; s1_pos <= 4'd0; s1_shift <= 5'd0; s1_edge <= 8'd0;
            s2_valid <= 1'b0; s2_init <= 1'b0; s2_pos <= 4'd0; s2_edge <= 8'd0;
            t1_valid <= 1'b0; t1_pos <= 4'd0; t1_col <= 6'd0; t1_sinv <= 5'd0;
            t2_valid <= 1'b0; t2_col <= 6'd0; t2_sinv <= 5'd0;
            cap_en <= 1'b0; cap_col <= 4'd0;
            dec_done <= 1'b0; dec_converged <= 1'b0; dec_iters <= 5'd0;
        end else begin
            
            s1_valid <= 1'b0;
            s2_valid <= s1_valid; s2_init <= s1_init; s2_pos <= s1_pos; s2_edge <= s1_edge;
            t1_valid <= 1'b0;
            t2_valid <= t1_valid; t2_col <= t1_col; t2_sinv <= t1_sinv;
            cap_en   <= 1'b0;
            dec_done <= 1'b0;

            // early termination
            if (s2_valid)
                parity <= parity ^ hd_p1;
            if (t1_valid && (((hd_new ^ hd_q) & mask) != 32'd0))
                flip <= 1'b1;

            case (state)
            S_IDLE: begin
                if (buf_full) begin
                    z32   <= frm_z32;
                    nl    <= clamp_nl(frm_nlayers, NLAYERS_MAX);
                    maxit <= clamp_it(frm_max_iter);
                    cnt   <= 6'd0;
                    state <= S_XFER;
                end
            end

            // column c <- 0 (c < 2) or input word c-2; one column per cycle
            S_XFER: begin
                if (xfer_last) begin
                    iter <= 5'd1; iter_first <= 1'b1;
                    layer <= 6'd0; edge_base <= 8'd0; k <= 4'd0;
                    fail <= 1'b0; flip <= 1'b0; parity <= 32'd0;
                    state <= S_P1;
                end else begin
                    cnt <= cnt + 6'd1;
                end
            end

            S_P1: begin
                s1_valid <= 1'b1;
                s1_init  <= (k == 4'd0);
                s1_pos   <= k;
                s1_shift <= rom_shift;
                s1_edge  <= edge_addr;
                if (rom_last) begin
                    deg   <= k + 4'd1;
                    k     <= 4'd0;
                    cnt   <= 6'd0;
                    state <= S_P1_DRAIN;
                end else begin
                    k <= k + 4'd1;
                end
            end

            // cnt 0: last edge at s1; cnt 1: at s2; cnt 2: PE state final -> write CN state
            S_P1_DRAIN: begin
                if (cnt == 6'd2) begin
                    if ((parity & mask) != 32'd0)
                        fail <= 1'b1;
                    parity <= 32'd0;
                    k      <= 4'd0;
                    state  <= S_P2;
                end else begin
                    cnt <= cnt + 6'd1;
                end
            end

            S_P2: begin
                t1_valid <= 1'b1;
                t1_pos   <= k;
                t1_col   <= rom_col;
                t1_sinv  <= inv_rom;
                if (k == deg - 4'd1) begin
                    cnt   <= 6'd0;
                    state <= S_P2_DRAIN;
                end else begin
                    k <= k + 4'd1;
                end
            end

            // cnt 0: last edge at t1; cnt 1: at t2
            S_P2_DRAIN: begin
                if (cnt == 6'd1) begin
                    k <= 4'd0;
                    if (layer == nl - 6'd1) begin
                        state <= S_ITER_END;
                    end else begin
                        layer     <= layer + 6'd1;
                        edge_base <= edge_base + {4'd0, deg};
                        state     <= S_P1;
                    end
                end else begin
                    cnt <= cnt + 6'd1;
                end
            end

            S_ITER_END: begin
                if ((!fail && !flip) || (iter == maxit)) begin
                    conv  <= !fail && !flip;
                    state <= S_CAP_WAIT;
                end else begin
                    iter       <= iter + 5'd1;
                    iter_first <= 1'b0;
                    layer      <= 6'd0;
                    edge_base  <= 8'd0;
                    k          <= 4'd0;
                    fail       <= 1'b0;
                    flip       <= 1'b0;
                    state      <= S_P1;
                end
            end

            S_CAP_WAIT: begin
                if (!out_busy) begin
                    cnt   <= 6'd0;
                    state <= S_CAPTURE;
                end
            end

            // read columns 0..9; 
            S_CAPTURE: begin
                cap_en  <= (cnt < 6'd10);
                cap_col <= cnt[3:0];
                if (cnt == 6'd10)
                    state <= S_DONE;
                else
                    cnt <= cnt + 6'd1;
            end

            S_DONE: begin
                dec_done      <= 1'b1;
                dec_converged <= conv;
                dec_iters     <= iter;
                state         <= S_IDLE;
            end

            default: state <= S_IDLE;
            endcase
        end
    end
endmodule