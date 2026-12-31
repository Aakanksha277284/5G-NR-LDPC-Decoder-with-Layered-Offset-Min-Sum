`timescale 1ns/1ps
// ldpc_decoder.v - top level of the 5G NR BG2 QC-LDPC decoder.
// Plain Verilog-2001.
//
// Row-layered offset min-sum (BETA = 1), Z = 16 or 32 per frame, 6-bit input LLRs,
// 8-bit posterior LLRs, 7-bit CN messages stored compressed, up to 16 iterations
// with early termination, runtime layer count cfg_nlayers (4 .. NLAYERS_MAX).
//
// Files: ldpc_params.vh, ldpc_decoder.v, ldpc_io.v, ldpc_ctrl.v, bg2_rom.v,
//        regfile.v, cyclic_shifter.v, ldpc_pe.v
//
// Frame protocol
//   * Send (8 + cfg_nlayers) * Z LLRs, one per clock when llr_valid & llr_ready,
//     codeword bits 2Z upward (punctured blocks 0 and 1 are not sent).
//     cfg_z32 / cfg_nlayers / cfg_max_iter are sampled with the first LLR.
//   * The next frame may be loaded while the current one decodes (double buffer).
//   * dec_done pulses when decoding ends (dec_converged, dec_iters valid with it);
//     then 10Z decoded information bits come out on out_bit / out_valid,
//     out_last on the final bit.
`ifndef LDPC_NLAYERS_MAX
`define LDPC_NLAYERS_MAX 12   // GDS build; use -DLDPC_NLAYERS_MAX=42 for full simulation
`endif

module ldpc_decoder #(
    parameter NLAYERS_MAX = `LDPC_NLAYERS_MAX
) (
    input  wire       clk,
    input  wire       rst_n,          // active-low, synchronous
    input  wire       cfg_z32,        // 1: Z = 32, 0: Z = 16
    input  wire [5:0] cfg_nlayers,    // 4 .. NLAYERS_MAX
    input  wire [4:0] cfg_max_iter,   // 1 .. 16 (0 = 16)
    input  wire [5:0] llr_in,         // signed LLR, positive = bit 0
    input  wire       llr_valid,
    output wire       llr_ready,
    output wire       out_bit,
    output wire       out_valid,
    output wire       out_last,
    output wire       dec_done,
    output wire       dec_converged,
    output wire [4:0] dec_iters
);
    `include "ldpc_params.vh"

    localparam NEDGE = bg2_nedge(NLAYERS_MAX);
    localparam NCOL  = NLAYERS_MAX + 10;
    localparam NWORD = NLAYERS_MAX + 8;

    // ---------------- interconnect ----------------
    wire         ib_we;   wire [5:0] ib_waddr; wire [191:0] ib_wdata;
    wire [5:0]   ib_raddr; wire [191:0] ib_rdata;
    wire         buf_full, buf_release, frm_z32;
    wire [5:0]   frm_nlayers; wire [4:0] frm_max_iter;

    wire [7:0]   edge_addr; wire [5:0] rom_col; wire [4:0] rom_shift; wire rom_last;

    wire [5:0]   pm_raddr, pm_waddr; wire pm_we; wire [1:0] pm_wsrc;
    wire [255:0] pm_rdata; reg [255:0] pm_wdata;

    wire [5:0]   csm_raddr, csm_waddr; wire csm_we;
    wire [ZMAX*SW-1:0] csm_rdata, csm_wdata;

    wire [7:0]   esm_raddr, esm_waddr; wire esm_we;
    wire [31:0]  esm_rdata, esm_wdata;

    wire         qb_we; wire [3:0] qb_waddr, qb_raddr;
    wire [287:0] qb_wdata, qb_rdata;           // [255:0] Q, [287:256] old hard decisions

    wire [4:0]   sh_fwd, sh_inv; wire z32;
    wire         p1_valid, p1_init, iter_first, t1_valid;
    wire [3:0]   p1_pos, p2_pos;
    wire [31:0]  hd_p1, hd_new;
    wire [255:0] fwd_out, inv_out, l_new;

    wire         out_busy, cap_en, out_start; wire [3:0] cap_col; wire [31:0] cap_hd;

    // stage registers of the datapath
    reg  [255:0] lsh_r;      // shifted L (phase 1, stage s2)
    reg  [31:0]  esign_r;    // edge signs aligned with lsh_r
    reg  [255:0] lnew_r;     // L_new (phase 2, stage t2)

    // ---------------- I/O ----------------
    ldpc_io #(.NLAYERS_MAX(NLAYERS_MAX)) u_io (
        .clk(clk), .rst_n(rst_n),
        .cfg_z32(cfg_z32), .cfg_nlayers(cfg_nlayers), .cfg_max_iter(cfg_max_iter),
        .llr_in(llr_in), .llr_valid(llr_valid), .llr_ready(llr_ready),
        .ib_we(ib_we), .ib_waddr(ib_waddr), .ib_wdata(ib_wdata),
        .buf_full(buf_full), .buf_release(buf_release),
        .frm_z32(frm_z32), .frm_nlayers(frm_nlayers), .frm_max_iter(frm_max_iter),
        .cap_en(cap_en), .cap_col(cap_col), .cap_hd(cap_hd),
        .out_z32(z32), .out_start(out_start), .out_busy(out_busy),
        .out_bit(out_bit), .out_valid(out_valid), .out_last(out_last)
    );

    // ---------------- control ----------------
    ldpc_ctrl #(.NLAYERS_MAX(NLAYERS_MAX)) u_ctrl (
        .clk(clk), .rst_n(rst_n),
        .buf_full(buf_full), .frm_z32(frm_z32), .frm_nlayers(frm_nlayers),
        .frm_max_iter(frm_max_iter), .buf_release(buf_release), .ib_raddr(ib_raddr),
        .edge_addr(edge_addr), .rom_col(rom_col), .rom_shift(rom_shift), .rom_last(rom_last),
        .pm_raddr(pm_raddr), .pm_we(pm_we), .pm_waddr(pm_waddr), .pm_wsrc(pm_wsrc),
        .csm_raddr(csm_raddr), .csm_we(csm_we), .csm_waddr(csm_waddr),
        .esm_raddr(esm_raddr), .esm_we(esm_we), .esm_waddr(esm_waddr),
        .qb_we(qb_we), .qb_waddr(qb_waddr), .qb_raddr(qb_raddr),
        .sh_fwd(sh_fwd), .sh_inv(sh_inv), .z32(z32),
        .p1_valid(p1_valid), .p1_init(p1_init), .p1_pos(p1_pos), .iter_first(iter_first),
        .p2_pos(p2_pos), .t1_valid_o(t1_valid),
        .hd_p1(hd_p1), .hd_q(qb_rdata[287:256]), .hd_new(hd_new),
        .out_busy(out_busy), .cap_en(cap_en), .cap_col(cap_col), .out_start(out_start),
        .dec_done(dec_done), .dec_converged(dec_converged), .dec_iters(dec_iters)
    );

    bg2_rom u_rom (.edge_addr(edge_addr), .col(rom_col), .shift(rom_shift), .last(rom_last));

    // ---------------- memories ----------------
    regfile #(.W(192), .D(NWORD), .AW(6)) u_ibuf (
        .clk(clk), .rst_n(rst_n), .we(ib_we), .waddr(ib_waddr), .wdata(ib_wdata),
        .raddr(ib_raddr), .rdata(ib_rdata));

    regfile #(.W(256), .D(NCOL), .AW(6)) u_pmem (
        .clk(clk), .rst_n(rst_n), .we(pm_we), .waddr(pm_waddr), .wdata(pm_wdata),
        .raddr(pm_raddr), .rdata(pm_rdata));

    regfile #(.W(ZMAX*SW), .D(NLAYERS_MAX), .AW(6)) u_csm (
        .clk(clk), .rst_n(rst_n), .we(csm_we), .waddr(csm_waddr), .wdata(csm_wdata),
        .raddr(csm_raddr), .rdata(csm_rdata));

    regfile #(.W(32), .D(NEDGE), .AW(8)) u_esm (
        .clk(clk), .rst_n(rst_n), .we(esm_we), .waddr(esm_waddr), .wdata(esm_wdata),
        .raddr(esm_raddr), .rdata(esm_rdata));

    regfile #(.W(288), .D(DMAX), .AW(4)) u_qbuf (
        .clk(clk), .rst_n(rst_n), .we(qb_we), .waddr(qb_waddr), .wdata(qb_wdata),
        .raddr(qb_raddr), .rdata(qb_rdata));

    // ---------------- shifters ----------------
    cyclic_shifter #(.W(8)) u_shf_fwd (.din(pm_rdata), .shift(sh_fwd), .z32(z32), .dout(fwd_out));
    cyclic_shifter #(.W(8)) u_shf_inv (.din(lnew_r),   .shift(sh_inv), .z32(z32), .dout(inv_out));

    // ---------------- datapath registers ----------------
    always @(posedge clk) begin
        if (!rst_n) begin
            lsh_r   <= 256'd0;
            esign_r <= 32'd0;
            lnew_r  <= 256'd0;
        end else begin
            lsh_r   <= fwd_out;
            esign_r <= esm_rdata;
            if (t1_valid)
                lnew_r <= l_new;
        end
    end

    // posterior memory write data: datapath, input buffer (sign-extended), or zero
    integer j;
    always @(*) begin
        for (j = 0; j < 32; j = j + 1) begin
            case (pm_wsrc)
                2'd1:    pm_wdata[j*8 +: 8] = {{2{ib_rdata[j*6+5]}}, ib_rdata[j*6 +: 6]};
                2'd2:    pm_wdata[j*8 +: 8] = 8'd0;
                default: pm_wdata[j*8 +: 8] = inv_out[j*8 +: 8];
            endcase
        end
    end

    // ---------------- 32 processing elements ----------------
    genvar i;
    generate
        for (i = 0; i < ZMAX; i = i + 1) begin : g_pe
            ldpc_pe u_pe (
                .clk(clk), .rst_n(rst_n),
                .p1_valid(p1_valid), .p1_init(p1_init), .p1_pos(p1_pos),
                .iter_first(iter_first),
                .l_in(lsh_r[i*8 +: 8]),
                .old_state(csm_rdata[i*SW +: SW]),
                .old_esign(esign_r[i]),
                .q_out(qb_wdata[i*8 +: 8]),
                .q_sign(esm_wdata[i]),
                .hd_old(hd_p1[i]),
                .new_state(csm_wdata[i*SW +: SW]),
                .p2_pos(p2_pos),
                .q_in(qb_rdata[i*8 +: 8]),
                .l_out(l_new[i*8 +: 8]),
                .hd_new(hd_new[i])
            );
            assign qb_wdata[256 + i] = hd_p1[i];
            assign cap_hd[i]         = pm_rdata[i*8 + 7];
        end
    endgenerate
endmodule
