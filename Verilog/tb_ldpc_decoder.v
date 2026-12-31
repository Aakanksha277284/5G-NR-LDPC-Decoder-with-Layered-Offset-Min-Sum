// tb_ldpc_decoder.v - testbench for ldpc_decoder 

// Reads one test case written by python/gen_frames.py + gen_expected.py:
//   <VEC>_cfg.hex    frame count, then per frame: z32, nlayers, max_iter, n_llr
//   <VEC>_llr.hex    6-bit LLRs, all frames back to back
//   <VEC>_exp.hex    expected output bits
//   <VEC>_iters.hex  per frame: expected iterations, converged flag

// Prints PASS / FAIL and cycle counts. 200 MHz clock (5 ns).
`timescale 1ns/1ps

module tb_ldpc_decoder;
    reg        clk = 1'b0;
    reg        rst_n = 1'b0;
    reg        cfg_z32 = 1'b1;
    reg  [5:0] cfg_nlayers = 6'd12;
    reg  [4:0] cfg_max_iter = 5'd16;
    reg  [5:0] llr_in = 6'd0;
    reg        llr_valid = 1'b0;
    wire       llr_ready, out_bit, out_valid, out_last, dec_done, dec_converged;
    wire [4:0] dec_iters;

    always #2.5 clk = ~clk;

    ldpc_decoder dut (
        .clk(clk), .rst_n(rst_n),
        .cfg_z32(cfg_z32), .cfg_nlayers(cfg_nlayers), .cfg_max_iter(cfg_max_iter),
        .llr_in(llr_in), .llr_valid(llr_valid), .llr_ready(llr_ready),
        .out_bit(out_bit), .out_valid(out_valid), .out_last(out_last),
        .dec_done(dec_done), .dec_converged(dec_converged), .dec_iters(dec_iters)
    );

    // vectors
    reg [15:0] cfg   [0:1023];
    reg [7:0]  llr   [0:65535];
    reg [3:0]  expb  [0:16383];
    reg [7:0]  expit [0:255];

    reg [8*200-1:0] vec, fname;
    integer nframes, total_llr, total_bits;
    integer stall, f, n, p, b, tmp;
    integer seed;

    // result tracking
    integer obit, frames_done, bit_err, frame_bit_err, frame_out, it_err, frames_out;
    integer cyc, t_first, t_start [0:255], t_done [0:255];
    integer bits_this_frame;

    initial begin
        if (!$value$plusargs("VEC=%s", vec)) begin
            $display("ERROR: give +VEC=<prefix>");
            $finish;
        end
        stall = $test$plusargs("STALL");
        seed  = 1;
        if ($test$plusargs("VCDALL")) begin
            $dumpfile("tb_ldpc_decoder.vcd");
            $dumpvars(0, tb_ldpc_decoder);
        end else if ($test$plusargs("VCD")) begin
            $dumpfile("tb_ldpc_decoder.vcd");
            $dumpvars(1, tb_ldpc_decoder);
        end
        $sformat(fname, "%0s_cfg.hex", vec);   $readmemh(fname, cfg);
        $sformat(fname, "%0s_llr.hex", vec);   $readmemh(fname, llr);
        $sformat(fname, "%0s_exp.hex", vec);   $readmemh(fname, expb);
        $sformat(fname, "%0s_iters.hex", vec); $readmemh(fname, expit);
        nframes = cfg[0];
        total_llr = 0; total_bits = 0;
        for (f = 0; f < nframes; f = f + 1) begin
            total_llr  = total_llr + cfg[4 + 4*f];
            total_bits = total_bits + (cfg[1 + 4*f] ? 320 : 160);
        end
        $display("TB: %0s  frames %0d  LLRs %0d  output bits %0d  stall %0d",
                 vec, nframes, total_llr, total_bits, stall);
    end

    // cycle counter
    initial cyc = 0;
    always @(posedge clk) cyc = cyc + 1;

    // driver
    // Decide at the negedge (llr_ready is stable then); the DUT samples at the next posedge.
    initial begin
        #1;
        repeat (10) @(posedge clk);
        @(negedge clk) rst_n = 1'b1;
        p = 0;
        for (f = 0; f < nframes; f = f + 1) begin
            n = 0;
            while (n < cfg[4 + 4*f]) begin
                @(negedge clk);
                if (stall && (($random(seed) & 3) == 0)) begin
                    llr_valid = 1'b0;
                end else if (llr_ready) begin
                    if (n == 0) begin
                        cfg_z32      = cfg[1 + 4*f];
                        cfg_nlayers  = cfg[2 + 4*f];
                        cfg_max_iter = cfg[3 + 4*f];
                        t_start[f]   = cyc;
                    end
                    llr_valid = 1'b1;
                    llr_in    = llr[p][5:0];
                    p = p + 1;
                    n = n + 1;
                end else begin
                    llr_valid = 1'b0;
                end
            end
        end
        @(negedge clk) llr_valid = 1'b0;
    end

    // output monitor
    initial begin
        obit = 0; frames_done = 0; bit_err = 0; it_err = 0; frames_out = 0;
        frame_bit_err = 0; bits_this_frame = 0;
    end

    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            if (out_bit !== expb[obit][0]) begin
                if (bit_err < 10)
                    $display("  MISMATCH frame %0d bit %0d: got %b expected %b",
                             frames_out, bits_this_frame, out_bit, expb[obit][0]);
                bit_err = bit_err + 1;
                frame_bit_err = frame_bit_err + 1;
            end
            obit = obit + 1;
            bits_this_frame = bits_this_frame + 1;
            if (out_last) begin
                if (bits_this_frame != (cfg[1 + 4*frames_out] ? 320 : 160)) begin
                    $display("  ERROR frame %0d: %0d output bits", frames_out, bits_this_frame);
                    bit_err = bit_err + 1;
                end
                frames_out = frames_out + 1;
                bits_this_frame = 0;
                frame_bit_err = 0;
            end
        end
        if (rst_n && dec_done) begin
            t_done[frames_done] = cyc;
            if (dec_iters !== expit[2*frames_done][4:0] ||
                dec_converged !== expit[2*frames_done + 1][0]) begin
                $display("  MISMATCH frame %0d: iters %0d conv %b, expected %0d conv %b",
                         frames_done, dec_iters, dec_converged,
                         expit[2*frames_done], expit[2*frames_done + 1][0]);
                it_err = it_err + 1;
            end else begin
                $display("  frame %2d done: %2d iterations, converged %b, decode+load %0d cycles",
                         frames_done, dec_iters, dec_converged, t_done[frames_done] - t_start[frames_done]);
            end
            frames_done = frames_done + 1;
        end
        if (frames_out == nframes && frames_done == nframes && nframes > 0) begin
            if (bit_err == 0 && it_err == 0 && obit == total_bits)
                $display("PASS %0s: %0d frames, %0d bits bit-exact, %0d cycles total",
                         vec, nframes, obit, cyc);
            else
                $display("FAIL %0s: %0d bit errors, %0d iteration errors, %0d/%0d bits",
                         vec, bit_err, it_err, obit, total_bits);
            $finish;
        end
    end

    // X check : after reset every DUT output must be 0/1.
    // An X here means the netlist simulation went unknown ; 
    //then the decoder can never finish and the TB times out.
    integer xwarn;
    initial xwarn = 0;
    always @(posedge clk) begin
        if (rst_n && xwarn < 5 &&
            ^{llr_ready, out_bit, out_valid, out_last, dec_done, dec_converged, dec_iters} === 1'bx) begin
            $display("  X DETECTED at %0t ns (cycle %0d): llr_ready=%b out_valid=%b dec_done=%b",
                     $time, cyc, llr_ready, out_valid, dec_done);
            xwarn = xwarn + 1;
        end
    end

    // timeout: 25,000 cycles per frame plus loading
    initial begin
        #10;
        tmp = 0;
        wait (nframes > 0);
        #((nframes * 25000 + total_llr * 2 + 1000) * 5);
        $display("FAIL %0s: TIMEOUT (frames done %0d, frames out %0d)", vec, frames_done, frames_out);
        $finish;
    end
endmodule
