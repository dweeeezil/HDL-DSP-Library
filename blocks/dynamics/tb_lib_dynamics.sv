// -----------------------------------------------------------------------------
// tb_lib_dynamics.sv
//
// lib_dynamics at 32 slots against the reference model, bit for bit:
// model/dyn_vectors.py writes the vectors into the run directory first (the
// regression script does it; meta.hex, coefs.hex, in.hex, key.hex, out.hex,
// mtr.hex). The coefficients come as the platform delivers them: a
// coef_flat_reader (LATCH, on the block's coef_swap) over the phase's bank,
// then a coef_smooth with NOSMOOTH_LANES (K from the vectors), so the
// smoother's mask is tested here end to end. Every frame (256 cycles):
//   - the input stream with its key: slots 0..31 from cycle 4 on, with random
//     gaps (the stream contract allows them), as the insert router would
//     send them;
//   - phases 1 and 3 are loaded at cycle 200 of the frame before they start,
//     phase 2 at cycle 20 of its first frame, among that frame's input beats:
//     the bank must swap on the LAST beat, so that frame uses them.
// Checked:
//   - every output sample and every meter equals the model's (the identity
//     phase: the output is the input);
//   - the output stream: slots 0..31 ascending, one per cycle, the first
//     exactly lat_first and the last exactly lat_last cycles after the
//     input's last beat (lib_dynamics_pkg), inside the pool budget;
//   - the meter stream: slots 0..31 ascending, one per frame each;
//   - each coefficient word (both entries of every slot) read exactly once
//     per frame, all after the frame's last input beat;
//   - err_o never.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_lib_dynamics;
    import lib_dynamics_pkg::*;

    localparam int S = 32;
    localparam int FRAMES = 2400, NPH = 4, K = 4;
    localparam int NCOEF = 2 * S * NL;
    localparam int SLW = $clog2(S), CAW = SLW + 1;
    localparam int FRAME = 256;
    localparam int POOL_BUDGET = FRAME - 4 - (S - 1);      // insert_router: last out <= this after the last in

    logic mclk = 0, rst_n = 0;
    always #5 mclk = ~mclk;

    // ----- vectors -----
    logic [31:0]   meta [5 + NPH];
    logic [CW-1:0] coefs [NPH * NCOEF];
    logic [SW-1:0] vin [FRAMES * S];
    logic [SW-1:0] vkey [FRAMES * S];
    logic [SW-1:0] vout [FRAMES * S];
    logic [SW-1:0] vmtr [FRAMES * S];
    int phase_start [NPH];

    // ----- DUT, behind a flat bank and a smoother -----
    logic           in_valid = 0;
    logic [SLW-1:0] in_ch = '0;
    logic [SW-1:0]  in_data = '0, key_data = '0;
    logic [CAW-1:0] coef_addr, bk_addr;
    logic           coef_rd, coef_swap;
    logic [NL*CW-1:0] coef_data, bk_data;
    logic           out_valid, mtr_valid, err_o;
    logic [SLW-1:0] out_ch, mtr_ch;
    logic [SW-1:0]  out_data;
    logic [LW-1:0]  mtr_data;

    lib_dynamics #(.S (S)) dut (
        .mclk, .rst_n, .in_valid, .in_ch, .in_data, .key_data,
        .coef_addr, .coef_rd, .coef_swap, .coef_data,
        .out_valid, .out_ch, .out_data,
        .mtr_valid, .mtr_ch, .mtr_data, .err_o);

    logic [NCOEF*CW-1:0] bank = '0;
    coef_flat_reader #(.W (CW), .N_ROWS (NCOEF), .ROW_LEN (1), .LANES (NL), .LATCH (1)) u_rd (
        .mclk, .frame_i (coef_swap), .coefs_flat (bank),
        .rd_addr (bk_addr), .rd_data (bk_data));
    coef_smooth #(.W (CW), .DEPTH (2 * S), .LANES (NL), .K (K), .NOSMOOTH (NOSMOOTH_LANES)) u_sm (
        .mclk, .rd_addr (coef_addr), .rd_en (coef_rd), .rd_data (coef_data),
        .bk_addr (bk_addr), .bk_data (bk_data));

    task automatic load_phase(input int ph);
        for (int k = 0; k < NCOEF; k++) bank[k*CW +: CW] = coefs[ph * NCOEF + k];
    endtask

    int errors = 0, checked = 0, mchecked = 0, frames_seen = 0;
    task automatic fail(input string s);
        errors++;
        if (errors <= 20) $display("[%0t] %s", $time, s);
    endtask

    // ----- stimulus: one frame every 256 cycles -----
    int cyc = 0;
    int t_last = -1000;            // the cycle of the input's last beat
    int fr = 0;
    initial begin
        $readmemh("meta.hex", meta);
        $readmemh("coefs.hex", coefs);
        $readmemh("in.hex", vin);
        $readmemh("key.hex", vkey);
        $readmemh("out.hex", vout);
        $readmemh("mtr.hex", vmtr);
        if (meta[0] != FRAMES || meta[1] != S || meta[2] != NL || meta[3] != NPH || meta[4] != K) begin
            $display("FAIL: tb_lib_dynamics - vectors are for %0d frames, %0d slots, %0d lanes, %0d phases, K %0d",
                     meta[0], meta[1], meta[2], meta[3], meta[4]);
            $finish;
        end
        for (int p = 0; p < NPH; p++) phase_start[p] = meta[5 + p];
        load_phase(0);
        repeat (4) @(posedge mclk);
        rst_n = 1;
        for (fr = 0; fr < FRAMES; fr++) begin
            int s;
            s = 0;
            for (int c = 0; c < FRAME; c++) begin
                @(negedge mclk);
                in_valid = 0;
                if (c >= 4 && s < S && ($urandom % 4 != 0 || c >= 60)) begin
                    in_valid = 1; in_ch = SLW'(s);
                    in_data = vin[fr * S + s]; key_data = vkey[fr * S + s];
                    s++;
                end
                if (c == 200)
                    for (int p = 1; p < NPH; p++)
                        if (fr + 1 == phase_start[p] && p != 2) load_phase(p);
                if (c == 20 && fr == phase_start[2]) load_phase(2);
            end
        end
        repeat (300) @(posedge mclk);
        if (frames_seen != FRAMES) fail($sformatf("%0d frames came out, want %0d", frames_seen, FRAMES));
        if (errors == 0)
            $display("PASS: tb_lib_dynamics - %0d samples and %0d meters bit-exact over %0d frames, %0d phases",
                     checked, mchecked, FRAMES, NPH);
        else
            $display("FAIL: tb_lib_dynamics - %0d errors", errors);
        $finish;
    end

    // ----- checks -----
    int out_next = 0, out_frame = 0, t_prev_out = 0;
    int mtr_next = 0, mtr_frame = 0;
    int reads [2 * S];
    always @(posedge mclk) begin
        cyc++;
        if (rst_n && in_valid && in_ch == SLW'(S - 1)) begin
            // a frame starts: the last frame's reads must be complete
            if (t_last > 0)
                for (int w = 0; w < 2 * S; w++) begin
                    if (reads[w] != 1) fail($sformatf("word %0d read %0d times in a frame, want 1", w, reads[w]));
                    reads[w] = 0;
                end
            t_last = cyc;
        end
        if (coef_rd) begin
            if (cyc == t_last) fail("a coefficient read in the swap cycle (it would see the old bank)");
            reads[coef_addr]++;
        end
        if (err_o) fail("err_o");
        if (out_valid) begin
            int k;
            if (out_ch != SLW'(out_next)) fail($sformatf("frame %0d: output slot %0d, want %0d", out_frame, out_ch, out_next));
            if (out_next == 0 && cyc - t_last != lat_first(S))
                fail($sformatf("first output %0d cycles after the last input, want %0d", cyc - t_last, lat_first(S)));
            if (out_next > 0 && cyc != t_prev_out + 1) fail("output beats not contiguous");
            if (out_next == S - 1) begin
                if (cyc - t_last != lat_last(S))
                    fail($sformatf("last output %0d cycles after the last input, want %0d", cyc - t_last, lat_last(S)));
                if (cyc - t_last > POOL_BUDGET) fail("past the insert router's pool budget");
            end
            k = out_frame * S + out_next;
            if (out_frame < FRAMES) begin
                if (out_data !== vout[k])
                    fail($sformatf("frame %0d slot %0d: 0x%06h, model 0x%06h (in 0x%06h, key 0x%06h)", out_frame,
                                   out_next, out_data, vout[k], vin[k], vkey[k]));
                checked++;
            end
            t_prev_out = cyc;
            out_next++;
            if (out_next == S) begin out_next = 0; out_frame++; frames_seen++; end
        end
        if (mtr_valid) begin
            int k;
            if (mtr_ch != SLW'(mtr_next)) fail($sformatf("frame %0d: meter slot %0d, want %0d", mtr_frame, mtr_ch, mtr_next));
            k = mtr_frame * S + mtr_next;
            if (mtr_frame < FRAMES) begin
                if (SW'(mtr_data) !== vmtr[k])
                    fail($sformatf("frame %0d slot %0d: meter 0x%06h, model 0x%06h", mtr_frame, mtr_next,
                                   SW'(mtr_data), vmtr[k]));
                mchecked++;
            end
            mtr_next++;
            if (mtr_next == S) begin mtr_next = 0; mtr_frame++; end
        end
    end

    initial begin
        #20ms;
        $display("FAIL: tb_lib_dynamics - timeout");
        $finish;
    end
endmodule
