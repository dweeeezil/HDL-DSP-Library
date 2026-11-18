// -----------------------------------------------------------------------------
// tb_lib_svf_eq.sv
//
// lib_svf_eq at 32 slots x 8 bands against the reference model, bit for bit:
// model/eq_vectors.py writes the vectors into the run directory first (the
// regression script does it; meta.hex, coefs.hex, in.hex, out.hex).
// Every frame (256 cycles):
//   - the input stream: slots 0..31 from cycle 4 on, with random gaps (the
//     stream contract allows them), as the insert router would send them;
//   - the coefficients: two coef_flat_readers (LATCH, on the block's
//     coef_swap) over the phase's bank, loaded at cycle 200 of the frame
//     before the phase starts, or (phases 2, 3) at cycle 20 of its first
//     frame, among that frame's input beats: the swap must be the last beat;
//   - phase 4 (384 frames): a full-scale 2 kHz square into seven +15 dB
//     boosts and a resonant low-pass: every saturation in the path, v0 - ic2
//     included, is exercised (the generator checks the model hits it);
// Checked:
//   - every output sample equals the model's (the flat phase: the input);
//   - the output stream: slots 0..31 ascending, one per cycle, the first
//     exactly lat_first and the last exactly lat_last cycles after the
//     input's last beat (lib_svf_eq_pkg), so inside the pool budget;
//   - each lane reads each of its sections (band parity = lane) exactly once
//     per frame, and never another's;
//   - err_o never.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_lib_svf_eq;
    import lib_svf_eq_pkg::*;

    localparam int S = 32, B = 8;
    localparam int FRAMES = 448, NPH = 5;
    localparam int NCOEF = S * B * NC;
    localparam int SLW = $clog2(S), CAW = $clog2(S * B);
    localparam int FRAME = 256;
    localparam int POOL_BUDGET = FRAME - 4 - (S - 1);      // insert_router: last out <= this after the last in

    logic mclk = 0, rst_n = 0;
    always #5 mclk = ~mclk;

    // ----- vectors -----
    logic [31:0] meta [4 + NPH];
    logic [CW-1:0] coefs [NPH * NCOEF];
    logic [SW-1:0] vin [FRAMES * S];
    logic [SW-1:0] vout [FRAMES * S];
    int phase_start [NPH];

    // ----- DUT -----
    logic           in_valid = 0;
    logic [SLW-1:0] in_ch = '0;
    logic [SW-1:0]  in_data = '0;
    logic [2*CAW-1:0] coef_addr;
    logic [1:0]     coef_rd;
    logic           coef_swap;
    logic [2*NC*CW-1:0] coef_data;
    logic           out_valid, err_o;
    logic [SLW-1:0] out_ch;
    logic [SW-1:0]  out_data;

    lib_svf_eq #(.S (S), .B (B)) dut (
        .mclk, .rst_n, .in_valid, .in_ch, .in_data,
        .coef_addr, .coef_rd, .coef_swap, .coef_data,
        .out_valid, .out_ch, .out_data, .err_o);

    logic [NCOEF*CW-1:0] bank = '0;
    for (genvar l = 0; l < 2; l++) begin : g_rd
        coef_flat_reader #(.W (CW), .N_ROWS (NCOEF), .ROW_LEN (1), .LANES (NC), .LATCH (1)) u_rd (
            .mclk, .frame_i (coef_swap), .coefs_flat (bank),
            .rd_addr (coef_addr[l*CAW +: CAW]), .rd_data (coef_data[l*NC*CW +: NC*CW]));
    end

    task automatic load_phase(input int ph);
        for (int k = 0; k < NCOEF; k++) bank[k*CW +: CW] = coefs[ph * NCOEF + k];
    endtask

    int errors = 0, checked = 0, frames_seen = 0;
    task automatic fail(input string s);
        errors++;
        if (errors <= 20) $display("[%0t] %s", $time, s);
    endtask

    // ----- stimulus: one frame every 256 cycles -----
    int cyc = 0;
    int t_last = -1000;            // the cycle of the input's last beat
    int fr = 0;
    initial begin
        int r;
        $readmemh("meta.hex", meta);
        $readmemh("coefs.hex", coefs);
        $readmemh("in.hex", vin);
        $readmemh("out.hex", vout);
        if (meta[0] != FRAMES || meta[1] != S || meta[2] != B || meta[3] != NPH) begin
            $display("FAIL: tb_lib_svf_eq - vectors are for %0d frames, %0d x %0d, %0d phases",
                     meta[0], meta[1], meta[2], meta[3]);
            $finish;
        end
        for (int p = 0; p < NPH; p++) phase_start[p] = meta[4 + p];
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
                    in_valid = 1; in_ch = SLW'(s); in_data = vin[fr * S + s];
                    s++;
                end
                // phases 1 and 4 arrive between frames; 2 and 3 in the middle
                // of their first frame's input beats, which a COMMIT may do:
                // the bank must swap on the LAST beat, so that frame uses them
                if (c == 200)
                    for (int p = 1; p < NPH; p++)
                        if (fr + 1 == phase_start[p] && (p == 1 || p == 4)) load_phase(p);
                if (c == 20)
                    for (int p = 2; p <= 3; p++)
                        if (fr == phase_start[p]) load_phase(p);
            end
        end
        repeat (300) @(posedge mclk);
        if (frames_seen != FRAMES) fail($sformatf("%0d frames came out, want %0d", frames_seen, FRAMES));
        if (errors == 0) $display("PASS: tb_lib_svf_eq - %0d samples bit-exact over %0d frames, %0d phases", checked, FRAMES, NPH);
        else             $display("FAIL: tb_lib_svf_eq - %0d errors", errors);
        $finish;
    end

    // ----- checks -----
    int out_next = 0, out_frame = 0, t_prev_out = 0;
    int reads [2][S * B];
    always @(posedge mclk) begin
        cyc++;
        if (rst_n && in_valid && in_ch == SLW'(S - 1)) begin
            // a frame starts: the last frame's reads must be complete
            if (t_last > 0)
                for (int l = 0; l < 2; l++)
                    for (int w = 0; w < S * B; w++) begin
                        int want;
                        want = ((w % B) % 2 == l) ? 1 : 0;
                        if (reads[l][w] != want)
                            fail($sformatf("lane %0d read word %0d %0d times in a frame, want %0d", l, w, reads[l][w], want));
                        reads[l][w] = 0;
                    end
            t_last = cyc;
        end
        for (int l = 0; l < 2; l++)
            if (coef_rd[l]) reads[l][coef_addr[l*CAW +: CAW]]++;
        if (err_o) fail("err_o");
        if (out_valid) begin
            int k;
            if (out_ch != SLW'(out_next)) fail($sformatf("frame %0d: output slot %0d, want %0d", out_frame, out_ch, out_next));
            if (out_next == 0 && cyc - t_last != lat_first(S, B))
                fail($sformatf("first output %0d cycles after the last input, want %0d", cyc - t_last, lat_first(S, B)));
            if (out_next > 0 && cyc != t_prev_out + 1) fail("output beats not contiguous");
            if (out_next == S - 1) begin
                if (cyc - t_last != lat_last(S, B))
                    fail($sformatf("last output %0d cycles after the last input, want %0d", cyc - t_last, lat_last(S, B)));
                if (cyc - t_last > POOL_BUDGET) fail("past the insert router's pool budget");
            end
            k = out_frame * S + out_next;
            if (out_frame < FRAMES) begin
                if (out_data !== vout[k])
                    fail($sformatf("frame %0d slot %0d: 0x%06h, model 0x%06h (in 0x%06h)", out_frame, out_next,
                                   out_data, vout[k], vin[k]));
                checked++;
            end
            t_prev_out = cyc;
            out_next++;
            if (out_next == S) begin out_next = 0; out_frame++; frames_seen++; end
        end
    end

    initial begin
        #10ms;
        $display("FAIL: tb_lib_svf_eq - timeout");
        $finish;
    end
endmodule
