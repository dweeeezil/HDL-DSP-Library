// -----------------------------------------------------------------------------
// tb_coef_smooth.sv  (HDL-DSP-Library)
//
// coef_smooth alone, behind a coef_flat_reader with LATCH (a bank that swaps
// on a pulse), at four sizes (W 18; DEPTH x LANES x K = 20 x 1 x 3,
// 5 x 3 x 2, 1 x 1 x 1, 2 x 2 x 8). Reads come in sweeps (every word once,
// in a random order, with random idle cycles whose rd_en is low and whose
// address is random, so a non-read is seen as a read of a random word); the
// bank's targets change between sweeps, mostly after 1..4 sweeps, sometimes
// after a hold longer than the convergence bound; targets are random, the
// extremes, or a few LSBs from the last. Checked on every read:
//   - rd_data, one cycle after rd_addr, equals a bit-exact model;
//   - no overshoot: it moves toward the target and never past it
//     (independent of the model);
//   - exact arrival: after (W + 1) * 2^K reads of an unchanged target it IS
//     the target, and stays so;
//   - an idle cycle changes nothing (the model only steps on rd_en).
// The same smoother through real blocks (a gain stage, a matrix) is tested
// where those blocks live (FPGAmixer: tb_smooth_blocks).
// Written in FPGAmixer (library foundation LF2/LF3, 2026-10-26); moved here
// in step 3 (2026-10-31).
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

// ======================= Part A: the smoother alone ==========================
module smooth_unit #(
    parameter int W = 18, DEPTH = 20, LANES = 1, K = 3,
    parameter int PHASES = 40,           // target changes
    parameter logic [LANES-1:0] NOSMOOTH = '0,
    localparam int AW = (DEPTH > 1) ? $clog2(DEPTH) : 1
) (
    input  logic mclk,
    output int   errors,
    output int   reads,
    output int   arrivals,               // reads that found the target already reached after a long hold
    output bit   done
);
    localparam int  BOUND = (W + 1) << K;          // reads to reach a held target exactly
    localparam longint ONE = longint'(1) << K;

    logic [AW-1:0]        rd_addr = '0;
    logic                 rd_en = 0, swap = 0;
    logic [LANES*W-1:0]   rd_data, bk_data;
    logic [AW-1:0]        bk_addr;
    logic [DEPTH*LANES*W-1:0] flat = '0;           // word-major: index = t*LANES + l

    // the flat reader's layout is row-major over N_ROWS = DEPTH*LANES rows of
    // one coefficient: give it LANES = 1 rows and do the lane split here
    // instead, so word t lane l = flat[(t*LANES + l)*W]
    coef_flat_reader #(.W (LANES*W), .N_ROWS (DEPTH), .ROW_LEN (1), .LANES (1), .LATCH (1)) u_bank (
        .mclk, .frame_i (swap), .coefs_flat (flat), .rd_addr (bk_addr), .rd_data (bk_data));
    coef_smooth #(.W (W), .DEPTH (DEPTH), .LANES (LANES), .K (K), .NOSMOOTH (NOSMOOTH)) dut (
        .mclk, .rd_addr, .rd_en, .rd_data, .bk_addr, .bk_data);

    // ----- model -----
    longint cur   [DEPTH][LANES];                   // current values (K fraction bits)
    logic [W-1:0] bank [DEPTH][LANES];              // the bank in use
    logic [W-1:0] last_out [DEPTH][LANES];
    int           since [DEPTH][LANES];             // reads since the target changed
    int           err = 0;

    function automatic longint step(input longint c, input logic [W-1:0] t, input bit jump);
        longint tx, d;
        tx = longint'($signed(t)) <<< K;
        d  = tx - c;
        if (jump) return tx;                       // a NOSMOOTH lane: the target at once
        if (d > -ONE && d < ONE) return tx;
        return c + (d >>> K);
    endfunction
    int jumps = 0;                                 // NOSMOOTH lanes that changed by more than a step
    function automatic longint sw(input logic [W-1:0] v); return longint'($signed(v)); endfunction

    // what each edge's read expects in the next cycle
    bit           exp_v = 0;
    int           exp_t;
    logic [W-1:0] exp_d [LANES];
    logic [W-1:0] exp_tgt [LANES];

    always @(posedge mclk) begin
        // the read issued in the cycle ending here (and the bank as it was)
        exp_v = rd_en;
        if (rd_en) begin
            exp_t = int'(rd_addr);
            for (int l = 0; l < LANES; l++) begin
                longint n;
                n = step(cur[exp_t][l], bank[exp_t][l], NOSMOOTH[l]);
                if (NOSMOOTH[l] && n != cur[exp_t][l] && (n - cur[exp_t][l] >= ONE * 4 || cur[exp_t][l] - n >= ONE * 4))
                    jumps++;
                cur[exp_t][l] = n;
                exp_d[l]   = W'(n >>> K);
                exp_tgt[l] = bank[exp_t][l];
            end
        end
        // the bank swaps on this edge, after the read (a read in the swap cycle sees the old)
        if (swap)
            for (int t = 0; t < DEPTH; t++)
                for (int l = 0; l < LANES; l++) begin
                    if (flat[(t*LANES + l)*W +: W] != bank[t][l]) since[t][l] = 0;
                    bank[t][l] = flat[(t*LANES + l)*W +: W];
                end
    end

    always @(negedge mclk) begin
        if (exp_v) begin
            reads++;
            for (int l = 0; l < LANES; l++) begin
                logic [W-1:0] got, prv, tg;
                got = rd_data[l*W +: W]; prv = last_out[exp_t][l]; tg = exp_tgt[l];
                if (got !== exp_d[l]) begin
                    err++;
                    if (err < 8) $display("[%0t] smooth %0dx%0dx%0d: word %0d lane %0d = %h, model %h",
                                          $time, DEPTH, LANES, K, exp_t, l, got, exp_d[l]);
                end
                // no overshoot, toward the target (independent of the model)
                if ((sw(prv) <= sw(tg) && (sw(got) < sw(prv) || sw(got) > sw(tg))) ||
                    (sw(prv) >  sw(tg) && (sw(got) > sw(prv) || sw(got) < sw(tg)))) begin
                    err++;
                    if (err < 8) $display("[%0t] smooth %0dx%0dx%0d: word %0d lane %0d went %h -> %h, target %h",
                                          $time, DEPTH, LANES, K, exp_t, l, prv, got, tg);
                end
                since[exp_t][l]++;
                if (since[exp_t][l] >= BOUND) begin
                    if (got !== tg) begin
                        err++;
                        if (err < 8) $display("[%0t] smooth %0dx%0dx%0d: word %0d lane %0d = %h after %0d reads, target %h",
                                              $time, DEPTH, LANES, K, exp_t, l, got, since[exp_t][l], tg);
                    end else
                        arrivals++;
                end
                last_out[exp_t][l] = got;
            end
        end
    end

    // ----- stimulus -----
    function automatic logic [W-1:0] rtarget(input logic [W-1:0] prev);
        case ($urandom % 6)
            0: return {1'b0, {(W-1){1'b1}}};           // most positive
            1: return {1'b1, {(W-1){1'b0}}};           // most negative
            2: return prev + W'(int'($urandom % 11) - 5);   // a few LSBs away
            3: return '0;
            default: return W'($urandom);
        endcase
    endfunction

    task automatic idle(input int n);
        repeat (n) begin
            @(negedge mclk);
            rd_en = 0; rd_addr = AW'($urandom % DEPTH);
        end
    endtask

    task automatic sweep();
        int perm [DEPTH];
        int j, x;
        for (int t = 0; t < DEPTH; t++) perm[t] = t;
        for (int t = DEPTH - 1; t > 0; t--) begin
            j = $urandom % (t + 1); x = perm[t]; perm[t] = perm[j]; perm[j] = x;
        end
        for (int t = 0; t < DEPTH; t++) begin
            @(negedge mclk);
            rd_en = 1; rd_addr = AW'(perm[t]);
            if ($urandom % 3 == 0) idle(1 + $urandom % 2);
        end
        idle(2);                                         // no back-to-back read of a word
    endtask

    initial begin
        reads = 0; arrivals = 0; done = 0;
        for (int t = 0; t < DEPTH; t++)
            for (int l = 0; l < LANES; l++) begin
                cur[t][l] = 0; bank[t][l] = '0; last_out[t][l] = '0; since[t][l] = 0;
            end
        repeat (3) @(negedge mclk);
        for (int ph = 0; ph < PHASES; ph++) begin
            int hold;
            // new targets, then a swap pulse in an idle cycle
            for (int t = 0; t < DEPTH; t++)
                for (int l = 0; l < LANES; l++)
                    flat[(t*LANES + l)*W +: W] = rtarget(flat[(t*LANES + l)*W +: W]);
            @(negedge mclk); rd_en = 0; swap = 1;
            @(negedge mclk); swap = 0;
            hold = (ph % 5 == 4) ? BOUND + 3 : 1 + $urandom % 4;
            repeat (hold) sweep();
        end
        done = 1;
    end

    // the exact-arrival check must have run, and a NOSMOOTH lane must have jumped
    assign errors = err + ((done && arrivals == 0) ? 1 : 0) + ((done && NOSMOOTH != '0 && jumps == 0) ? 1 : 0);
endmodule



module tb_coef_smooth;
    logic mclk = 0;
    always #5 mclk = ~mclk;

    int ea [5], ra [5], aa [5];
    bit da [5];
    smooth_unit #(.DEPTH (20), .LANES (1), .K (3))                u_a0 (.mclk, .errors (ea[0]), .reads (ra[0]), .arrivals (aa[0]), .done (da[0]));
    smooth_unit #(.DEPTH (5),  .LANES (3), .K (2))                u_a1 (.mclk, .errors (ea[1]), .reads (ra[1]), .arrivals (aa[1]), .done (da[1]));
    smooth_unit #(.DEPTH (1),  .LANES (1), .K (1))                u_a2 (.mclk, .errors (ea[2]), .reads (ra[2]), .arrivals (aa[2]), .done (da[2]));
    smooth_unit #(.DEPTH (2),  .LANES (2), .K (8), .PHASES (10))  u_a3 (.mclk, .errors (ea[3]), .reads (ra[3]), .arrivals (aa[3]), .done (da[3]));
    // NOSMOOTH (the dynamics block): lanes 1 and 3 pass through, 0 and 2 glide
    smooth_unit #(.DEPTH (6),  .LANES (4), .K (4), .NOSMOOTH (4'b1010))
                                                                  u_a4 (.mclk, .errors (ea[4]), .reads (ra[4]), .arrivals (aa[4]), .done (da[4]));

    initial begin
        int total;
        wait (da[0] && da[1] && da[2] && da[3] && da[4]);
        repeat (4) @(posedge mclk);
        $display("  20 words x 1 lane, K 3: %0d reads, %0d checked at the bound, %0d errors", ra[0], aa[0], ea[0]);
        $display("   5 words x 3 lanes, K 2: %0d reads, %0d checked at the bound, %0d errors", ra[1], aa[1], ea[1]);
        $display("   1 word  x 1 lane, K 1: %0d reads, %0d checked at the bound, %0d errors", ra[2], aa[2], ea[2]);
        $display("   2 words x 2 lanes, K 8: %0d reads, %0d checked at the bound, %0d errors", ra[3], aa[3], ea[3]);
        $display("   6 words x 4 lanes, K 4, NOSMOOTH 1010: %0d reads, %0d checked at the bound, %0d jumps, %0d errors",
                 ra[4], aa[4], u_a4.jumps, ea[4]);
        total = ea[0] + ea[1] + ea[2] + ea[3] + ea[4];
        if (total == 0) $display("PASS: tb_coef_smooth");
        else            $display("FAIL: tb_coef_smooth - %0d errors", total);
        $finish;
    end

    initial begin
        #200ms;
        $display("FAIL: tb_coef_smooth TIMEOUT");
        $finish;
    end
endmodule
