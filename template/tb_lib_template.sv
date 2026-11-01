// -----------------------------------------------------------------------------
// tb_lib_template.sv
//
// The template block's TB, and the TB pattern every block copies
// (docs/writing_a_block.md).
//
// Part 1, the block (lib_template) at three sizes (N 1, 5 with gaps between
// beats, 20), its bank a coef_flat_reader with LATCH swapping on the block's
// coef_swap (as a platform wires coef_bank_ram), new random gains (the
// extremes over-represented) and samples every frame:
//   - every output beat bit-exact against a 64-bit model, LAT cycles after
//     its input beat, the frame using one whole bank (the one presented in
//     the frame before: the swap is on the frame's last beat);
//   - coef_rd: exactly N real reads per frame;
//   - the output stream obeys the stream contract (pcm_stream_monitor,
//     SPANS: frames FRAME cycles apart, first/last beats at their stated
//     cycles).
// Part 2, the binding (lib_template_regs_axil, N 5) driving the block across
// two unrelated clocks (aclk 100 MHz, mclk ~12.288 MHz) through an AXI4-Lite
// master BFM: ID, CONFIG, the reset bank (unity: output = input), shadow
// writes not reaching the block before COMMIT, COMMIT applying the whole
// bank, COMMITS counting, a negative gain read back sign-extended.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tmpl_harness
    import lib_template_pkg::*;
#(
    parameter int N      = 5,
    parameter bit GAPS   = 0,
    parameter int FRAMES = 40,
    localparam int CW = (N > 1) ? $clog2(N) : 1
) (
    input  logic mclk,
    input  logic rst_n,
    input  logic frame,
    input  int   cyc,
    output int   errors,
    output int   checked,
    output bit   done
);
    localparam int SW = 24, GW = 18, GF = 16, FRAME = 256;

    logic          iv = 0;  logic [CW-1:0] ic = '0;  logic [SW-1:0] id = '0;
    logic          ov;      logic [CW-1:0] oc;       logic [SW-1:0] od;
    logic [CW-1:0] ca;  logic crd, cswap;  logic [GW-1:0] cd;
    logic [N*GW-1:0] gains = '0;

    lib_template #(.N (N), .SW (SW), .GW (GW), .GF (GF)) dut (
        .mclk, .rst_n, .in_valid (iv), .in_ch (ic), .in_data (id),
        .coef_addr (ca), .coef_rd (crd), .coef_swap (cswap), .coef_data (cd),
        .out_valid (ov), .out_ch (oc), .out_data (od));
    coef_flat_reader #(.W (GW), .N_ROWS (N), .ROW_LEN (1), .LANES (1), .LATCH (1)) u_bank (
        .mclk, .frame_i (cswap), .coefs_flat (gains), .rd_addr (ca), .rd_data (cd));

    // the input schedule: one beat per channel, from cycle 2, with a fixed
    // pattern of gaps (the same every frame: a fixed schedule)
    function automatic int beat_at(input int c);
        int t = 2;
        for (int j = 0; j < c; j++) t += 1 + (GAPS ? (j * 7 + 3) % 4 : 0);
        return t;
    endfunction
    localparam int LAST_AT = beat_at(N - 1);

    int mon_err, mon_frames;
    pcm_stream_monitor #(.N (N), .FIRST_BEAT (2 + LAT), .LAST_BEAT (LAST_AT + LAT),
                         .CONTIGUOUS (!GAPS), .SPANS (1'b1), .FRAME (FRAME), .NAME ("template out")) u_mon (
        .clk (mclk), .rst_n, .frame_i (frame), .s_valid (ov), .s_ch (oc),
        .errors (mon_err), .frames (mon_frames));

    function automatic logic [GW-1:0] rgain();
        case ($urandom % 8)
            0: return 18'h1FFFF;    // most positive
            1: return 18'h20000;    // most negative
            2: return 18'h10000;    // unity
            3: return 18'h00000;
            default: return GW'($urandom);
        endcase
    endfunction
    function automatic logic [SW-1:0] rsamp();
        case ($urandom % 6)
            0: return 24'h7FFFFF;
            1: return 24'h800000;
            default: return SW'($urandom);
        endcase
    endfunction
    function automatic logic [SW-1:0] model(input logic [SW-1:0] x, input logic [GW-1:0] g);
        longint v;
        v = (longint'($signed(x)) * longint'($signed(g))) >>> GF;
        if (v >  64'sd8388607) v =  64'sd8388607;
        if (v < -64'sd8388608) v = -64'sd8388608;
        return v[SW-1:0];
    endfunction

    // stimulus: new gains in cycle 0 (and before the first frame), beats on schedule
    always @(negedge mclk) begin
        iv = 0;
        if (cyc < 0 || cyc == 0)
            for (int c = 0; c < N; c++) gains[c*GW +: GW] = rgain();
        for (int c = 0; c < N; c++)
            if (cyc == beat_at(c)) begin iv = 1; ic = CW'(c); id = rsamp(); end
    end

    // model: the bank in use, copied where the contract says the bank swaps
    // (the frame's last input beat, after its read), NOT on the block's own
    // coef_swap: a block that swaps elsewhere must show up as wrong output,
    // not be followed by the model. Expected output beats in order.
    logic [GW-1:0] bank [N];
    logic [SW-1:0] exp_q [$];
    int err = 0, reads = 0;
    always @(posedge mclk) begin
        if (rst_n) begin
            if (iv) exp_q.push_back(model(id, bank[ic]));
            if (crd) reads++;
            if (iv && ic == CW'(N - 1)) begin
                for (int c = 0; c < N; c++) bank[c] = gains[c*GW +: GW];
                if (reads != N) begin
                    err++;
                    if (err < 8) $display("[%0t] template N %0d: %0d real reads in a frame, not %0d", $time, N, reads, N);
                end
                reads = 0;
            end
            if (ov) begin
                logic [SW-1:0] w;
                w = exp_q.pop_front();
                if (od !== w) begin
                    err++;
                    if (err < 8) $display("[%0t] template N %0d: ch%0d = %06h, model %06h", $time, N, oc, od, w);
                end
                if (oc == CW'(N - 1)) checked++;
            end
        end
    end
    initial begin
        // the bank's first load (LATCH) is the vector at the first edge: the TB's
        // first gains, set before it
        checked = 0; done = 0;
        @(posedge mclk);
        for (int c = 0; c < N; c++) bank[c] = gains[c*GW +: GW];
        wait (checked == FRAMES);
        done = 1;
    end
    assign errors = err + mon_err + ((done && mon_frames < FRAMES) ? 1 : 0);
endmodule


module tb_lib_template;
    // ----- Part 1 -----
    logic mclk = 0;
    always #40.69 mclk = ~mclk;          // ~12.288 MHz
    logic rst_n = 0, frame = 0;
    int   cyc = -1, ctr = 0;
    always @(posedge mclk) begin
        if (rst_n) begin
            ctr   <= (ctr == 255) ? 0 : ctr + 1;
            frame <= (ctr == 255);
            cyc   <= frame ? 0 : (cyc >= 0 ? cyc + 1 : -1);
        end
    end
    int e [3], k [3];  bit d [3];
    tmpl_harness #(.N (1))               h0 (.mclk, .rst_n, .frame, .cyc, .errors (e[0]), .checked (k[0]), .done (d[0]));
    tmpl_harness #(.N (5), .GAPS (1'b1)) h1 (.mclk, .rst_n, .frame, .cyc, .errors (e[1]), .checked (k[1]), .done (d[1]));
    tmpl_harness #(.N (20))              h2 (.mclk, .rst_n, .frame, .cyc, .errors (e[2]), .checked (k[2]), .done (d[2]));

    // ----- Part 2: the binding over AXI4-Lite -----
    localparam int N = 5, GW = 18, GF = 16, SW = 24, CW = $clog2(N);
    logic aclk = 0, aresetn = 0;
    always #5 aclk = ~aclk;              // 100 MHz, unrelated to mclk

    logic [11:0] awaddr, araddr;  logic awvalid = 0, wvalid = 0, bready = 0, arvalid = 0, rready = 0;
    logic [31:0] wdata, rdata;    logic [3:0] wstrb;
    logic awready, wready, bvalid, arready, rvalid;  logic [1:0] bresp, rresp;
    logic          b_iv = 0;  logic [CW-1:0] b_ic = '0;  logic [SW-1:0] b_id = '0;
    logic          b_ov;      logic [CW-1:0] b_oc;       logic [SW-1:0] b_od;
    logic [CW-1:0] b_ca;  logic b_rd, b_swap;  logic [GW-1:0] b_cd;
    localparam logic [N*GW-1:0] UNITY = {N{18'h10000}};

    lib_template_regs_axil #(.N (N), .GAIN_WIDTH (GW), .GAIN_FRAC (GF), .ADDR_WIDTH (12),
                             .RESET_GAINS (UNITY)) u_regs (
        .aclk, .aresetn,
        .s_axi_awaddr (awaddr), .s_axi_awvalid (awvalid), .s_axi_awready (awready),
        .s_axi_wdata (wdata), .s_axi_wstrb (wstrb), .s_axi_wvalid (wvalid), .s_axi_wready (wready),
        .s_axi_bresp (bresp), .s_axi_bvalid (bvalid), .s_axi_bready (bready),
        .s_axi_araddr (araddr), .s_axi_arvalid (arvalid), .s_axi_arready (arready),
        .s_axi_rdata (rdata), .s_axi_rresp (rresp), .s_axi_rvalid (rvalid), .s_axi_rready (rready),
        .mclk, .frame_i (b_swap), .coef_addr (b_ca), .coef_data (b_cd));
    lib_template #(.N (N), .SW (SW), .GW (GW), .GF (GF)) u_blk (
        .mclk, .rst_n, .in_valid (b_iv), .in_ch (b_ic), .in_data (b_id),
        .coef_addr (b_ca), .coef_rd (b_rd), .coef_swap (b_swap), .coef_data (b_cd),
        .out_valid (b_ov), .out_ch (b_oc), .out_data (b_od));

    // a constant sample per channel, a frame of beats every 256 cycles
    function automatic logic [SW-1:0] samp(input int c); return SW'(24'h100000 + c * 24'h011000); endfunction
    always @(negedge mclk) begin
        b_iv = 0;
        if (cyc >= 2 && cyc < 2 + N) begin b_iv = 1; b_ic = CW'(cyc - 2); b_id = samp(cyc - 2); end
    end
    logic [SW-1:0] last_out [N];
    always @(posedge mclk) if (b_ov) last_out[b_oc] = b_od;

    int errors2 = 0;
    task automatic check(input string what, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $display("  FAIL %s: got 0x%08h, expected 0x%08h", what, got, exp);
            errors2++;
        end
    endtask
    // AXI4-Lite master BFM (as FPGAmixer's tb_matrix_regs / tb_gain_regs)
    task automatic axi_write(input logic [11:0] a, input logic [31:0] dd);
        @(posedge aclk);
        awaddr <= a; awvalid <= 1; wdata <= dd; wstrb <= 4'hF; wvalid <= 1; bready <= 1;
        do @(posedge aclk); while (!(awready && wready));
        awvalid <= 0; wvalid <= 0;
        while (!bvalid) @(posedge aclk);
        if (bresp !== 2'b00) begin $display("  FAIL bresp=%b", bresp); errors2++; end
        @(posedge aclk);
        bready <= 0;
    endtask
    task automatic axi_read(input logic [11:0] a, output logic [31:0] dd);
        @(posedge aclk);
        araddr <= a; arvalid <= 1; rready <= 1;
        do @(posedge aclk); while (!arready);
        arvalid <= 0;
        while (!rvalid) @(posedge aclk);
        dd = rdata;
        @(posedge aclk);
        rready <= 0;
    endtask
    task automatic wait_idle();
        logic [31:0] c;
        int guard = 0;
        do begin axi_read(12'h008, c); guard++; end while (c[1:0] != 2'b00 && guard < 1000);
        if (guard >= 1000) begin $display("  FAIL commit never completed"); errors2++; end
    endtask
    task automatic outputs_are(input logic [GW-1:0] g [N], input string tag);
        repeat (3) @(posedge frame);
        @(negedge mclk);
        for (int c = 0; c < N; c++) begin
            longint v;
            logic [SW-1:0] w;
            v = (longint'($signed(samp(c))) * longint'($signed(g[c]))) >>> GF;
            if (v >  64'sd8388607) v =  64'sd8388607;
            if (v < -64'sd8388608) v = -64'sd8388608;
            w = v[SW-1:0];                       // both sides as 24-bit patterns
            check($sformatf("%s out ch%0d", tag, c), 32'(last_out[c]), 32'(w));
        end
    endtask

    task automatic part2();
        logic [31:0] r;
        logic [GW-1:0] g [N], unity [N];
        for (int c = 0; c < N; c++) unity[c] = 18'h10000;
        axi_read(12'h000, r); check("ID", r, 32'h5450_5001);
        axi_read(12'h004, r); check("CONFIG", r, {8'(N), 8'd0, 8'(GW), 8'(GF)});
        wait_idle();
        for (int c = 0; c < N; c++) begin
            axi_read(12'h100 + 12'(4*c), r); check($sformatf("reset gain %0d", c), r, 32'h0001_0000);
        end
        outputs_are(unity, "reset (unity)");
        // shadow writes don't reach the block before COMMIT
        g[0] = 18'h08000; g[1] = 18'h30000; g[2] = 18'h00000; g[3] = 18'h1FFFF; g[4] = 18'h04000;
        for (int c = 0; c < N; c++) axi_write(12'h100 + 12'(4*c), 32'(g[c]));
        outputs_are(unity, "before COMMIT");
        axi_read(12'h104, r); check("gain 1 = -1.0 read back sign-extended", r, 32'hFFFF_0000);
        axi_write(12'h008, 32'h1);
        wait_idle();
        axi_read(12'h00C, r); check("COMMITS", r, 32'd1);
        outputs_are(g, "after COMMIT");
    endtask

    initial begin
        int total;
        repeat (5) @(posedge mclk);
        rst_n = 1; aresetn = 1;
        part2();
        wait (d[0] && d[1] && d[2]);
        repeat (2) @(posedge mclk);
        $display("  block N  1:         %0d frames, %0d errors", k[0], e[0]);
        $display("  block N  5 (gaps):  %0d frames, %0d errors", k[1], e[1]);
        $display("  block N 20:         %0d frames, %0d errors", k[2], e[2]);
        $display("  binding (N 5):      %0d errors", errors2);
        total = e[0] + e[1] + e[2] + errors2;
        if (total == 0) $display("PASS: tb_lib_template");
        else            $display("FAIL: tb_lib_template - %0d errors", total);
        $finish;
    end
    initial begin
        #200ms;
        $display("FAIL: tb_lib_template TIMEOUT");
        $finish;
    end
endmodule
