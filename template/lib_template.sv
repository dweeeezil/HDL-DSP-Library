// -----------------------------------------------------------------------------
// lib_template.sv
//
// THE TEMPLATE BLOCK (HDL-DSP-Library, decision HD5). Copy this file, its
// package, its register binding and its TB to start a block; keep the
// sections of this header and fill them in (docs/writing_a_block.md).
// As an example it is a per-channel gain:
//
// ----- Function -----
//   y[c] = saturate( x[c] * GAIN[c] >>> GF )      per channel c, per frame
// Signed SW-bit samples, signed Q(GW-GF).GF gains (18/16: 0x10000 = 1.0),
// the exact product shifted arithmetically (toward -inf), saturated once.
//
// ----- Streams (docs/stream_contract.md) -----
// In and out: channels 0 .. N-1, ascending, once per frame; channel 0 marks
// a frame; a frame may cross strobes; frames FRAME cycles apart. The output
// keeps the input's order, gaps and timing, LAT cycles later.
//
// ----- Coefficients (docs/coefficient_contract.md) -----
// One read port: coef_addr -> coef_data one cycle later. Layout: word c =
// channel c's gain (a bank of N rows x 1, one lane).
//   coef_rd   : high in the cycle of a real read; each word exactly once per
//               frame (here: the input beat). A coef_smooth on the port
//               steps only on it.
//   coef_swap : where the bank may swap (wire it to the bank's frame_i): the
//               read in that cycle still sees the old bank, every later read
//               the new. Here: the input's last beat, so the next frame's
//               channel 0 gets the new bank.
//   smoothing : gains interpolate safely: a coef_smooth may sit on the port.
//               (A block whose coefficients can't be interpolated, e.g. a
//               filter whose intermediate coefficients are unstable, says
//               "crossfade" here instead: decision LF4.)
//
// ----- Timing (lib_template_pkg) -----
//   output beat = input beat + LAT (3)
//   occupancy   = the input's span + LAT; fits() always, for a per-beat block
//
// ----- Resources -----
//   one multiplier (a DSP48E2 at 24 x 18), N-independent; a few registers.
// -----------------------------------------------------------------------------
module lib_template
    import lib_template_pkg::*;
#(
    parameter int N  = 4,      // channels
    parameter int SW = 24,     // sample width
    parameter int GW = 18,     // gain width
    parameter int GF = 16,     // gain fraction bits
    localparam int CW = (N > 1) ? $clog2(N) : 1
) (
    input  logic          mclk,
    input  logic          rst_n,

    // ----- input stream -----
    input  logic          in_valid,
    input  logic [CW-1:0] in_ch,
    input  logic [SW-1:0] in_data,

    // ----- coefficient read port -----
    output logic [CW-1:0] coef_addr,
    output logic          coef_rd,
    output logic          coef_swap,
    input  logic [GW-1:0] coef_data,

    // ----- output stream -----
    output logic          out_valid,
    output logic [CW-1:0] out_ch,
    output logic [SW-1:0] out_data
);

    generate
        if (N < 1)
            $error("lib_template: N = %0d", N);
        if (SW + GW > 45 || SW > 27 || GW > 18)
            $error("lib_template: %0d x %0d bits is not one DSP48E2 multiply", SW, GW);
    endgenerate

    localparam logic signed [SW+GW-1:0] SAT_MAX =  (SW+GW)'((longint'(1) <<< (SW-1)) - 1);
    localparam logic signed [SW+GW-1:0] SAT_MIN = -(SW+GW)'(longint'(1) <<< (SW-1));

    // ----- coefficients -----
    assign coef_addr = in_ch;                               // read in the beat's cycle
    assign coef_rd   = in_valid;                            // one per channel per frame
    assign coef_swap = in_valid && (in_ch == CW'(N - 1));   // the frame's last read

    // ----- pipeline (cycle b = the input beat's cycle) -----
    //   b+1  beat registered; coef_data(ch) arrives
    //   b+2  product
    //   b+3  saturated output beat
    logic          v1, v2;
    logic [CW-1:0] c1, c2;
    logic signed [SW-1:0]    d1;
    logic signed [SW+GW-1:0] p2;

    always_ff @(posedge mclk or negedge rst_n) begin
        if (!rst_n) begin
            v1 <= 1'b0; v2 <= 1'b0; out_valid <= 1'b0;
            c1 <= '0;   c2 <= '0;   out_ch    <= '0;
        end else begin
            v1 <= in_valid;  c1 <= in_ch;
            v2 <= v1;        c2 <= c1;
            out_valid <= v2; out_ch <= c2;
        end
    end

    always_ff @(posedge mclk) begin
        logic signed [SW+GW-1:0] q;
        d1 <= $signed(in_data);
        p2 <= d1 * $signed(coef_data);
        q = p2 >>> GF;
        out_data <= (q > SAT_MAX) ? SW'(SAT_MAX) : (q < SAT_MIN) ? SW'(SAT_MIN) : SW'(q);
    end

endmodule
