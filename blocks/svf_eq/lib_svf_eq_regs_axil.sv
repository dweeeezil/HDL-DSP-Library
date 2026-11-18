// -----------------------------------------------------------------------------
// lib_svf_eq_regs_axil.sv
//
// The EQ's control-plane binding: one AXI4-Lite window whose coefficients
// are the block's, delivered through its two read ports (one per lane) on
// ONE bank, so both lanes always see the same bank. The library's generic
// parts:
//   axil_coef_window : AXI4-Lite slave, common header, WSTRB, store requests
//   coef_bank_ram    : shadow + two banks, COMMIT = copy, then swap on
//                      frame_i (wire it to the block's coef_swap); LANES = 6
//                      (a word = one section), PORTS = 2
// A coef_smooth on each port, between this binding and the block, is the
// platform's choice (the EQ's coefficients may be smoothed: the study).
//
// Register map (window-relative byte offsets, 32-bit accesses):
//   0x000  ID       RO  0x4551_5001  ("EQ", rev 1)
//   0x004  CONFIG   RO  [31:24] S (slots), [23:16] B (bands),
//                       [15:8] AF (a fraction bits), [7:0] MF (m fraction bits)
//   0x008  CTRL     W   bit0 = COMMIT; R bit0 = BUSY, bit1 = QUEUED
//   0x00C  COMMITS  RO  commits applied since aclk reset (wraps)
//   0x100  COEF[k]  RW  k = (slot * B + band) * 6 + j, at 0x100 + 4k;
//                       j = 0 a1, 1 a2, 2 a3, 3 m0, 4 m1, 5 m2; CW-bit
//                       signed, read back sign-extended
// S * B * 6 coefficients: 1,536 at 32 x 8, so the window is 8 KB
// (ADDR_WIDTH 13).
//
// Reset: every section flat (A1_FLAT .. A3_FLAT, m = 1, 0, 0), committed:
// the EQ passes everything unchanged before any software runs.
// -----------------------------------------------------------------------------
module lib_svf_eq_regs_axil
    import lib_svf_eq_pkg::*;
#(
    parameter int S          = 32,
    parameter int B          = 8,
    parameter int ADDR_WIDTH = 13,
    localparam int N_COEF = S * B * NC,
    localparam int CAW    = $clog2(S * B)
) (
    // ----- AXI4-Lite slave (aclk domain) -----
    input  logic                  aclk,
    input  logic                  aresetn,

    input  logic [ADDR_WIDTH-1:0] s_axi_awaddr,
    input  logic                  s_axi_awvalid,
    output logic                  s_axi_awready,
    input  logic [31:0]           s_axi_wdata,
    input  logic [3:0]            s_axi_wstrb,
    input  logic                  s_axi_wvalid,
    output logic                  s_axi_wready,
    output logic [1:0]            s_axi_bresp,
    output logic                  s_axi_bvalid,
    input  logic                  s_axi_bready,

    input  logic [ADDR_WIDTH-1:0] s_axi_araddr,
    input  logic                  s_axi_arvalid,
    output logic                  s_axi_arready,
    output logic [31:0]           s_axi_rdata,
    output logic [1:0]            s_axi_rresp,
    output logic                  s_axi_rvalid,
    input  logic                  s_axi_rready,

    // ----- the two read ports (mclk domain), to the block (or its smoothers) -----
    input  logic                  mclk,
    input  logic                  frame_i,       // the block's coef_swap
    input  logic [2*CAW-1:0]      coef_addr,
    output logic [2*NC*CW-1:0]    coef_data
);

    localparam logic [31:0] ID_VALUE     = 32'h4551_5001;   // "EQ", rev 1
    localparam logic [31:0] CONFIG_VALUE = {8'(S), 8'(B), 8'(AF), 8'(MF)};

    function automatic logic [N_COEF*CW-1:0] flat_bank();
        logic [N_COEF*CW-1:0] c = '0;
        for (int sec = 0; sec < S * B; sec++) begin
            c[(sec*NC + 0)*CW +: CW] = A1_FLAT;
            c[(sec*NC + 1)*CW +: CW] = A2_FLAT;
            c[(sec*NC + 2)*CW +: CW] = A3_FLAT;
            c[(sec*NC + 3)*CW +: CW] = M0_ONE;
        end
        return c;
    endfunction

    generate
        if (S > 255 || B > 255)
            $error("lib_svf_eq_regs_axil: S/B must fit CONFIG's bytes");
        if ('h100 + 4 * N_COEF > 2 ** ADDR_WIDTH)
            $error("lib_svf_eq_regs_axil: %0d coefficients do not fit a %0d-bit window", N_COEF, ADDR_WIDTH);
    endgenerate

    localparam int IW = $clog2(N_COEF);
    logic           st_valid, st_ready, st_we, st_rvalid;
    logic [IW-1:0]  st_idx;
    logic [CW-1:0]  st_wdata, st_rdata;
    logic           commit, busy, queued;
    logic [31:0]    commits;

    axil_coef_window #(
        .N_COEF (N_COEF), .COEF_WIDTH (CW), .ADDR_WIDTH (ADDR_WIDTH),
        .ID_VALUE (ID_VALUE), .CONFIG_VALUE (CONFIG_VALUE)
    ) u_window (
        .aclk (aclk), .aresetn (aresetn),
        .s_axi_awaddr (s_axi_awaddr), .s_axi_awvalid (s_axi_awvalid),
        .s_axi_awready (s_axi_awready),
        .s_axi_wdata (s_axi_wdata), .s_axi_wstrb (s_axi_wstrb),
        .s_axi_wvalid (s_axi_wvalid), .s_axi_wready (s_axi_wready),
        .s_axi_bresp (s_axi_bresp), .s_axi_bvalid (s_axi_bvalid),
        .s_axi_bready (s_axi_bready),
        .s_axi_araddr (s_axi_araddr), .s_axi_arvalid (s_axi_arvalid),
        .s_axi_arready (s_axi_arready),
        .s_axi_rdata (s_axi_rdata), .s_axi_rresp (s_axi_rresp),
        .s_axi_rvalid (s_axi_rvalid), .s_axi_rready (s_axi_rready),
        .st_valid (st_valid), .st_ready (st_ready), .st_we (st_we),
        .st_idx (st_idx), .st_wdata (st_wdata),
        .st_rvalid (st_rvalid), .st_rdata (st_rdata),
        .commit (commit), .busy (busy), .queued (queued), .commits (commits)
    );

    coef_bank_ram #(
        .W (CW), .N_ROWS (N_COEF), .ROW_LEN (1), .LANES (NC), .PORTS (2),
        .RESET_COEFS (flat_bank())
    ) u_bank (
        .aclk (aclk), .aresetn (aresetn),
        .st_valid (st_valid), .st_ready (st_ready), .st_we (st_we),
        .st_idx (st_idx), .st_wdata (st_wdata),
        .st_rvalid (st_rvalid), .st_rdata (st_rdata),
        .commit (commit), .busy (busy), .queued (queued), .commits (commits),
        .mclk (mclk), .frame_i (frame_i),
        .rd_addr (coef_addr), .rd_data (coef_data)
    );

endmodule
