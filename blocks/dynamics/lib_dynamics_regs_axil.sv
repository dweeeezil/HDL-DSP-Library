// -----------------------------------------------------------------------------
// lib_dynamics_regs_axil.sv
//
// The dynamics block's control-plane binding: one AXI4-Lite window whose
// coefficients are the block's, delivered through its one read port. The
// library's generic parts:
//   axil_coef_window : AXI4-Lite slave, common header, WSTRB, store requests
//   coef_bank_ram    : shadow + two banks, COMMIT = copy, then swap on
//                      frame_i (wire it to the block's coef_swap); LANES = NL
//                      (a word = one entry of a slot)
// A coef_smooth on the port, between this binding and the block, is the
// platform's choice; it takes NOSMOOTH = lib_dynamics_pkg::NOSMOOTH_LANES.
// The meters (the block's mtr_* stream) are not in this window: the platform
// reads them its own way (e.g. a status window), as it does the level meters.
//
// Register map (window-relative byte offsets, 32-bit accesses):
//   0x000  ID       RO  0x4459_5001  ("DY", rev 1)
//   0x004  CONFIG   RO  [31:24] S (slots), [23:16] NL (lanes per entry),
//                       [15:8] LF (level fraction bits), [7:0] SF (slope fraction bits)
//   0x008  CTRL     W   bit0 = COMMIT; R bit0 = BUSY, bit1 = QUEUED
//   0x00C  COMMITS  RO  commits applied since aclk reset (wraps)
//   0x100  COEF[k]  RW  k = (2 * slot + entry) * NL + lane, at 0x100 + 4k
//                       (lib_dynamics_pkg: entry A = 0, B = 1, the lanes);
//                       CW-bit, read back sign-extended
// 2 * S * NL coefficients: 704 at 32 slots, so the window is 4 KB
// (ADDR_WIDTH 12).
//
// Reset: every word 0, committed: every slot the identity, so the block
// passes everything unchanged before any software runs.
// -----------------------------------------------------------------------------
module lib_dynamics_regs_axil
    import lib_dynamics_pkg::*;
#(
    parameter int S          = 32,
    parameter int ADDR_WIDTH = 12,
    localparam int N_COEF = 2 * S * NL,
    localparam int CAW    = ((S > 1) ? $clog2(S) : 1) + 1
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

    // ----- the read port (mclk domain), to the block (or its smoother) -----
    input  logic                  mclk,
    input  logic                  frame_i,       // the block's coef_swap
    input  logic [CAW-1:0]        coef_addr,
    output logic [NL*CW-1:0]      coef_data
);

    localparam logic [31:0] ID_VALUE     = 32'h4459_5001;   // "DY", rev 1
    localparam logic [31:0] CONFIG_VALUE = {8'(S), 8'(NL), 8'(LF), 8'(SF)};

    generate
        if (S > 255)
            $error("lib_dynamics_regs_axil: S must fit CONFIG's byte");
        if ('h100 + 4 * N_COEF > 2 ** ADDR_WIDTH)
            $error("lib_dynamics_regs_axil: %0d coefficients do not fit a %0d-bit window", N_COEF, ADDR_WIDTH);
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
        .W (CW), .N_ROWS (N_COEF), .ROW_LEN (1), .LANES (NL), .PORTS (1)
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
