//==============================================================================
// File        : lpddr4_wdp_top.sv
// Block       : LPDDR4 PHY Write Datapath — Per-Lane + 4-Lane Top-Level
//
// Modules defined in this file:
//   1. lpddr4_wdp_lane    Complete single byte-lane write datapath
//   2. lpddr4_wdp_top     4-lane top with APB, JTAG, DFI, 4× lanes
//
// ────────────────────────────────────────────────────────────────────────────
// Per-lane write signal chain  (DFI → DRAM pad)
// ────────────────────────────────────────────────────────────────────────────
//
//  clk_dfi domain ──────────────────────────────────────────────────────────►
//
//  dfi_wrdata_en ──►[DFI Timing Engine]── fifo_wen ─────────────────────────►
//  dfi_wdata[31:0]─►(WL/2 pipeline)  ─── fifo_wdata ────────────────────────►
//  dfi_wmask[3:0] ─►                 ─── fifo_wmask ────────────────────────►
//                                    ─── tx_start ──┐
//                                                   │ toggle-pulse CDC
//                                                   ▼  (clk_2x)
//  clk_2x domain ───────────────────────────────────────────────────────────►
//
//                                    tx_req_2x ──►[DQS Generator FSM]
//                                                  │ IDLE→PRE→BURST→POST→TRI
//  [Async FIFO] ──(clk_2x read)──►  fifo_rdata ──►[4:1 DDR Serializer]
//                                                  │ dq_ser[7:0], dm_ser
//                                                  ▼
//                                    [TX DQ Delay ×8]  per-bit 0–630 ps
//                                    [TX DQS Delay]    DQS 0–1016 ps (WL)
//                                                  ▼
//                                    [TX Output Drivers]  DQ/DQS/DM + OE
//                                                  ▼
//                                            DRAM pads
//
// ────────────────────────────────────────────────────────────────────────────
// Configuration priority:  JTAG tap_wr  >  APB registers  >  training_cfg
//
// Clocks assumed external (from PLL):
//   clk_2x  : 2133 MHz full-rate core clock
//   clk_dfi : 1066 MHz DFI half-rate clock
//
// Other assumed external blocks:
//   ZQ calibration  : sets pad drive strength / termination
//   Init controller : lpddr4_phy_init_top writes training results via APB
//==============================================================================
`include "01_lpddr4_wdp_pkg.sv"

//==============================================================================
// 1. lpddr4_wdp_lane
//    Complete single byte-lane write datapath.
//    All signals crossing from clk_dfi to clk_2x use explicit CDC.
//==============================================================================
module lpddr4_wdp_lane
  import lpddr4_wdp_pkg::*;
#(parameter int LANE_IDX = 0)
(
  //── Clocks / reset ──────────────────────────────────────────────────────────
  input  logic              clk_2x,
  input  logic              clk_dfi,
  input  logic              rst_n,

  //── DFI write data (lane slice, already extracted at top) ──────────────────
  input  logic [N_BITS*N_PHASES-1:0] dfi_wdata,    // {P3,P2,P1,P0} × 8 bits
  input  logic [N_PHASES-1:0]        dfi_wmask,    // DM per DFI phase
  input  logic                       dfi_wrdata_en,

  //── Lane configuration (clk_dfi) ────────────────────────────────────────────
  input  tx_lane_cfg_t      cfg,

  //── JTAG debug overrides (clk_2x, already CDC'd at top) ─────────────────────
  input  logic              jtag_force_en,   // override DQS FSM
  input  logic              jtag_force_dqs,  // forced DQS value

  //── Pad-side outputs (registered, clk_2x) ───────────────────────────────────
  output logic [N_BITS-1:0] dq_pad_out,
  output logic [N_BITS-1:0] dq_pad_oe,
  output logic              dqs_p_pad_out,
  output logic              dqs_n_pad_out,
  output logic              dqs_pad_oe,
  output logic              dm_pad_out,
  output logic              dm_pad_oe,

  //── Status (clk_dfi) ────────────────────────────────────────────────────────
  output tx_state_t         tx_state,
  output logic              lane_active,
  output logic              fifo_overflow,
  output logic              fifo_underflow,
  output logic [3:0]        fifo_fill,
  output logic              underrun
);

  //── Stage 1: DFI timing engine ──────────────────────────────────────────────
  logic [N_BITS*N_PHASES-1:0] fifo_wdata_dfi;
  logic [N_PHASES-1:0]        fifo_wmask_dfi;
  logic                       fifo_wen;
  logic                       tx_start_dfi;   // 1-cycle pulse, clk_dfi

  lpddr4_wdp_dfi u_dfi (
    .clk_dfi(clk_dfi), .rst_n(rst_n),
    .dfi_wrdata_en(dfi_wrdata_en),
    .dfi_wdata(dfi_wdata),
    .dfi_wmask(dfi_wmask),
    .cfg_wl(cfg.wl), .cfg_tx_en(1'b1),
    .fifo_wdata(fifo_wdata_dfi),
    .fifo_wmask(fifo_wmask_dfi),
    .fifo_wen(fifo_wen),
    .tx_start(tx_start_dfi),
    .tx_active(lane_active),
    .dbg_en_pipe0()
  );

  //── CDC: tx_start (clk_dfi 1-cycle pulse) → tx_req_2x (clk_2x 1-cycle pulse)
  //   Method: toggle-on-pulse in clk_dfi → 2-FF synchronizer → edge detect
  logic ts_tog, ts_m, ts_s, ts_d;
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) ts_tog <= 1'b0;
    else if (tx_start_dfi) ts_tog <= ~ts_tog;
  end
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin ts_m<=0; ts_s<=0; ts_d<=0; end
    else        begin ts_m<=ts_tog; ts_s<=ts_m; ts_d<=ts_s; end
  end
  wire tx_req_2x = ts_s ^ ts_d;    // 1-cycle pulse in clk_2x

  //── Stage 2: Async FIFO + DQS generator + 4:1 DDR serializer ───────────────
  logic [N_BITS-1:0] dq_ser;
  logic              dm_ser;
  logic              dq_oe_ser;
  logic              dqs_p_ser, dqs_n_ser, dqs_oe_ser;

  lpddr4_wdp_ser_lane u_ser (
    .clk_2x(clk_2x), .clk_dfi(clk_dfi), .rst_n(rst_n),
    // FIFO write port (clk_dfi)
    .fifo_wdata(fifo_wdata_dfi),
    .fifo_wmask(fifo_wmask_dfi),
    .fifo_wen(fifo_wen),
    // DQS gen trigger (clk_2x)
    .tx_req_2x(tx_req_2x),
    .jtag_force_en(jtag_force_en),
    .jtag_force_dqs(jtag_force_dqs),
    // DBI config
    .dbi_en(cfg.dbi_en),
    // Serialized outputs
    .dq_ser(dq_ser),
    .dm_ser(dm_ser),
    .dbi_flag(),
    .dq_oe(dq_oe_ser),
    .dqs_p_ser(dqs_p_ser),
    .dqs_n_ser(dqs_n_ser),
    .dqs_oe(dqs_oe_ser),
    // Status
    .tx_state(tx_state),
    .fifo_overflow(fifo_overflow),
    .fifo_underflow(fifo_underflow),
    .fifo_fill(fifo_fill)
  );

  // Underrun: serializer tried to read an empty FIFO
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) underrun <= 1'b0;
    else        underrun <= fifo_underflow;
  end

  //── Stage 3: TX delay lines ─────────────────────────────────────────────────
  logic [N_BITS-1:0] dq_delayed;
  logic              dqs_p_delayed, dqs_n_delayed, dm_delayed;

  lpddr4_tx_delay_lane u_dq_dly (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dq_in(dq_ser),
    .dqs_p_in(dqs_p_ser),
    .dq_tap(cfg.dq_tap),
    .dq_tap_wr('0),
    .dq_bypass(1'b0),
    .dqs_tap(cfg.dqs_tap),
    .dqs_tap_wr(1'b0),
    .dqs_bypass(1'b0),
    .dq_out(dq_delayed),
    .dqs_p_out(dqs_p_delayed),
    .dqs_n_out(dqs_n_delayed),
    .dq_updating(),
    .dqs_updating()
  );

  // DM path: 1-bit delay matched to DQ0 tap
  lpddr4_tx_dq_delay u_dm_dly (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dq_in(dm_ser),
    .tap(cfg.dq_tap[0]),
    .tap_wr(1'b0),
    .bypass(1'b0),
    .dq_out(dm_delayed),
    .updating()
  );

  //── Stage 4: TX output drivers ──────────────────────────────────────────────
  lpddr4_tx_io_lane u_io (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dq_delayed(dq_delayed),
    .dqs_p_delayed(dqs_p_delayed),
    .dqs_n_delayed(dqs_n_delayed),
    .dm_delayed(dm_delayed),
    .dq_oe(dq_oe_ser),
    .dqs_oe(dqs_oe_ser),
    .odt_en(cfg.odt_en),
    .dm_dis(cfg.dm_dis),
    .dq_pad_out(dq_pad_out),
    .dq_pad_oe(dq_pad_oe),
    .dqs_p_pad_out(dqs_p_pad_out),
    .dqs_n_pad_out(dqs_n_pad_out),
    .dqs_pad_oe(dqs_pad_oe),
    .dm_pad_out(dm_pad_out),
    .dm_pad_oe(dm_pad_oe)
  );

endmodule : lpddr4_wdp_lane


//==============================================================================
// 2. lpddr4_wdp_top
//    4-lane LPDDR4 PHY Write Channel top-level.
//
// External interfaces:
//   Pad side  : DQ[7:0], DQS+, DQS-, DM  per lane (×4)
//   DFI side  : dfi_wrdata[127:0], dfi_wrdata_mask[15:0], dfi_wrdata_en
//   APB       : AMBA APB3 slave (PCLK domain)
//   JTAG      : IEEE 1149.1 TAP (TCK domain)
//   Clocks    : clk_2x (2133 MHz), clk_dfi (1066 MHz), PCLK, TCK
//==============================================================================
module lpddr4_wdp_top
  import lpddr4_wdp_pkg::*;
(
  //── Clocks / reset ──────────────────────────────────────────────────────────
  input  logic          clk_2x,
  input  logic          clk_dfi,
  input  logic          rst_n,

  //── APB slave (PCLK domain) ─────────────────────────────────────────────────
  input  logic          PCLK,
  input  logic          PRESETn,
  input  logic [11:0]   PADDR,
  input  logic          PSEL,
  input  logic          PENABLE,
  input  logic          PWRITE,
  input  logic [31:0]   PWDATA,
  output logic [31:0]   PRDATA,
  output logic          PREADY,
  output logic          PSLVERR,

  //── JTAG (TCK domain) ───────────────────────────────────────────────────────
  input  logic          TCK, TMS, TDI,
  output logic          TDO, TDO_OE,
  input  logic          TRST_N,

  //── DFI interface (clk_dfi) ─────────────────────────────────────────────────
  input  logic                          dfi_wrdata_en,
  input  logic [N_BITS*N_LANES*N_PHASES-1:0] dfi_wrdata,       // 128-bit
  input  logic [N_LANES*N_PHASES-1:0]        dfi_wrdata_mask,  // 16-bit DM

  //── Pad outputs (to IO ring, per lane) ──────────────────────────────────────
  output logic [N_BITS-1:0]  dq_pad_out    [N_LANES-1:0],
  output logic [N_BITS-1:0]  dq_pad_oe     [N_LANES-1:0],
  output logic               dqs_p_pad_out [N_LANES-1:0],
  output logic               dqs_n_pad_out [N_LANES-1:0],
  output logic               dqs_pad_oe    [N_LANES-1:0],
  output logic               dm_pad_out    [N_LANES-1:0],
  output logic               dm_pad_oe     [N_LANES-1:0],

  //── Training config (from lpddr4_phy_init_top, clk_dfi) ─────────────────────
  input  tx_lane_cfg_t  train_cfg  [N_LANES-1:0],

  //── Training results (read-back via APB) ────────────────────────────────────
  input  wl_result_t    wl_result  [N_LANES-1:0],
  input  wdq_result_t   wdq_result [N_LANES-1:0][N_BITS-1:0],

  //── Status outputs (clk_dfi) ────────────────────────────────────────────────
  output logic [N_LANES-1:0]  o_lane_active,
  output logic [N_LANES-1:0]  o_fifo_ov,
  output logic [N_LANES-1:0]  o_underrun,
  output tx_state_t            o_tx_state [N_LANES-1:0]
);

  //============================================================================
  // APB config outputs (clk_dfi)
  //============================================================================
  logic          apb_tx_en, apb_dbi_en, apb_dm_dis;
  logic [3:0]    apb_wl;
  logic          apb_odt_en;
  odt_t          apb_odt_val;
  logic [1:0]    apb_lane_sel;
  logic [TX_DQS_TAP_W-1:0]  apb_dqs_tap;
  logic                      apb_dqs_tap_wr;
  logic [TX_DQ_TAP_W-1:0]   apb_dq_tap [N_BITS-1:0];
  logic [N_BITS-1:0]         apb_dq_tap_wr;

  //============================================================================
  // JTAG outputs (clk_dfi)
  //============================================================================
  logic          jtag_tx_en, jtag_dbi_en;
  logic [3:0]    jtag_wl;
  logic [1:0]    jtag_lane_sel;
  logic          jtag_tap_wr;
  logic [1:0]    jtag_tap_type;
  logic [TX_DQS_TAP_W-1:0]  jtag_tap_code;
  logic [1:0]    jtag_tap_lane;
  logic [3:0]    jtag_tap_bit;
  logic          jtag_odt_en;
  odt_t          jtag_odt_val;
  logic          jtag_lpbk_en;

  //============================================================================
  // Per-lane status
  //============================================================================
  tx_state_t            tx_state_v    [N_LANES-1:0];
  logic [N_LANES-1:0]   lane_active_v, fifo_ov_v, fifo_un_v, underrun_v;

  //============================================================================
  // APB slave
  //============================================================================
  lpddr4_wdp_apb u_apb (
    .PCLK(PCLK), .PRESETn(PRESETn),
    .PADDR(PADDR), .PSEL(PSEL), .PENABLE(PENABLE),
    .PWRITE(PWRITE), .PWDATA(PWDATA),
    .PRDATA(PRDATA), .PREADY(PREADY), .PSLVERR(PSLVERR),
    .clk_dfi(clk_dfi), .rst_dfi_n(rst_n),
    .cfg_tx_en(apb_tx_en),     .cfg_dbi_en(apb_dbi_en),
    .cfg_dm_dis(apb_dm_dis),   .cfg_wl(apb_wl),
    .cfg_odt_en(apb_odt_en),   .cfg_odt_val(apb_odt_val),
    .cfg_lane_sel(apb_lane_sel),
    .cfg_dqs_tap(apb_dqs_tap), .cfg_dqs_tap_wr(apb_dqs_tap_wr),
    .cfg_dq_tap(apb_dq_tap),   .cfg_dq_tap_wr(apb_dq_tap_wr),
    .stat_lane_active(lane_active_v),
    .stat_underrun(underrun_v),
    .stat_tx_st(tx_state_v),
    .stat_wl(wl_result),
    .stat_wdq(wdq_result)
  );

  //============================================================================
  // JTAG TAP
  //============================================================================
  lpddr4_wdp_jtag u_jtag (
    .TCK(TCK), .TMS(TMS), .TDI(TDI),
    .TDO(TDO), .TDO_OE(TDO_OE), .TRST_N(TRST_N),
    .clk_dfi(clk_dfi), .rst_dfi_n(rst_n),
    .jtag_tx_en(jtag_tx_en),       .jtag_dbi_en(jtag_dbi_en),
    .jtag_wl(jtag_wl),             .jtag_lane_sel(jtag_lane_sel),
    .jtag_tap_wr(jtag_tap_wr),     .jtag_tap_type(jtag_tap_type),
    .jtag_tap_code(jtag_tap_code), .jtag_tap_lane(jtag_tap_lane),
    .jtag_tap_bit(jtag_tap_bit),
    .jtag_odt_en(jtag_odt_en),     .jtag_odt_val(jtag_odt_val),
    .jtag_lpbk_en(jtag_lpbk_en),
    .stat_lane_active(lane_active_v),
    .stat_underrun(underrun_v),
    .stat_tx_st(tx_state_v),
    .stat_wl(wl_result)
  );

  //============================================================================
  // Per-lane configuration assembly
  //   Priority: JTAG tap_wr  >  APB  >  training_cfg baseline
  //   All tap/WL changes are registered in clk_dfi domain before
  //   being read by the DFI engine (which also runs in clk_dfi).
  //============================================================================
  tx_lane_cfg_t lane_cfg_r [N_LANES-1:0];

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      for (int l = 0; l < N_LANES; l++) begin
        lane_cfg_r[l].wl      <= 4'd4;
        lane_cfg_r[l].dbi_en  <= 1'b0;
        lane_cfg_r[l].dm_dis  <= 1'b0;
        lane_cfg_r[l].odt_en  <= 1'b0;
        lane_cfg_r[l].odt_val <= ODT_OFF;
        lane_cfg_r[l].dqs_tap <= '0;
        lane_cfg_r[l].trained <= 1'b0;
        for (int b = 0; b < N_BITS; b++) lane_cfg_r[l].dq_tap[b] <= '0;
      end
    end else begin
      // Base: training config provides all initial values
      for (int l = 0; l < N_LANES; l++) begin
        lane_cfg_r[l] <= train_cfg[l];

        // APB overrides broadcast to all lanes (global settings)
        lane_cfg_r[l].wl      <= apb_wl;
        lane_cfg_r[l].dbi_en  <= apb_dbi_en;
        lane_cfg_r[l].dm_dis  <= apb_dm_dis;
        lane_cfg_r[l].odt_en  <= apb_odt_en;
        lane_cfg_r[l].odt_val <= apb_odt_val;
        lane_cfg_r[l].dqs_tap <= apb_dqs_tap;
        for (int b = 0; b < N_BITS; b++)
          lane_cfg_r[l].dq_tap[b] <= apb_dq_tap[b];
      end

      // JTAG tap write — highest priority, targeted at specific lane/bit
      if (jtag_tap_wr) begin
        if (jtag_tap_type == 2'b01)
          lane_cfg_r[jtag_tap_lane].dqs_tap <=
            jtag_tap_code;
        else  // type 2'b00 = DQ tap
          lane_cfg_r[jtag_tap_lane].dq_tap[jtag_tap_bit[2:0]] <=
            TX_DQ_TAP_W'(jtag_tap_code);
      end

      // JTAG WL override (all lanes share WL)
      if (jtag_wl != 4'd0)
        for (int l = 0; l < N_LANES; l++)
          lane_cfg_r[l].wl <= jtag_wl;
    end
  end

  //============================================================================
  // 4× byte-lane instantiation
  //============================================================================
  genvar l;
  generate
    for (l = 0; l < N_LANES; l++) begin : g_lane
      lpddr4_wdp_lane #(.LANE_IDX(l)) u_lane (
        .clk_2x(clk_2x), .clk_dfi(clk_dfi), .rst_n(rst_n),

        // Per-lane DFI data slice
        .dfi_wdata  (dfi_wrdata      [l*N_BITS*N_PHASES +: N_BITS*N_PHASES]),
        .dfi_wmask  (dfi_wrdata_mask [l*N_PHASES        +: N_PHASES]),
        .dfi_wrdata_en(dfi_wrdata_en),

        .cfg(lane_cfg_r[l]),

        // JTAG force: broadcast to all lanes (bringup use only)
        .jtag_force_en (1'b0),
        .jtag_force_dqs(1'b0),

        // Pad outputs
        .dq_pad_out    (dq_pad_out    [l]),
        .dq_pad_oe     (dq_pad_oe     [l]),
        .dqs_p_pad_out (dqs_p_pad_out [l]),
        .dqs_n_pad_out (dqs_n_pad_out [l]),
        .dqs_pad_oe    (dqs_pad_oe    [l]),
        .dm_pad_out    (dm_pad_out    [l]),
        .dm_pad_oe     (dm_pad_oe     [l]),

        // Status
        .tx_state     (tx_state_v    [l]),
        .lane_active  (lane_active_v [l]),
        .fifo_overflow(fifo_ov_v     [l]),
        .fifo_underflow(fifo_un_v    [l]),
        .fifo_fill    (),
        .underrun     (underrun_v    [l])
      );
    end
  endgenerate

  assign o_lane_active = lane_active_v;
  assign o_fifo_ov     = fifo_ov_v;
  assign o_underrun    = underrun_v;
  assign o_tx_state    = tx_state_v;

endmodule : lpddr4_wdp_top
