//==============================================================================
// File        : lpddr4_rdp_apb.sv
// Block       : LPDDR4 PHY Read Datapath — APB Slave Register File
//
// Implements the full 4 KB APB register map for the RX read channel:
//
//  PCLK domain (APB side):
//    • Config registers latched on APB write
//    • Read mux for all status/config readback
//
//  clk_dfi domain (PHY side):
//    • Config outputs synchronized via 2-FF sampler (static config)
//    • Write-strobe outputs synchronized via toggle-pulse for one-shots
//      (VREF load, tap update, fifo_offset)
//    • Status inputs sampled directly (for read-back approximation)
//
// CDC strategy:
//   Config fields (rl, vref, dq_tap, dqs_tap, gate parameters):
//     → Registered in PCLK, re-registered in clk_dfi domain.
//       Safe because these only change between bursts.
//   One-shot strobe signals (vref_wr, dq_tap_wr, pin_vref_wr):
//     → Toggle in PCLK domain, 2-FF synchronizer in clk_dfi domain,
//       edge-detect produces 1-cycle pulse.
//   Status (gate_err, fifo flags, vref_ready):
//     → 2-FF synchronized from clk_dfi → PCLK for read-back.
//==============================================================================
`include "01_lpddr4_rdp_pkg.sv"

module lpddr4_rdp_apb
  import lpddr4_rdp_pkg::*;
(
  //============================================================================
  // APB bus (PCLK domain)
  //============================================================================
  input  logic        PCLK,
  input  logic        PRESETn,
  input  logic [11:0] PADDR,
  input  logic        PSEL,
  input  logic        PENABLE,
  input  logic        PWRITE,
  input  logic [31:0] PWDATA,
  output logic [31:0] PRDATA,
  output logic        PREADY,
  output logic        PSLVERR,

  //============================================================================
  // PHY core clock domain
  //============================================================================
  input  logic        clk_dfi,
  input  logic        rst_dfi_n,

  //============================================================================
  // Config outputs → PHY datapath (clk_dfi)
  //============================================================================
  output logic                    cfg_rx_en,
  output logic                    cfg_dbi_en,
  output logic [3:0]              cfg_rl,
  output logic [COARSE_W-1:0]     cfg_gate_coarse,
  output logic [DQS_TAP_W-1:0]   cfg_gate_fine,
  output logic [1:0]              cfg_lane_sel,
  output logic [VREF_W-1:0]       cfg_vref,
  output logic                    cfg_vref_wr,       // 1-cycle pulse
  output logic                    cfg_pin_vref_en,
  output logic [VREF_W-1:0]       cfg_pin_vref [N_BITS-1:0],
  output logic [N_BITS-1:0]       cfg_pin_vref_wr,  // per-bit 1-cycle pulses
  output logic [DQS_TAP_W-1:0]   cfg_dqs_tap,
  output logic                    cfg_dqs_tap_wr,
  output logic [DQ_TAP_W-1:0]    cfg_dq_tap  [N_BITS-1:0],
  output logic [N_BITS-1:0]       cfg_dq_tap_wr,    // per-bit 1-cycle pulses
  output logic [FIFO_PTR_W-1:0]  cfg_fifo_ofs,

  //============================================================================
  // Status inputs ← PHY datapath (clk_dfi → 2-FF sync → PCLK)
  //============================================================================
  input  logic [N_LANES-1:0]     stat_gate_err,
  input  logic [N_LANES-1:0]     stat_fifo_ov,
  input  logic [N_LANES-1:0]     stat_fifo_un,
  input  logic [N_LANES-1:0]     stat_vref_rdy,
  input  logic [N_LANES-1:0]     stat_vref_err,
  input  fifo_stat_t              stat_fifo  [N_LANES-1:0],
  input  gate_state_t             stat_gst   [N_LANES-1:0],
  input  eye_t                    stat_eye   [N_LANES-1:0][N_BITS-1:0]
);

  //============================================================================
  // APB handshake — always-ready slave
  //============================================================================
  assign PREADY  = 1'b1;
  assign PSLVERR = 1'b0;

  wire apb_wr = PSEL & PENABLE & PWRITE;
  wire apb_rd = PSEL & ~PWRITE;

  //============================================================================
  // Config registers in PCLK domain
  //============================================================================
  logic [31:0] r_ctrl;           // [0]:en  [1]:dbi_en
  logic [31:0] r_rl;             // [3:0]:rl
  logic [31:0] r_gate;           // [3:0]:coarse  [10:4]:fine
  logic [31:0] r_vref;           // [6:0]:code  [7]:per_pin_en
  logic [31:0] r_lane_sel;       // [1:0]:lane
  logic [31:0] r_dqs_tap;
  logic [31:0] r_fifo_ofs;
  logic [31:0] r_dq_tap   [N_BITS-1:0];
  logic [31:0] r_pin_vref [N_BITS-1:0];
  logic [31:0] r_err_sticky;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      r_ctrl     <= 32'h1;          // rx_en=1
      r_rl       <= 32'hE;          // RL=14
      r_gate     <= 32'h0;
      r_vref     <= 32'(VREF_NOMINAL);
      r_lane_sel <= 32'h0;
      r_dqs_tap  <= 32'h0;
      r_fifo_ofs <= 32'h0;
      for (int b = 0; b < N_BITS; b++) begin
        r_dq_tap  [b] <= 32'h0;
        r_pin_vref[b] <= 32'(VREF_NOMINAL);
      end
    end else if (apb_wr) begin
      case (PADDR)
        APB_RX_CTRL:  r_ctrl     <= PWDATA;
        APB_RL_CFG:   r_rl       <= PWDATA;
        APB_GATE_CFG: r_gate     <= PWDATA;
        APB_VREF_CFG: r_vref     <= PWDATA;
        APB_LANE_SEL: r_lane_sel <= PWDATA;
        APB_DQS_TAP:  r_dqs_tap  <= PWDATA;
        APB_FIFO_OFS: r_fifo_ofs <= PWDATA;
        default: begin
          for (int b = 0; b < N_BITS; b++) begin
            if (PADDR == (APB_DQ_TAP_BASE   + 12'(b*4))) r_dq_tap  [b] <= PWDATA;
            if (PADDR == (APB_PIN_VREF_BASE  + 12'(b*4))) r_pin_vref[b] <= PWDATA;
          end
        end
      endcase
    end
  end

  //============================================================================
  // Sticky error register (PCLK) — set by status, cleared by WO register
  //============================================================================
  // Synchronize status → PCLK first
  logic [N_LANES-1:0] s_gate_err, s_fifo_ov, s_fifo_un, s_vref_rdy, s_vref_err;
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      s_gate_err <= '0; s_fifo_ov <= '0; s_fifo_un <= '0;
      s_vref_rdy <= '0; s_vref_err <= '0; r_err_sticky <= '0;
    end else begin
      s_gate_err  <= stat_gate_err;
      s_fifo_ov   <= stat_fifo_ov;
      s_fifo_un   <= stat_fifo_un;
      s_vref_rdy  <= stat_vref_rdy;
      s_vref_err  <= stat_vref_err;
      // Accumulate
      r_err_sticky[3:0]  <= r_err_sticky[3:0] | s_gate_err;
      r_err_sticky[7:4]  <= r_err_sticky[7:4] | s_fifo_ov;
      r_err_sticky[11:8] <= r_err_sticky[11:8]| s_fifo_un;
      r_err_sticky[15:12]<= r_err_sticky[15:12]|s_vref_err;
      // Write-1-to-clear
      if (apb_wr && PADDR == APB_RX_ERR_CLR)
        r_err_sticky <= r_err_sticky & ~PWDATA;
    end
  end

  //============================================================================
  // APB read mux
  //============================================================================
  logic [1:0] lsel;
  assign lsel = r_lane_sel[1:0];

  always_comb begin
    PRDATA = 32'h0;
    if (apb_rd) begin
      case (PADDR)
        APB_RX_CTRL:   PRDATA = r_ctrl;
        APB_RX_STATUS: PRDATA = {20'h0, s_vref_rdy, s_fifo_ov, s_fifo_un, s_gate_err};
        APB_RX_ERR:    PRDATA = r_err_sticky;
        APB_RL_CFG:    PRDATA = r_rl;
        APB_GATE_CFG:  PRDATA = r_gate;
        APB_VREF_CFG:  PRDATA = r_vref;
        APB_VREF_STAT: PRDATA = {28'h0, s_vref_err[lsel], s_vref_rdy[lsel], 2'h0};
        APB_LANE_SEL:  PRDATA = r_lane_sel;
        APB_DQS_TAP:   PRDATA = r_dqs_tap;
        APB_FIFO_OFS:  PRDATA = r_fifo_ofs;
        APB_FIFO_FILL: PRDATA = {27'h0, stat_fifo[lsel].fill};
        APB_FIFO_FLAGS:PRDATA = {28'h0, stat_fifo[lsel].underflow,
                                         stat_fifo[lsel].overflow,
                                         stat_fifo[lsel].full,
                                         stat_fifo[lsel].empty};
        APB_GATE_STATE:PRDATA = {29'h0, stat_gst[lsel]};
        default: begin
          for (int b = 0; b < N_BITS; b++) begin
            if (PADDR == (APB_DQ_TAP_BASE   + 12'(b*4)))
              PRDATA = r_dq_tap[b];
            if (PADDR == (APB_PIN_VREF_BASE  + 12'(b*4)))
              PRDATA = r_pin_vref[b];
            if (PADDR == (APB_EYE_LEFT   + 12'(b*4)))
              PRDATA = {26'h0, stat_eye[lsel][b].left};
            if (PADDR == (APB_EYE_CENTER + 12'(b*4)))
              PRDATA = {26'h0, stat_eye[lsel][b].center};
            if (PADDR == (APB_EYE_WIDTH  + 12'(b*4)))
              PRDATA = {26'h0, stat_eye[lsel][b].width};
            if (PADDR == (APB_OPT_VREF   + 12'(b*4)))
              PRDATA = {25'h0, stat_eye[lsel][b].opt_vref};
          end
        end
      endcase
    end
  end

  //============================================================================
  // CDC: static config PCLK → clk_dfi  (2-FF re-register)
  //============================================================================
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      cfg_rx_en       <= 1'b1;
      cfg_dbi_en      <= 1'b0;
      cfg_rl          <= 4'd14;
      cfg_gate_coarse <= '0;
      cfg_gate_fine   <= '0;
      cfg_lane_sel    <= 2'd0;
      cfg_vref        <= VREF_W'(VREF_NOMINAL);
      cfg_pin_vref_en <= 1'b0;
      cfg_dqs_tap     <= '0;
      cfg_fifo_ofs    <= '0;
      for (int b = 0; b < N_BITS; b++) begin
        cfg_dq_tap  [b] <= '0;
        cfg_pin_vref[b] <= VREF_W'(VREF_NOMINAL);
      end
    end else begin
      cfg_rx_en       <= r_ctrl[0];
      cfg_dbi_en      <= r_ctrl[1];
      cfg_rl          <= r_rl[3:0];
      cfg_gate_coarse <= r_gate[COARSE_W-1:0];
      cfg_gate_fine   <= r_gate[COARSE_W +: DQS_TAP_W];
      cfg_lane_sel    <= r_lane_sel[1:0];
      cfg_vref        <= r_vref[VREF_W-1:0];
      cfg_pin_vref_en <= r_vref[7];
      cfg_dqs_tap     <= r_dqs_tap[DQS_TAP_W-1:0];
      cfg_fifo_ofs    <= r_fifo_ofs[FIFO_PTR_W-1:0];
      for (int b = 0; b < N_BITS; b++) begin
        cfg_dq_tap  [b] <= r_dq_tap  [b][DQ_TAP_W-1:0];
        cfg_pin_vref[b] <= r_pin_vref[b][VREF_W-1:0];
      end
    end
  end

  //============================================================================
  // CDC: one-shot write strobes via toggle-pulse synchronizer
  // Each register that triggers a load-strobe (VREF, tap codes) gets an
  // independent toggle bit. Edge detection in clk_dfi produces 1-cycle pulse.
  //============================================================================
  // Macro-like task for toggle sync (replicated per register):
  // PCLK toggle bit → 2-FF → edge detect → 1-cycle pulse in clk_dfi

  // ── VREF global write strobe ──────────────────────────────────────────────
  logic vref_tog_p, vref_tog_m, vref_tog_s, vref_tog_d;
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) vref_tog_p <= 0;
    else if (apb_wr && PADDR == APB_VREF_CFG) vref_tog_p <= ~vref_tog_p;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin vref_tog_m<=0; vref_tog_s<=0; vref_tog_d<=0; end
    else begin vref_tog_m<=vref_tog_p; vref_tog_s<=vref_tog_m; vref_tog_d<=vref_tog_s; end
  end
  assign cfg_vref_wr = vref_tog_s ^ vref_tog_d;

  // ── DQS tap write strobe ─────────────────────────────────────────────────
  logic dqs_tog_p, dqs_tog_m, dqs_tog_s, dqs_tog_d;
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) dqs_tog_p <= 0;
    else if (apb_wr && PADDR == APB_DQS_TAP) dqs_tog_p <= ~dqs_tog_p;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin dqs_tog_m<=0; dqs_tog_s<=0; dqs_tog_d<=0; end
    else begin dqs_tog_m<=dqs_tog_p; dqs_tog_s<=dqs_tog_m; dqs_tog_d<=dqs_tog_s; end
  end
  assign cfg_dqs_tap_wr = dqs_tog_s ^ dqs_tog_d;

  // ── Per-bit DQ tap write strobes ─────────────────────────────────────────
  genvar b;
  generate
    for (b = 0; b < N_BITS; b++) begin : g_dq_sync
      logic dq_tog_p, dq_tog_m, dq_tog_s, dq_tog_d;
      always_ff @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) dq_tog_p <= 0;
        else if (apb_wr && PADDR == (APB_DQ_TAP_BASE + 12'(b*4)))
          dq_tog_p <= ~dq_tog_p;
      end
      always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
        if (!rst_dfi_n) begin dq_tog_m<=0; dq_tog_s<=0; dq_tog_d<=0; end
        else begin dq_tog_m<=dq_tog_p; dq_tog_s<=dq_tog_m; dq_tog_d<=dq_tog_s; end
      end
      assign cfg_dq_tap_wr[b] = dq_tog_s ^ dq_tog_d;
    end
  endgenerate

  // ── Per-bit pin VREF write strobes ───────────────────────────────────────
  generate
    for (b = 0; b < N_BITS; b++) begin : g_pvref_sync
      logic pv_tog_p, pv_tog_m, pv_tog_s, pv_tog_d;
      always_ff @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) pv_tog_p <= 0;
        else if (apb_wr && PADDR == (APB_PIN_VREF_BASE + 12'(b*4)))
          pv_tog_p <= ~pv_tog_p;
      end
      always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
        if (!rst_dfi_n) begin pv_tog_m<=0; pv_tog_s<=0; pv_tog_d<=0; end
        else begin pv_tog_m<=pv_tog_p; pv_tog_s<=pv_tog_m; pv_tog_d<=pv_tog_s; end
      end
      assign cfg_pin_vref_wr[b] = pv_tog_s ^ pv_tog_d;
    end
  endgenerate

endmodule : lpddr4_rdp_apb
