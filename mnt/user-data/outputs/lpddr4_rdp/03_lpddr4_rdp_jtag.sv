//==============================================================================
// File        : lpddr4_rdp_jtag.sv
// Block       : LPDDR4 PHY Read Datapath — JTAG TAP Controller
//
// Implements IEEE 1149.1 TAP with read-channel-specific DR registers.
// All updates cross from TCK domain → clk_dfi via toggle-pulse CDCs.
//
// DR Register details:
//
//  IDCODE  [31:0]  — 32'h2B4D_4007 (read-only)
//
//  RX_CTRL [15:0]  — write to configure read channel:
//    [0]      : rx_en
//    [1]      : dbi_en
//    [5:2]    : rl[3:0]    (read latency in DDR cycles)
//    [7:6]    : lane_sel[1:0]
//
//  RX_STAT [31:0]  — read-back snapshot captured at Capture-DR:
//    [3:0]    : gate_err per lane
//    [7:4]    : fifo_overflow per lane
//    [11:8]   : fifo_underflow per lane
//    [15:12]  : vref_ready per lane
//    [18:16]  : gate FSM state (selected lane)
//    [24:19]  : fifo fill level (selected lane)
//
//  TAP_WR  [23:0]  — write delay tap code:
//    [1:0]    : type  00=DQ_delay  01=DQS_delay  10=gate_coarse  11=gate_fine
//    [8:2]    : tap_code[6:0]   (DQS_TAP_W bits; DQ uses [7:2])
//    [10:9]   : lane_sel[1:0]
//    [14:11]  : bit_sel[3:0]    (for type=DQ; ignored otherwise)
//
//  VREF_WR [15:0]  — write VREF code:
//    [6:0]    : vref_code
//    [8:7]    : lane_sel[1:0]
//    [12:9]   : bit_sel[3:0]    (0xF = global, else per-bit)
//
//  GATE_DBG [7:0]  — gate debug override:
//    [0]      : force_en   (1=override gate FSM)
//    [1]      : force_val  (1=force open, 0=force closed)
//
//==============================================================================
`include "01_lpddr4_rdp_pkg.sv"

module lpddr4_rdp_jtag
  import lpddr4_rdp_pkg::*;
(
  //============================================================================
  // JTAG pins
  //============================================================================
  input  logic  TCK,
  input  logic  TMS,
  input  logic  TDI,
  output logic  TDO,
  output logic  TDO_OE,  // output enable for external tri-state buffer
  input  logic  TRST_N,

  //============================================================================
  // PHY core domain (clk_dfi) outputs
  //============================================================================
  input  logic  clk_dfi,
  input  logic  rst_dfi_n,

  // Control (level, in clk_dfi)
  output logic        jtag_rx_en,
  output logic        jtag_dbi_en,
  output logic [3:0]  jtag_rl,
  output logic [1:0]  jtag_lane_sel,

  // Tap write (pulse + data, in clk_dfi)
  output logic                   jtag_tap_wr,
  output logic [1:0]             jtag_tap_type,   // 00=DQ 01=DQS 10=gcoarse 11=gfine
  output logic [DQS_TAP_W-1:0]  jtag_tap_code,
  output logic [1:0]             jtag_tap_lane,
  output logic [3:0]             jtag_tap_bit,

  // VREF write (pulse + data, in clk_dfi)
  output logic                   jtag_vref_wr,
  output logic [VREF_W-1:0]     jtag_vref_code,
  output logic [1:0]             jtag_vref_lane,
  output logic [3:0]             jtag_vref_bit,   // 0xF = global

  // Gate debug override (level, in clk_dfi)
  output logic  jtag_gate_force_en,
  output logic  jtag_gate_force_val,

  //============================================================================
  // Status inputs for RX_STAT capture (clk_dfi domain)
  //============================================================================
  input  logic [N_LANES-1:0]  stat_gate_err,
  input  logic [N_LANES-1:0]  stat_fifo_ov,
  input  logic [N_LANES-1:0]  stat_fifo_un,
  input  logic [N_LANES-1:0]  stat_vref_rdy,
  input  fifo_stat_t           stat_fifo   [N_LANES-1:0],
  input  gate_state_t          stat_gst    [N_LANES-1:0]
);

  //============================================================================
  // TAP state machine (IEEE 1149.1, 16 states)
  //============================================================================
  typedef enum logic [3:0] {
    ST_RST,  ST_IDLE,
    ST_SELDR, ST_CAPDR,  ST_SHDR, ST_EX1DR, ST_PAUSDR, ST_EX2DR, ST_UPDDR,
    ST_SELIR, ST_CAPIR,  ST_SHIR, ST_EX1IR, ST_PAUSIR, ST_EX2IR, ST_UPDIR
  } tap_st_t;

  tap_st_t st;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) st <= ST_RST;
    else case (st)
      ST_RST:   st <= TMS ? ST_RST   : ST_IDLE;
      ST_IDLE:  st <= TMS ? ST_SELDR : ST_IDLE;
      ST_SELDR: st <= TMS ? ST_SELIR : ST_CAPDR;
      ST_CAPDR: st <= TMS ? ST_EX1DR : ST_SHDR;
      ST_SHDR:  st <= TMS ? ST_EX1DR : ST_SHDR;
      ST_EX1DR: st <= TMS ? ST_UPDDR : ST_PAUSDR;
      ST_PAUSDR:st <= TMS ? ST_EX2DR : ST_PAUSDR;
      ST_EX2DR: st <= TMS ? ST_UPDDR : ST_SHDR;
      ST_UPDDR: st <= TMS ? ST_SELDR : ST_IDLE;
      ST_SELIR: st <= TMS ? ST_RST   : ST_CAPIR;
      ST_CAPIR: st <= TMS ? ST_EX1IR : ST_SHIR;
      ST_SHIR:  st <= TMS ? ST_EX1IR : ST_SHIR;
      ST_EX1IR: st <= TMS ? ST_UPDIR : ST_PAUSIR;
      ST_PAUSIR:st <= TMS ? ST_EX2IR : ST_PAUSIR;
      ST_EX2IR: st <= TMS ? ST_UPDIR : ST_SHIR;
      ST_UPDIR: st <= TMS ? ST_SELDR : ST_IDLE;
      default:  st <= ST_RST;
    endcase
  end

  //============================================================================
  // IR register (4-bit)
  //============================================================================
  logic [3:0] ir_sh, ir;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) ir_sh <= 4'hF;
    else case (st)
      ST_CAPIR: ir_sh <= 4'b0001;
      ST_SHIR:  ir_sh <= {TDI, ir_sh[3:1]};
      default: ;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) ir <= JTAG_IDCODE;
    else if (st == ST_UPDIR) ir <= ir_sh;
  end

  //============================================================================
  // DR shift registers + update registers
  //============================================================================

  // ── IDCODE (32b, read-only) ───────────────────────────────────────────────
  logic [31:0] idcode_sh;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) idcode_sh <= JTAG_IDCODE_VAL;
    else case (st)
      ST_CAPDR: if (ir==JTAG_IDCODE) idcode_sh <= JTAG_IDCODE_VAL;
      ST_SHDR:  if (ir==JTAG_IDCODE) idcode_sh <= {TDI, idcode_sh[31:1]};
      default: ;
    endcase
  end

  // ── BYPASS (1b) ───────────────────────────────────────────────────────────
  logic bypass_sh;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) bypass_sh <= 1'b0;
    else if (st==ST_SHDR && ir==JTAG_BYPASS) bypass_sh <= TDI;
  end

  // ── RX_CTRL (16b R/W) ─────────────────────────────────────────────────────
  logic [15:0] rxctrl_sh, rxctrl_upd;  logic rxctrl_upd_p;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) rxctrl_sh <= 16'h41; // rx_en=1, rl=14
    else case (st)
      ST_CAPDR: if (ir==JTAG_RX_CTRL) rxctrl_sh <= '0;
      ST_SHDR:  if (ir==JTAG_RX_CTRL) rxctrl_sh <= {TDI, rxctrl_sh[15:1]};
      default: ;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin rxctrl_upd<='0; rxctrl_upd_p<=0; end
    else begin rxctrl_upd_p<=0;
      if (st==ST_UPDDR && ir==JTAG_RX_CTRL) begin rxctrl_upd<=rxctrl_sh; rxctrl_upd_p<=1; end
    end
  end

  // ── RX_STAT (32b, read-only capture at Capture-DR) ───────────────────────
  logic [31:0] rxstat_sh;
  logic [31:0] rxstat_cap;
  // Note: stat signals are in clk_dfi; captured combinationally here for JTAG
  // In a real chip, a sampling register clocked by TCK would be used to
  // avoid metastability. For sim/bringup this is acceptable.
  assign rxstat_cap = {2'h0, stat_fifo[0].fill,
                       stat_gst[0],
                       stat_vref_rdy, stat_fifo_un, stat_fifo_ov, stat_gate_err};
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) rxstat_sh <= '0;
    else case (st)
      ST_CAPDR: if (ir==JTAG_RX_STAT) rxstat_sh <= rxstat_cap;
      ST_SHDR:  if (ir==JTAG_RX_STAT) rxstat_sh <= {TDI, rxstat_sh[31:1]};
      default: ;
    endcase
  end

  // ── TAP_WR (24b, write-only) ──────────────────────────────────────────────
  logic [23:0] tap_sh, tap_upd;  logic tap_upd_p;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) tap_sh <= '0;
    else case (st)
      ST_CAPDR: if (ir==JTAG_TAP_WR) tap_sh <= '0;
      ST_SHDR:  if (ir==JTAG_TAP_WR) tap_sh <= {TDI, tap_sh[23:1]};
      default: ;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin tap_upd<='0; tap_upd_p<=0; end
    else begin tap_upd_p<=0;
      if (st==ST_UPDDR && ir==JTAG_TAP_WR) begin tap_upd<=tap_sh; tap_upd_p<=1; end
    end
  end

  // ── VREF_WR (16b, write-only) ─────────────────────────────────────────────
  logic [15:0] vref_sh, vref_upd;  logic vref_upd_p;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) vref_sh <= '0;
    else case (st)
      ST_CAPDR: if (ir==JTAG_VREF_WR) vref_sh <= '0;
      ST_SHDR:  if (ir==JTAG_VREF_WR) vref_sh <= {TDI, vref_sh[15:1]};
      default: ;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin vref_upd<='0; vref_upd_p<=0; end
    else begin vref_upd_p<=0;
      if (st==ST_UPDDR && ir==JTAG_VREF_WR) begin vref_upd<=vref_sh; vref_upd_p<=1; end
    end
  end

  // ── GATE_DBG (8b) ─────────────────────────────────────────────────────────
  logic [7:0] gate_sh, gate_upd;  logic gate_upd_p;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) gate_sh <= '0;
    else case (st)
      ST_CAPDR: if (ir==JTAG_GATE_DBG) gate_sh <= '0;
      ST_SHDR:  if (ir==JTAG_GATE_DBG) gate_sh <= {TDI, gate_sh[7:1]};
      default: ;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin gate_upd<='0; gate_upd_p<=0; end
    else begin gate_upd_p<=0;
      if (st==ST_UPDDR && ir==JTAG_GATE_DBG) begin gate_upd<=gate_sh; gate_upd_p<=1; end
    end
  end

  //============================================================================
  // TDO mux — driven on falling TCK edge per IEEE 1149.1
  //============================================================================
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin TDO<=0; TDO_OE<=0; end
    else begin
      TDO_OE <= (st==ST_SHDR || st==ST_SHIR);
      if      (st==ST_SHIR)                TDO <= ir_sh[0];
      else case (ir)
        JTAG_IDCODE:   TDO <= idcode_sh[0];
        JTAG_BYPASS:   TDO <= bypass_sh;
        JTAG_RX_CTRL:  TDO <= rxctrl_sh[0];
        JTAG_RX_STAT:  TDO <= rxstat_sh[0];
        JTAG_TAP_WR:   TDO <= tap_sh[0];
        JTAG_VREF_WR:  TDO <= vref_sh[0];
        JTAG_GATE_DBG: TDO <= gate_sh[0];
        default:       TDO <= bypass_sh;
      endcase
    end
  end

  //============================================================================
  // CDC: TCK domain → clk_dfi via toggle-pulse synchronizers
  //============================================================================

  // Helper macro (implemented as repeated code block below)
  // toggle in TCK on update pulse → 2-FF sync in clk_dfi → edge-detect = pulse

  // ── RX_CTRL ─────────────────────────────────────────────────────────────
  logic rc_tog, rc_m, rc_s, rc_d;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) rc_tog<=0;
    else if (rxctrl_upd_p) rc_tog<=~rc_tog;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin rc_m<=0; rc_s<=0; rc_d<=0;
      jtag_rx_en<=1; jtag_dbi_en<=0; jtag_rl<=4'd14; jtag_lane_sel<=0;
    end else begin
      rc_m<=rc_tog; rc_s<=rc_m; rc_d<=rc_s;
      if (rc_s^rc_d) begin
        jtag_rx_en   <= rxctrl_upd[0];
        jtag_dbi_en  <= rxctrl_upd[1];
        jtag_rl      <= rxctrl_upd[5:2];
        jtag_lane_sel<= rxctrl_upd[7:6];
      end
    end
  end

  // ── TAP_WR ──────────────────────────────────────────────────────────────
  logic tw_tog, tw_m, tw_s, tw_d;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) tw_tog<=0;
    else if (tap_upd_p) tw_tog<=~tw_tog;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin tw_m<=0; tw_s<=0; tw_d<=0;
      jtag_tap_wr<=0; jtag_tap_type<=0; jtag_tap_code<=0;
      jtag_tap_lane<=0; jtag_tap_bit<=0;
    end else begin
      tw_m<=tw_tog; tw_s<=tw_m; tw_d<=tw_s;
      jtag_tap_wr <= 1'b0;
      if (tw_s^tw_d) begin
        jtag_tap_wr   <= 1'b1;
        jtag_tap_type <= tap_upd[1:0];
        jtag_tap_code <= DQS_TAP_W'(tap_upd[8:2]);
        jtag_tap_lane <= tap_upd[10:9];
        jtag_tap_bit  <= tap_upd[14:11];
      end
    end
  end

  // ── VREF_WR ──────────────────────────────────────────────────────────────
  logic vw_tog, vw_m, vw_s, vw_d;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) vw_tog<=0;
    else if (vref_upd_p) vw_tog<=~vw_tog;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin vw_m<=0; vw_s<=0; vw_d<=0;
      jtag_vref_wr<=0; jtag_vref_code<=VREF_W'(VREF_NOMINAL);
      jtag_vref_lane<=0; jtag_vref_bit<=0;
    end else begin
      vw_m<=vw_tog; vw_s<=vw_m; vw_d<=vw_s;
      jtag_vref_wr <= 1'b0;
      if (vw_s^vw_d) begin
        jtag_vref_wr   <= 1'b1;
        jtag_vref_code <= VREF_W'(vref_upd[6:0]);
        jtag_vref_lane <= vref_upd[8:7];
        jtag_vref_bit  <= vref_upd[12:9];
      end
    end
  end

  // ── GATE_DBG ──────────────────────────────────────────────────────────────
  logic gd_tog, gd_m, gd_s, gd_d;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) gd_tog<=0;
    else if (gate_upd_p) gd_tog<=~gd_tog;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin gd_m<=0; gd_s<=0; gd_d<=0;
      jtag_gate_force_en<=0; jtag_gate_force_val<=0;
    end else begin
      gd_m<=gd_tog; gd_s<=gd_m; gd_d<=gd_s;
      if (gd_s^gd_d) begin
        jtag_gate_force_en  <= gate_upd[0];
        jtag_gate_force_val <= gate_upd[1];
      end
    end
  end

endmodule : lpddr4_rdp_jtag
