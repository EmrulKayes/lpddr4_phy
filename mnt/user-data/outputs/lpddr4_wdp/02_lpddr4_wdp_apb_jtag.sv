//==============================================================================
// File        : lpddr4_wdp_apb_jtag.sv
// Block       : LPDDR4 PHY Write Datapath — APB Slave + JTAG TAP
//
// APB register file (lpddr4_wdp_apb):
//   Full register map for write channel configuration.
//   All CDC uses toggle-pulse synchronizer for write strobes,
//   2-FF re-register for static config fields (PCLK→clk_dfi).
//
// JTAG TAP (lpddr4_wdp_jtag):
//   IEEE 1149.1 TAP. DR registers:
//     IDCODE   32b  — PHY TX ID
//     TX_CTRL  16b  — tx_en, dbi_en, wl, lane_sel
//     TX_STAT  32b  — read-back: tx_state, lane_active, errors
//     TAP_WR   24b  — write DQ/DQS tap to addressed lane/bit
//     WL_RESULT32b  — read-back write-leveling result for lane
//     ODT_CTRL  8b  — odt_en, odt_val
//==============================================================================
`include "01_lpddr4_wdp_pkg.sv"

//==============================================================================
// lpddr4_wdp_apb
//==============================================================================
module lpddr4_wdp_apb
  import lpddr4_wdp_pkg::*;
(
  //-- APB (PCLK) ─────────────────────────────────────────────────────────────
  input  logic        PCLK, PRESETn,
  input  logic [11:0] PADDR,
  input  logic        PSEL, PENABLE, PWRITE,
  input  logic [31:0] PWDATA,
  output logic [31:0] PRDATA,
  output logic        PREADY, PSLVERR,

  //-- Core clock ──────────────────────────────────────────────────────────────
  input  logic        clk_dfi, rst_dfi_n,

  //-- Config outputs (clk_dfi) ────────────────────────────────────────────────
  output logic                   cfg_tx_en,
  output logic                   cfg_dbi_en,
  output logic                   cfg_dm_dis,
  output logic [3:0]             cfg_wl,
  output logic                   cfg_odt_en,
  output odt_t                   cfg_odt_val,
  output logic [1:0]             cfg_lane_sel,
  // DQS tap
  output logic [TX_DQS_TAP_W-1:0] cfg_dqs_tap,
  output logic                    cfg_dqs_tap_wr,   // 1-cycle pulse
  // DQ per-bit tap
  output logic [TX_DQ_TAP_W-1:0] cfg_dq_tap [N_BITS-1:0],
  output logic [N_BITS-1:0]      cfg_dq_tap_wr,    // per-bit pulses

  //-- Status inputs (clk_dfi → sync → PCLK) ──────────────────────────────────
  input  logic [N_LANES-1:0]     stat_lane_active,  // currently transmitting
  input  logic [N_LANES-1:0]     stat_underrun,     // write underrun error
  input  tx_state_t              stat_tx_st [N_LANES-1:0],
  input  wl_result_t             stat_wl    [N_LANES-1:0],
  input  wdq_result_t            stat_wdq   [N_LANES-1:0][N_BITS-1:0]
);

  assign PREADY  = 1'b1;
  assign PSLVERR = 1'b0;
  wire apb_wr = PSEL & PENABLE & PWRITE;
  wire apb_rd = PSEL & ~PWRITE;

  //-- Config registers (PCLK) ─────────────────────────────────────────────────
  logic [31:0] r_ctrl, r_wl, r_odt, r_lane_sel, r_dqs_tap;
  logic [31:0] r_dq_tap [N_BITS-1:0];
  logic [31:0] r_err_sticky;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      r_ctrl     <= 32'h1;   // tx_en=1
      r_wl       <= 32'h4;   // WL=4
      r_odt      <= 32'h0;
      r_lane_sel <= 32'h0;
      r_dqs_tap  <= 32'h0;
      for (int b=0; b<N_BITS; b++) r_dq_tap[b] <= 32'h0;
    end else if (apb_wr) begin
      case (PADDR)
        APB_TX_CTRL:  r_ctrl     <= PWDATA;
        APB_WL_CFG:   r_wl       <= PWDATA;
        APB_ODT_CFG:  r_odt      <= PWDATA;
        APB_LANE_SEL: r_lane_sel <= PWDATA;
        APB_DQS_TAP:  r_dqs_tap  <= PWDATA;
        default:
          for (int b=0; b<N_BITS; b++)
            if (PADDR == (APB_DQ_TAP_BASE + 12'(b*4)))
              r_dq_tap[b] <= PWDATA;
      endcase
    end
  end

  //-- Sticky error (PCLK) ─────────────────────────────────────────────────────
  logic [N_LANES-1:0] s_active, s_underrun;
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin s_active<='0; s_underrun<='0; r_err_sticky<='0; end
    else begin
      s_active   <= stat_lane_active;
      s_underrun <= stat_underrun;
      r_err_sticky[3:0]  <= r_err_sticky[3:0] | s_underrun;
      if (apb_wr && PADDR == APB_TX_ERR_CLR)
        r_err_sticky <= r_err_sticky & ~PWDATA;
    end
  end

  //-- APB read mux ─────────────────────────────────────────────────────────────
  logic [1:0] lsel;
  assign lsel = r_lane_sel[1:0];

  always_comb begin
    PRDATA = 32'h0;
    if (apb_rd) case (PADDR)
      APB_TX_CTRL:   PRDATA = r_ctrl;
      APB_TX_STATUS: PRDATA = {28'h0, s_active};
      APB_TX_ERR:    PRDATA = r_err_sticky;
      APB_WL_CFG:    PRDATA = r_wl;
      APB_ODT_CFG:   PRDATA = r_odt;
      APB_LANE_SEL:  PRDATA = r_lane_sel;
      APB_DQS_TAP:   PRDATA = r_dqs_tap;
      APB_TX_STATE:  PRDATA = {29'h0, stat_tx_st[lsel]};
      APB_WL_OPT_BASE,APB_WL_OPT_BASE+12'h4,
      APB_WL_OPT_BASE+12'h8,APB_WL_OPT_BASE+12'hC: begin
        automatic int li = int'((PADDR - APB_WL_OPT_BASE) >> 2);
        PRDATA = {25'h0, stat_wl[li[1:0]].opt_tap};
      end
      APB_WL_MRG_BASE,APB_WL_MRG_BASE+12'h4,
      APB_WL_MRG_BASE+12'h8,APB_WL_MRG_BASE+12'hC: begin
        automatic int li = int'((PADDR - APB_WL_MRG_BASE) >> 2);
        PRDATA = {25'h0, stat_wl[li[1:0]].margin};
      end
      default:
        for (int b=0; b<N_BITS; b++) begin
          if (PADDR == (APB_DQ_TAP_BASE  + 12'(b*4))) PRDATA = r_dq_tap[b];
          if (PADDR == (APB_WDQ_OPT_BASE + 12'(b*4)))
            PRDATA = {26'h0, stat_wdq[lsel][b].opt_tap};
        end
    endcase
  end

  //-- CDC: static config PCLK → clk_dfi ──────────────────────────────────────
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      cfg_tx_en   <= 1'b1; cfg_dbi_en <= 1'b0; cfg_dm_dis <= 1'b0;
      cfg_wl      <= 4'd4; cfg_odt_en <= 1'b0;
      cfg_odt_val <= ODT_OFF; cfg_lane_sel <= 2'd0;
      cfg_dqs_tap <= '0;
      for (int b=0; b<N_BITS; b++) cfg_dq_tap[b] <= '0;
    end else begin
      cfg_tx_en    <= r_ctrl[0];
      cfg_dbi_en   <= r_ctrl[1];
      cfg_dm_dis   <= r_ctrl[2];
      cfg_wl       <= r_wl[3:0];
      cfg_odt_en   <= r_odt[0];
      cfg_odt_val  <= odt_t'(r_odt[2:1]);
      cfg_lane_sel <= r_lane_sel[1:0];
      cfg_dqs_tap  <= r_dqs_tap[TX_DQS_TAP_W-1:0];
      for (int b=0; b<N_BITS; b++)
        cfg_dq_tap[b] <= r_dq_tap[b][TX_DQ_TAP_W-1:0];
    end
  end

  //-- Toggle-pulse CDC for one-shot tap write strobes ─────────────────────────
  // DQS tap write
  logic dqs_tog_p, dqs_tog_m, dqs_tog_s, dqs_tog_d;
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) dqs_tog_p<=0;
    else if (apb_wr && (PADDR==APB_DQS_TAP || PADDR==APB_DQS_TAP_WR))
      dqs_tog_p<=~dqs_tog_p;
  end
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin dqs_tog_m<=0; dqs_tog_s<=0; dqs_tog_d<=0; end
    else begin dqs_tog_m<=dqs_tog_p; dqs_tog_s<=dqs_tog_m; dqs_tog_d<=dqs_tog_s; end
  end
  assign cfg_dqs_tap_wr = dqs_tog_s ^ dqs_tog_d;

  // Per-bit DQ tap write strobes
  genvar b;
  generate
    for (b=0; b<N_BITS; b++) begin : g_dq_tog
      logic dq_tog_p, dq_tog_m, dq_tog_s, dq_tog_d;
      always_ff @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) dq_tog_p<=0;
        else if (apb_wr && PADDR==(APB_DQ_TAP_BASE+12'(b*4)))
          dq_tog_p<=~dq_tog_p;
      end
      always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
        if (!rst_dfi_n) begin dq_tog_m<=0; dq_tog_s<=0; dq_tog_d<=0; end
        else begin dq_tog_m<=dq_tog_p; dq_tog_s<=dq_tog_m; dq_tog_d<=dq_tog_s; end
      end
      assign cfg_dq_tap_wr[b] = dq_tog_s ^ dq_tog_d;
    end
  endgenerate

endmodule : lpddr4_wdp_apb


//==============================================================================
// lpddr4_wdp_jtag
// IEEE 1149.1 TAP for write channel
//==============================================================================
module lpddr4_wdp_jtag
  import lpddr4_wdp_pkg::*;
(
  //-- JTAG pins ────────────────────────────────────────────────────────────────
  input  logic  TCK, TMS, TDI,
  output logic  TDO, TDO_OE,
  input  logic  TRST_N,

  //-- Core domain ──────────────────────────────────────────────────────────────
  input  logic  clk_dfi, rst_dfi_n,

  //-- Outputs (clk_dfi) ────────────────────────────────────────────────────────
  output logic        jtag_tx_en,
  output logic        jtag_dbi_en,
  output logic [3:0]  jtag_wl,
  output logic [1:0]  jtag_lane_sel,
  // Tap write
  output logic                    jtag_tap_wr,
  output logic [1:0]              jtag_tap_type,   // 0=DQ 1=DQS
  output logic [TX_DQS_TAP_W-1:0] jtag_tap_code,
  output logic [1:0]              jtag_tap_lane,
  output logic [3:0]              jtag_tap_bit,
  // ODT
  output logic        jtag_odt_en,
  output odt_t        jtag_odt_val,
  // Loopback (bringup)
  output logic        jtag_lpbk_en,

  //-- Status (clk_dfi, for DR capture) ────────────────────────────────────────
  input  logic [N_LANES-1:0]  stat_lane_active,
  input  logic [N_LANES-1:0]  stat_underrun,
  input  tx_state_t            stat_tx_st  [N_LANES-1:0],
  input  wl_result_t           stat_wl     [N_LANES-1:0]
);

  //-- TAP state machine ────────────────────────────────────────────────────────
  typedef enum logic [3:0] {
    ST_RST, ST_IDLE,
    ST_SELDR, ST_CAPDR, ST_SHDR, ST_EX1DR, ST_PAUSDR, ST_EX2DR, ST_UPDDR,
    ST_SELIR, ST_CAPIR, ST_SHIR, ST_EX1IR, ST_PAUSIR, ST_EX2IR, ST_UPDIR
  } tap_st_t;

  tap_st_t st;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) st<=ST_RST;
    else case(st)
      ST_RST:   st<=TMS?ST_RST:ST_IDLE;
      ST_IDLE:  st<=TMS?ST_SELDR:ST_IDLE;
      ST_SELDR: st<=TMS?ST_SELIR:ST_CAPDR;
      ST_CAPDR: st<=TMS?ST_EX1DR:ST_SHDR;
      ST_SHDR:  st<=TMS?ST_EX1DR:ST_SHDR;
      ST_EX1DR: st<=TMS?ST_UPDDR:ST_PAUSDR;
      ST_PAUSDR:st<=TMS?ST_EX2DR:ST_PAUSDR;
      ST_EX2DR: st<=TMS?ST_UPDDR:ST_SHDR;
      ST_UPDDR: st<=TMS?ST_SELDR:ST_IDLE;
      ST_SELIR: st<=TMS?ST_RST:ST_CAPIR;
      ST_CAPIR: st<=TMS?ST_EX1IR:ST_SHIR;
      ST_SHIR:  st<=TMS?ST_EX1IR:ST_SHIR;
      ST_EX1IR: st<=TMS?ST_UPDIR:ST_PAUSIR;
      ST_PAUSIR:st<=TMS?ST_EX2IR:ST_PAUSIR;
      ST_EX2IR: st<=TMS?ST_UPDIR:ST_SHIR;
      ST_UPDIR: st<=TMS?ST_SELDR:ST_IDLE;
      default:  st<=ST_RST;
    endcase
  end

  //-- IR ──────────────────────────────────────────────────────────────────────
  logic [3:0] ir_sh, ir;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) ir_sh<=4'hF;
    else case(st)
      ST_CAPIR: ir_sh<=4'b0001;
      ST_SHIR:  ir_sh<={TDI,ir_sh[3:1]};
      default:;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N)
    if (!TRST_N) ir<=JTAG_IDCODE;
    else if (st==ST_UPDIR) ir<=ir_sh;

  //-- DR registers ─────────────────────────────────────────────────────────────
  // IDCODE
  logic [31:0] idcode_sh;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) idcode_sh<=JTAG_IDCODE_VAL;
    else case(st)
      ST_CAPDR: if(ir==JTAG_IDCODE) idcode_sh<=JTAG_IDCODE_VAL;
      ST_SHDR:  if(ir==JTAG_IDCODE) idcode_sh<={TDI,idcode_sh[31:1]};
      default:;
    endcase
  end

  // BYPASS
  logic bypass_sh;
  always_ff @(posedge TCK or negedge TRST_N)
    if (!TRST_N) bypass_sh<=0;
    else if(st==ST_SHDR&&ir==JTAG_BYPASS) bypass_sh<=TDI;

  // TX_CTRL 16b: [0]:tx_en [1]:dbi_en [5:2]:wl [7:6]:lane_sel
  logic [15:0] txctrl_sh, txctrl_upd; logic txctrl_up;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) txctrl_sh<=16'h11; // tx_en=1, wl=4
    else case(st)
      ST_CAPDR: if(ir==JTAG_TX_CTRL) txctrl_sh<='0;
      ST_SHDR:  if(ir==JTAG_TX_CTRL) txctrl_sh<={TDI,txctrl_sh[15:1]};
      default:;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin txctrl_upd<='0; txctrl_up<=0; end
    else begin txctrl_up<=0;
      if(st==ST_UPDDR&&ir==JTAG_TX_CTRL) begin txctrl_upd<=txctrl_sh; txctrl_up<=1; end
    end
  end

  // TX_STAT 32b read-back
  logic [31:0] txstat_sh;
  logic [31:0] txstat_cap;
  assign txstat_cap = {stat_wl[0].margin, stat_wl[0].opt_tap,
                       stat_underrun, stat_lane_active,
                       stat_tx_st[0], stat_tx_st[1]};
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) txstat_sh<='0;
    else case(st)
      ST_CAPDR: if(ir==JTAG_TX_STAT) txstat_sh<=txstat_cap;
      ST_SHDR:  if(ir==JTAG_TX_STAT) txstat_sh<={TDI,txstat_sh[31:1]};
      default:;
    endcase
  end

  // TAP_WR 24b: [1:0]=type [8:2]=tap [10:9]=lane [14:11]=bit
  logic [23:0] tapwr_sh, tapwr_upd; logic tapwr_up;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) tapwr_sh<='0;
    else case(st)
      ST_CAPDR: if(ir==JTAG_TAP_WR) tapwr_sh<='0;
      ST_SHDR:  if(ir==JTAG_TAP_WR) tapwr_sh<={TDI,tapwr_sh[23:1]};
      default:;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin tapwr_upd<='0; tapwr_up<=0; end
    else begin tapwr_up<=0;
      if(st==ST_UPDDR&&ir==JTAG_TAP_WR) begin tapwr_upd<=tapwr_sh; tapwr_up<=1; end
    end
  end

  // ODT_CTRL 8b: [0]:odt_en [2:1]:odt_val
  logic [7:0] odt_sh, odt_upd; logic odt_up;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) odt_sh<='0;
    else case(st)
      ST_CAPDR: if(ir==JTAG_ODT_CTRL) odt_sh<='0;
      ST_SHDR:  if(ir==JTAG_ODT_CTRL) odt_sh<={TDI,odt_sh[7:1]};
      default:;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin odt_upd<='0; odt_up<=0; end
    else begin odt_up<=0;
      if(st==ST_UPDDR&&ir==JTAG_ODT_CTRL) begin odt_upd<=odt_sh; odt_up<=1; end
    end
  end

  // LPBK 8b: [0]:lpbk_en
  logic [7:0] lpbk_sh, lpbk_upd; logic lpbk_up;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) lpbk_sh<='0;
    else case(st)
      ST_CAPDR: if(ir==JTAG_TX_LPBK) lpbk_sh<='0;
      ST_SHDR:  if(ir==JTAG_TX_LPBK) lpbk_sh<={TDI,lpbk_sh[7:1]};
      default:;
    endcase
  end
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin lpbk_upd<='0; lpbk_up<=0; end
    else begin lpbk_up<=0;
      if(st==ST_UPDDR&&ir==JTAG_TX_LPBK) begin lpbk_upd<=lpbk_sh; lpbk_up<=1; end
    end
  end

  //-- TDO mux ──────────────────────────────────────────────────────────────────
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin TDO<=0; TDO_OE<=0; end
    else begin
      TDO_OE<=(st==ST_SHDR||st==ST_SHIR);
      if (st==ST_SHIR) TDO<=ir_sh[0];
      else case(ir)
        JTAG_IDCODE:  TDO<=idcode_sh[0];
        JTAG_BYPASS:  TDO<=bypass_sh;
        JTAG_TX_CTRL: TDO<=txctrl_sh[0];
        JTAG_TX_STAT: TDO<=txstat_sh[0];
        JTAG_TAP_WR:  TDO<=tapwr_sh[0];
        JTAG_ODT_CTRL:TDO<=odt_sh[0];
        JTAG_TX_LPBK: TDO<=lpbk_sh[0];
        default:      TDO<=bypass_sh;
      endcase
    end
  end

  //-- CDC: TCK → clk_dfi toggle-pulse synchronizers ──────────────────────────
  // TX_CTRL
  logic rc_t,rc_m,rc_s,rc_d;
  always_ff @(posedge TCK or negedge TRST_N)
    if (!TRST_N) rc_t<=0; else if(txctrl_up) rc_t<=~rc_t;
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin rc_m<=0;rc_s<=0;rc_d<=0;
      jtag_tx_en<=1; jtag_dbi_en<=0; jtag_wl<=4'd4; jtag_lane_sel<=0;
    end else begin rc_m<=rc_t;rc_s<=rc_m;rc_d<=rc_s;
      if(rc_s^rc_d) begin
        jtag_tx_en   <=txctrl_upd[0];  jtag_dbi_en<=txctrl_upd[1];
        jtag_wl      <=txctrl_upd[5:2]; jtag_lane_sel<=txctrl_upd[7:6];
      end
    end
  end

  // TAP_WR
  logic tw_t,tw_m,tw_s,tw_d;
  always_ff @(posedge TCK or negedge TRST_N)
    if (!TRST_N) tw_t<=0; else if(tapwr_up) tw_t<=~tw_t;
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin tw_m<=0;tw_s<=0;tw_d<=0;
      jtag_tap_wr<=0; jtag_tap_type<=0; jtag_tap_code<=0;
      jtag_tap_lane<=0; jtag_tap_bit<=0;
    end else begin tw_m<=tw_t;tw_s<=tw_m;tw_d<=tw_s;
      jtag_tap_wr<=1'b0;
      if(tw_s^tw_d) begin
        jtag_tap_wr  <=1'b1; jtag_tap_type<=tapwr_upd[1:0];
        jtag_tap_code<=TX_DQS_TAP_W'(tapwr_upd[8:2]);
        jtag_tap_lane<=tapwr_upd[10:9]; jtag_tap_bit<=tapwr_upd[14:11];
      end
    end
  end

  // ODT
  logic od_t,od_m,od_s,od_d;
  always_ff @(posedge TCK or negedge TRST_N)
    if (!TRST_N) od_t<=0; else if(odt_up) od_t<=~od_t;
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin od_m<=0;od_s<=0;od_d<=0;
      jtag_odt_en<=0; jtag_odt_val<=ODT_OFF;
    end else begin od_m<=od_t;od_s<=od_m;od_d<=od_s;
      if(od_s^od_d) begin jtag_odt_en<=odt_upd[0]; jtag_odt_val<=odt_t'(odt_upd[2:1]); end
    end
  end

  // LPBK
  logic lp_t,lp_m,lp_s,lp_d;
  always_ff @(posedge TCK or negedge TRST_N)
    if (!TRST_N) lp_t<=0; else if(lpbk_up) lp_t<=~lp_t;
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin lp_m<=0;lp_s<=0;lp_d<=0; jtag_lpbk_en<=0; end
    else begin lp_m<=lp_t;lp_s<=lp_m;lp_d<=lp_s;
      if(lp_s^lp_d) jtag_lpbk_en<=lpbk_upd[0];
    end
  end

endmodule : lpddr4_wdp_jtag
