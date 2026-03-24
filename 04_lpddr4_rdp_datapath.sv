//==============================================================================
// File        : lpddr4_rdp_datapath.sv
// Block       : LPDDR4 PHY Read Datapath — Core Datapath Blocks
//
// Modules defined in this file:
//
//  1. lpddr4_rdp_dfi        DFI timing engine: rddata_en pipeline,
//                            gate_req, fifo_ren, dfi_rddata_valid,
//                            rx_en / odt_en generation
//
//  2. lpddr4_vref_dac       Programmable VREF generator (7-bit, 128 steps)
//
//  3. lpddr4_dq_rx          Single DQ bit receiver (VREF comparator model)
//
//  4. lpddr4_dqs_rx         Differential DQS receiver with activity detection
//
//  5. lpddr4_rx_input_lane  Per-lane: 8×DQ + DQS receivers + VREF DAC
//
//  6. lpddr4_dq_delay       Per-bit DQ programmable delay line
//
//  7. lpddr4_dqs_delay      DQS programmable delay line (finer resolution)
//
//  8. lpddr4_rx_delay_lane  Per-lane delay integration
//
//  9. lpddr4_dqs_gate       DQS gate: FSM + ICG cell
//==============================================================================
`include "01_lpddr4_rdp_pkg.sv"

//==============================================================================
// 1. lpddr4_rdp_dfi
//    DFI timing engine (clk_dfi domain)
//
//    All timing derived from dfi_rddata_en shift register:
//
//      en_pipe[0]     = dfi_rddata_en input (newest)
//      en_pipe[RL/2 - PHY_LAT - gate_coarse]  → gate_req (to 2x domain)
//      en_pipe[RL/2 - 2]                       → fifo_ren
//      en_pipe[RL/2 - 1] → hold BL_DFI cycles → dfi_rddata_valid
//
//    DFI read timing (RL=14, DFI half-rate):
//      RL in DDR clocks = 14  →  RL/2 = 7 DFI cycles until data arrives
//      fifo_ren @ cycle 7-2=5 → data read from FIFO
//      valid  @ cycle 7-1=6 for 4 cycles (BL=16 / N_PHASES=4 = 4)
//==============================================================================
module lpddr4_rdp_dfi
  import lpddr4_rdp_pkg::*;
(
  input  logic         clk_dfi, rst_n,

  // DFI from MC
  input  logic         dfi_rddata_en,
  input  logic         dfi_wrdata_en,

  // Config (clk_dfi)
  input  logic [3:0]   cfg_rl,
  input  logic [COARSE_W-1:0] cfg_gate_coarse,
  input  logic         cfg_rx_en,

  // Outputs (clk_dfi domain)
  output logic         gate_req,        // → gate FSM (then synced to 2x)
  output logic         fifo_ren,        // → async FIFO read side
  output logic         dfi_rddata_valid,// → Memory Controller
  output logic         rx_en,           // → DQ/DQS receivers
  output logic         odt_en           // → pad ODT control
);

  // Shift-register pipeline of rddata_en
  logic [RL_DFI_PIPE-1:0] pipe;
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) pipe <= '0;
    else        pipe <= {pipe[RL_DFI_PIPE-2:0], dfi_rddata_en};
  end

  // ── Gate request timing ───────────────────────────────────────────────────
  // Target: open gate gate_coarse tCK before first DQS toggle.
  // DQS toggles RL/2 DFI cycles after rddata_en.
  // Gate should open gate_coarse+PHY_PIPE_LAT cycles earlier.
  logic [3:0] gate_tap;
  always_comb begin
    automatic int base = cfg_rl >> 1;
    automatic int sub  = int'(cfg_gate_coarse) + PHY_PIPE_LAT;
    gate_tap = (base > sub) ? 4'(base - sub) : 4'd0;
  end
  always_ff @(posedge clk_dfi or negedge rst_n)
    gate_req <= rst_n ? pipe[gate_tap] : 1'b0;

  // ── FIFO read enable ─────────────────────────────────────────────────────
  logic [3:0] fifo_tap;
  assign fifo_tap = (cfg_rl>>1) >= 4'd2 ? (cfg_rl>>1) - 4'd2 : 4'd0;
  always_ff @(posedge clk_dfi or negedge rst_n)
    fifo_ren <= rst_n ? pipe[fifo_tap] : 1'b0;

  // ── dfi_rddata_valid — assert for BL_DFI cycles ──────────────────────────
  logic [3:0] valid_tap;
  logic [2:0] valid_hold;
  assign valid_tap = (cfg_rl>>1) >= 4'd1 ? (cfg_rl>>1) - 4'd1 : 4'd0;

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin dfi_rddata_valid<=0; valid_hold<=0; end
    else begin
      dfi_rddata_valid <= 1'b0;
      if (pipe[valid_tap]) begin
        valid_hold       <= 3'(BL_DFI - 1);
        dfi_rddata_valid <= 1'b1;
      end else if (valid_hold > 0) begin
        valid_hold       <= valid_hold - 1;
        dfi_rddata_valid <= 1'b1;
      end
    end
  end

  // ── RX/ODT enable ────────────────────────────────────────────────────────
  logic [4:0] rx_hold;
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin rx_en<=0; odt_en<=0; rx_hold<=0; end
    else begin
      odt_en <= dfi_wrdata_en;
      if (dfi_rddata_en) begin
        rx_en   <= cfg_rx_en;
        rx_hold <= 5'(RL_MAX/2 + BL_DFI + 2);
      end else if (rx_hold > 0) begin
        rx_hold <= rx_hold - 1;
        rx_en   <= cfg_rx_en & (rx_hold > 1);
      end else begin
        rx_en <= 1'b0;
      end
    end
  end

endmodule : lpddr4_rdp_dfi


//==============================================================================
// 2. lpddr4_vref_dac
//    Programmable VREF for DQ comparators.
//    7-bit, 128 steps. Range: ~10%–43% VDDQ. Step: ~0.5% VDDQ (5.5 mV).
//    In silicon: resistor-ladder DAC + unity-gain output buffer.
//==============================================================================
module lpddr4_vref_dac
  import lpddr4_rdp_pkg::*;
(
  input  logic                  clk_dfi, rst_n,
  input  logic [VREF_W-1:0]    vref_code,     // global VREF code
  input  logic                  vref_wr,       // load strobe (1-cycle pulse)
  input  logic                  vref_en,       // power enable
  input  logic [VREF_W-1:0]    pin_vref  [N_BITS-1:0],
  input  logic [N_BITS-1:0]    pin_vref_wr,   // per-bit load strobes
  input  logic                  pin_vref_en,   // use per-bit VREF
  output logic [VREF_W-1:0]    vref_out,       // active global code
  output logic [VREF_W-1:0]    pin_vref_out [N_BITS-1:0],
  output logic                  vref_ready,    // DAC output settled
  output logic                  vref_err       // code out of range
);
  logic [VREF_W-1:0] vref_r, pin_r [N_BITS-1:0];
  logic [4:0]        settle;

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      vref_r    <= VREF_W'(VREF_NOMINAL);
      settle    <= '0;
      vref_ready<= 1'b0;
      for (int b=0; b<N_BITS; b++) pin_r[b] <= VREF_W'(VREF_NOMINAL);
    end else begin
      for (int b=0; b<N_BITS; b++)
        if (pin_vref_wr[b] && vref_en) pin_r[b] <= pin_vref[b];
      if (vref_wr && vref_en) begin
        vref_r    <= vref_code;
        settle    <= 5'(VREF_SETTLE);
        vref_ready<= 1'b0;
      end else if (settle > 0) begin
        settle    <= settle - 1;
        if (settle == 5'd1) vref_ready <= vref_en;
      end else vref_ready <= vref_en;
      if (!vref_en) vref_ready <= 1'b0;
    end
  end

  assign vref_out     = vref_r;
  assign pin_vref_out = pin_r;
  assign vref_err     = vref_en && (vref_r < VREF_W'(VREF_MIN) ||
                                     vref_r > VREF_W'(VREF_MAX));
endmodule : lpddr4_vref_dac


//==============================================================================
// 3. lpddr4_dq_rx
//    Single DQ bit VREF-based comparator.
//    Silicon: StrongARM latch, ~100–150 ps propagation delay.
//    RTL model: registered 1-cycle path on clk_2x.
//==============================================================================
module lpddr4_dq_rx
  import lpddr4_rdp_pkg::*;
(
  input  logic        clk_2x, rst_n,
  input  logic        dq_pad,
  input  logic [VREF_W-1:0] vref_code,  // drives analog reference terminal
  input  logic        rx_en, odt_en,
  input  odt_t        odt_val,
  output logic        dq_out,
  output logic        dq_valid
);
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) dq_out <= 1'b0;
    else if (rx_en && !odt_en) dq_out <= dq_pad;
  end
  assign dq_valid = rx_en & ~odt_en;
endmodule : lpddr4_dq_rx


//==============================================================================
// 4. lpddr4_dqs_rx
//    Differential DQS receiver with preamble / postamble / burst detection.
//    Silicon: CML differential amplifier → CMOS buffer, BW ≥ 2.5 GHz.
//==============================================================================
module lpddr4_dqs_rx
  import lpddr4_rdp_pkg::*;
(
  input  logic  clk_2x, rst_n,
  input  logic  dqs_p, dqs_n,      // differential pair from pad cell
  input  logic  rx_en, term_en,
  output logic  dqs_se,             // single-ended DQS → delay line
  output logic  dqs_valid,
  output logic  preamble_det,       // DQS held LOW (2tCK before burst)
  output logic  postamble_det,      // DQS back LOW after burst
  output logic  burst_active        // DQS is toggling
);
  // Differential decode: HIGH when DQS+ driven, LOW when DQS-
  logic diff, d1, d2;
  assign diff = rx_en ? (dqs_p & ~dqs_n) : 1'b0;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin d1<=0; d2<=0; end
    else begin d1<=diff; d2<=d1; end
  end

  // Burst: active for 12 cycles after any edge
  logic [3:0] act_cnt;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin act_cnt<=0; burst_active<=0; end
    else begin
      if (d1^d2) begin act_cnt<=4'd12; burst_active<=1; end
      else if (act_cnt>0) begin
        act_cnt<=act_cnt-1;
        if (act_cnt==1) burst_active<=0;
      end
    end
  end

  // Preamble: DQS=LOW for ≥ PRE_MIN_CYC after rx_en
  logic [2:0] lo_cnt;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin lo_cnt<=0; preamble_det<=0; end
    else if (rx_en && !diff && !burst_active) begin
      if (lo_cnt < 3'd7) lo_cnt<=lo_cnt+1;
      preamble_det <= (lo_cnt >= 3'(PRE_MIN_CYC));
    end else begin lo_cnt<=0; preamble_det<=0; end
  end

  // Postamble: burst just fell and DQS is now low
  logic ba_d1;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin ba_d1<=0; postamble_det<=0; end
    else begin ba_d1<=burst_active; postamble_det<=ba_d1&~burst_active&~diff&rx_en; end
  end

  assign dqs_se    = diff;
  assign dqs_valid = rx_en;
endmodule : lpddr4_dqs_rx


//==============================================================================
// 5. lpddr4_rx_input_lane
//    Per-lane input stage: 8× DQ + DQS + VREF DAC.
//==============================================================================
module lpddr4_rx_input_lane
  import lpddr4_rdp_pkg::*;
(
  input  logic                  clk_2x, clk_dfi, rst_n,
  // Pads
  input  logic [N_BITS-1:0]    dq_pad,
  input  logic                  dqs_p_pad, dqs_n_pad,
  // Controls
  input  logic                  rx_en, odt_en,
  input  odt_t                  odt_val,
  // VREF
  input  logic [VREF_W-1:0]    vref_code,
  input  logic                  vref_wr,
  input  logic [VREF_W-1:0]    pin_vref  [N_BITS-1:0],
  input  logic [N_BITS-1:0]    pin_vref_wr,
  input  logic                  pin_vref_en,
  input  logic                  vref_en,
  // Digital outputs → delay lines
  output logic [N_BITS-1:0]    dq_out,
  output logic [N_BITS-1:0]    dq_valid,
  output logic                  dqs_se,
  output logic                  dqs_valid,
  output logic                  preamble_det,
  output logic                  postamble_det,
  output logic                  burst_active,
  // Status
  output logic                  vref_ready,
  output logic                  vref_err
);
  logic [VREF_W-1:0] vref_act, pin_vref_act [N_BITS-1:0];

  lpddr4_vref_dac u_vref (
    .clk_dfi(clk_dfi), .rst_n(rst_n),
    .vref_code(vref_code), .vref_wr(vref_wr), .vref_en(vref_en),
    .pin_vref(pin_vref), .pin_vref_wr(pin_vref_wr), .pin_vref_en(pin_vref_en),
    .vref_out(vref_act), .pin_vref_out(pin_vref_act),
    .vref_ready(vref_ready), .vref_err(vref_err)
  );

  genvar b;
  generate
    for (b=0; b<N_BITS; b++) begin : g_dq
      lpddr4_dq_rx u_dq (
        .clk_2x(clk_2x), .rst_n(rst_n),
        .dq_pad(dq_pad[b]),
        .vref_code(pin_vref_en ? pin_vref_act[b] : vref_act),
        .rx_en(rx_en), .odt_en(odt_en), .odt_val(odt_val),
        .dq_out(dq_out[b]), .dq_valid(dq_valid[b])
      );
    end
  endgenerate

  lpddr4_dqs_rx u_dqs (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dqs_p(dqs_p_pad), .dqs_n(dqs_n_pad),
    .rx_en(rx_en), .term_en(odt_en),
    .dqs_se(dqs_se), .dqs_valid(dqs_valid),
    .preamble_det(preamble_det), .postamble_det(postamble_det),
    .burst_active(burst_active)
  );
endmodule : lpddr4_rx_input_lane


//==============================================================================
// 6. lpddr4_dq_delay
//    Per-bit DQ programmable delay line: 64 taps × ~10 ps = 0–630 ps.
//    Silicon: chain of 64 matched inverter-pairs with output-tap MUX tree.
//    RTL model: shift register; each stage = 1 clk_2x cycle.
//==============================================================================
module lpddr4_dq_delay
  import lpddr4_rdp_pkg::*;
(
  input  logic              clk_2x, rst_n,
  input  logic              dq_in,
  input  logic [DQ_TAP_W-1:0] tap,
  input  logic              tap_wr,      // load tap code (1-cycle pulse)
  input  logic              bypass,      // bypass = no delay
  output logic              dq_out,
  output logic              updating     // tap change in progress
);
  localparam int D = 1 << DQ_TAP_W; // 64

  logic [D-1:0]       chain;
  logic [DQ_TAP_W-1:0] tap_r;
  logic                upd_d;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin tap_r<=0; upd_d<=0; updating<=0; end
    else begin
      upd_d    <= tap_wr;
      updating <= tap_wr | upd_d;
      if (tap_wr) tap_r <= tap;
    end
  end
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) chain <= '0;
    else        chain <= {chain[D-2:0], dq_in};
  end
  assign dq_out = (bypass || tap_r=='0) ? dq_in : chain[tap_r-1];
endmodule : lpddr4_dq_delay


//==============================================================================
// 7. lpddr4_dqs_delay
//    DQS delay line: 128 taps × ~8 ps = 0–1016 ps (> 2 tCK at 4266).
//    Must span full tDQSCK range to enable DQS centering in the data eye.
//==============================================================================
module lpddr4_dqs_delay
  import lpddr4_rdp_pkg::*;
(
  input  logic               clk_2x, rst_n,
  input  logic               dqs_in,
  input  logic [DQS_TAP_W-1:0] tap,
  input  logic               tap_wr,
  input  logic               bypass,
  output logic               dqs_out,
  output logic               updating
);
  localparam int D = 1 << DQS_TAP_W; // 128

  logic [D-1:0]        chain;
  logic [DQS_TAP_W-1:0] tap_r;
  logic                 upd_d;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin tap_r<=0; upd_d<=0; updating<=0; end
    else begin upd_d<=tap_wr; updating<=tap_wr|upd_d; if(tap_wr) tap_r<=tap; end
  end
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) chain<='0;
    else        chain<={chain[D-2:0], dqs_in};
  end
  assign dqs_out = (bypass || tap_r=='0) ? dqs_in : chain[tap_r-1];
endmodule : lpddr4_dqs_delay


//==============================================================================
// 8. lpddr4_rx_delay_lane
//    Per-lane delay stage: 8× DQ delay + 1× DQS delay.
//==============================================================================
module lpddr4_rx_delay_lane
  import lpddr4_rdp_pkg::*;
(
  input  logic                   clk_2x, rst_n,
  // Inputs from receivers
  input  logic [N_BITS-1:0]     dq_in,
  input  logic                   dqs_in,
  // Tap config
  input  logic [DQ_TAP_W-1:0]   dq_tap  [N_BITS-1:0],
  input  logic [N_BITS-1:0]     dq_tap_wr,
  input  logic                   dq_bypass,
  input  logic [DQS_TAP_W-1:0]  dqs_tap,
  input  logic                   dqs_tap_wr,
  input  logic                   dqs_bypass,
  // Outputs to gate / capture
  output logic [N_BITS-1:0]     dq_out,
  output logic                   dqs_out,       // → gate ICG
  // Status
  output logic [N_BITS-1:0]     dq_updating,
  output logic                   dqs_updating
);
  genvar b;
  generate
    for (b=0; b<N_BITS; b++) begin : g_dqdly
      lpddr4_dq_delay u_dly (
        .clk_2x(clk_2x), .rst_n(rst_n),
        .dq_in(dq_in[b]), .tap(dq_tap[b]),
        .tap_wr(dq_tap_wr[b]), .bypass(dq_bypass),
        .dq_out(dq_out[b]), .updating(dq_updating[b])
      );
    end
  endgenerate

  lpddr4_dqs_delay u_dqs (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dqs_in(dqs_in), .tap(dqs_tap),
    .tap_wr(dqs_tap_wr), .bypass(dqs_bypass),
    .dqs_out(dqs_out), .updating(dqs_updating)
  );
endmodule : lpddr4_rx_delay_lane


//==============================================================================
// 9. lpddr4_dqs_gate
//    DQS gate: FSM + ICG (integrated clock gate) cell.
//
//  Signal flow:
//    gate_req (DFI clk) ──[CDC]──► gate_req_2x
//    gate_req_2x + preamble_det ──► FSM → gate_open
//    dqs_delayed ──AND(gate_open)──► dqs_gated → capture FFs
//
//  Gate timing:
//    Gate opens during preamble (DQS=LOW), capturing with no glitch.
//    Gate stays open for BL half-cycles then closes in postamble.
//
//  JTAG override:
//    force_en=1: gate_open = force_val (debug/bringup use)
//==============================================================================
module lpddr4_dqs_gate
  import lpddr4_rdp_pkg::*;
(
  // Clocks
  input  logic       clk_dfi,      // for CDC input side
  input  logic       clk_2x,       // gate FSM lives here
  input  logic       rst_n,

  // DFI timing engine → gate request (clk_dfi domain)
  input  logic       gate_req_dfi,  // 1-cycle pulse from lpddr4_rdp_dfi

  // DQS activity (clk_2x domain, from DQS receiver)
  input  logic       preamble_det,
  input  logic       postamble_det,
  input  logic       burst_active,

  // DQS after delay line (clk_2x)
  input  logic       dqs_delayed,

  // JTAG debug override (clk_dfi, then synced internally)
  input  logic       jtag_force_en,
  input  logic       jtag_force_val,

  // Outputs (clk_2x)
  output logic       gate_open,     // to ICG enable input
  output logic       dqs_gated,     // gated DQS → capture FFs (clock)
  output gate_state_t gate_state,   // FSM state (APB/JTAG read-back)
  output logic       gate_err       // timeout: no DQS after request
);

  //── CDC: gate_req_dfi (clk_dfi pulse) → clk_2x one-shot ──────────────────
  logic req_tog_dfi, req_tog_m, req_tog_s, req_tog_d;

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) req_tog_dfi <= 0;
    else if (gate_req_dfi) req_tog_dfi <= ~req_tog_dfi;
  end
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin req_tog_m<=0; req_tog_s<=0; req_tog_d<=0; end
    else begin req_tog_m<=req_tog_dfi; req_tog_s<=req_tog_m; req_tog_d<=req_tog_s; end
  end
  wire gate_req_2x = req_tog_s ^ req_tog_d;  // 1-cycle pulse in clk_2x

  //── CDC: JTAG force override ──────────────────────────────────────────────
  logic jfe_s1, jfe_s2, jfv_s1, jfv_s2;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin jfe_s1<=0; jfe_s2<=0; jfv_s1<=0; jfv_s2<=0; end
    else begin jfe_s1<=jtag_force_en; jfe_s2<=jfe_s1; jfv_s1<=jtag_force_val; jfv_s2<=jfv_s1; end
  end

  //── Gate FSM (clk_2x domain) ──────────────────────────────────────────────
  gate_state_t st;
  logic [5:0] burst_cnt;
  logic [3:0] post_cnt;
  logic [4:0] wdg_cnt;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      st        <= GS_IDLE;
      gate_open <= 1'b0;
      gate_err  <= 1'b0;
      burst_cnt <= '0;
      post_cnt  <= '0;
      wdg_cnt   <= '0;
    end else begin
      // JTAG debug override takes priority
      if (jfe_s2) begin
        gate_open <= jfv_s2;
        // Keep FSM running underneath for state visibility
      end

      case (st)
        GS_IDLE: begin
          gate_open <= jfe_s2 ? jfv_s2 : 1'b0;
          gate_err  <= 1'b0;
          if (gate_req_2x) begin
            st      <= GS_WAIT_PRE;
            wdg_cnt <= 5'(GATE_WDG);
          end
        end

        GS_WAIT_PRE: begin
          // Countdown: wait for preamble or timeout
          if (preamble_det) begin
            st <= GS_PREAMBLE;
          end else if (wdg_cnt == 0) begin
            gate_err <= 1'b1;
            st       <= GS_ERROR;
          end else begin
            wdg_cnt <= wdg_cnt - 1;
          end
        end

        GS_PREAMBLE: begin
          // DQS is LOW — safe to open gate now
          gate_open <= jfe_s2 ? jfv_s2 : 1'b1;
          burst_cnt <= 6'(BL);   // BL half-cycles to count
          st        <= GS_OPEN;
        end

        GS_OPEN: begin
          gate_open <= jfe_s2 ? jfv_s2 : 1'b1;
          if (burst_cnt == 0) begin
            post_cnt <= 4'(POST_DRAIN);
            st       <= GS_POSTAMBLE;
          end else burst_cnt <= burst_cnt - 1;
        end

        GS_POSTAMBLE: begin
          gate_open <= jfe_s2 ? jfv_s2 : 1'b1;
          if (post_cnt == 0) st <= GS_CLOSE;
          else post_cnt <= post_cnt - 1;
        end

        GS_CLOSE: begin
          gate_open <= jfe_s2 ? jfv_s2 : 1'b0;
          st <= GS_IDLE;
        end

        GS_ERROR: begin
          gate_open <= 1'b0;
          if (gate_req_2x) begin  // retry on next request
            gate_err <= 1'b0;
            st <= GS_WAIT_PRE;
            wdg_cnt <= 5'(GATE_WDG);
          end
        end

        default: st <= GS_IDLE;
      endcase
    end
  end

  assign gate_state = st;

  //── ICG (integrated clock gate) ─────────────────────────────────────────
  // In silicon: latch-based ICG cell — enable held stable on DQS=low phase.
  // RTL model: AND gate (safe because gate_open changes synchronously to 2x).
  assign dqs_gated = dqs_delayed & gate_open;

endmodule : lpddr4_dqs_gate
