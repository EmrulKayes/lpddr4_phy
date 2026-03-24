//==============================================================================
// File        : lpddr4_rdp_top.sv
// Block       : LPDDR4 PHY Read Datapath — Per-Lane + Top-Level Integration
//
// Modules:
//  1. lpddr4_dfi_output     DFI read data output interface (DBI decode, mux)
//  2. lpddr4_rdp_lane       Complete single byte lane read datapath
//  3. lpddr4_rdp_top        Full 4-lane top with APB, JTAG, DFI interface
//
// ============================================================================
// Complete signal chain per lane (DFI → Pads direction):
//
//   DFI rddata_en ──► [DFI Timing Engine]
//                         │ gate_req  ──► [DQS Gate FSM] ──► gate_open
//                         │ fifo_ren  ──────────────────────────────────────►
//                         │ rx_en     ──► [Input Receivers]
//                         │ odt_en    ──► [Input Receivers / Pad]
//
//   [VREF DAC] ──► DQ threshold ──► [DQ Receiver × 8] ──► [DQ Delay × 8]
//   [DQS Receiver] ──────────────► [DQS Delay] ──► [Gate ICG] ──► dqs_gated
//                                                            ↓
//   dq_delayed[7:0] ──► [Rise FF / Fall FF] (clocked by dqs_gated)
//                              ↓
//                       [2:4 Deser] (DQS clock domain)
//                              ↓
//                       [CDC DQS→2x]
//                              ↓ (clk_2x domain)
//                       [Async FIFO write] ══════════════╗
//                                                 (clk_dfi)
//                                          [Async FIFO read]
//                                                        ↓
//                                          [DFI Output Mux + DBI decode]
//                                                        ↓
//   dfi_rddata[127:0], dfi_rddata_valid ──► Memory Controller
//
// APB / JTAG:
//   Both interfaces converge on the same config registers in clk_dfi domain.
//   Priority: JTAG tap_wr > APB cfg_dq_tap_wr (JTAG is lower bandwidth,
//   higher priority for bringup override).
//==============================================================================
`include "01_lpddr4_rdp_pkg.sv"

//==============================================================================
// 1. lpddr4_dfi_output
//    Assembles per-lane FIFO read data into DFI 128-bit bus.
//    Applies DBI (Data Bus Inversion) decode per phase per lane.
//    Drives dfi_rddata and dfi_rddata_valid to the Memory Controller.
//==============================================================================
module lpddr4_dfi_output
  import lpddr4_rdp_pkg::*;
(
  input  logic                   clk_dfi, rst_n,
  // Per-lane FIFO data (clk_dfi)
  input  logic [FIFO_DATA_W-1:0] lane_rdata   [N_LANES-1:0],
  input  logic [N_LANES-1:0]    lane_rempty,
  input  logic                   fifo_ren,
  // DBI
  input  logic                   dbi_en,
  input  logic [N_LANES-1:0]    dbi_dm [N_PHASES-1:0],  // DM bit per lane per phase
  // dfi_rddata_valid timing
  input  logic                   dfi_rddata_valid_in,
  // DFI outputs
  output logic [N_BITS*N_LANES*N_PHASES-1:0] dfi_rddata,
  output logic                   dfi_rddata_valid,
  output logic [N_LANES-1:0]    dfi_rddata_dnv,  // data not valid (underflow)
  // Error
  output logic                   rd_err
);

  function automatic logic [N_BITS-1:0] dbi_dec(
    input logic [N_BITS-1:0] d, input logic dm
  );
    return dm ? ~d : d;
  endfunction

  logic [N_BITS-1:0] phase [N_PHASES-1:0][N_LANES-1:0];

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      dfi_rddata        <= '0;
      dfi_rddata_valid  <= 1'b0;
      dfi_rddata_dnv    <= '0;
      rd_err            <= 1'b0;
    end else begin
      dfi_rddata_valid  <= dfi_rddata_valid_in;
      dfi_rddata_dnv    <= '0;
      rd_err            <= 1'b0;

      if (fifo_ren) begin
        for (int l = 0; l < N_LANES; l++) begin
          // Unpack 4 phases from FIFO word (P0 at LSB)
          for (int p = 0; p < N_PHASES; p++) begin
            automatic logic [N_BITS-1:0] raw;
            raw = lane_rdata[l][p*N_BITS +: N_BITS];
            // DBI decode: if DM bit for this phase+lane is set, invert all 8 bits
            phase[p][l] = dbi_en ? dbi_dec(raw, dbi_dm[p][l]) : raw;
            // Pack into DFI bus: bits [p*N_LANES*N_BITS + l*N_BITS +: N_BITS]
            dfi_rddata[p*N_LANES*N_BITS + l*N_BITS +: N_BITS] <= phase[p][l];
          end
          // Flag FIFO underflow
          if (lane_rempty[l]) begin
            dfi_rddata_dnv[l] <= 1'b1;
            rd_err            <= 1'b1;
          end
        end
      end
    end
  end

endmodule : lpddr4_dfi_output


//==============================================================================
// 2. lpddr4_rdp_lane
//    Complete single byte lane read datapath.
//    Integrates every stage from the pad to the FIFO output in clk_dfi domain.
//==============================================================================
module lpddr4_rdp_lane
  import lpddr4_rdp_pkg::*;
#(parameter int LANE_IDX = 0)
(
  //── Clocks and reset ────────────────────────────────────────────────────────
  input  logic               clk_2x,
  input  logic               clk_dfi,
  input  logic               rst_n,

  //── Pad inputs ───────────────────────────────────────────────────────────────
  input  logic [N_BITS-1:0]  dq_pad,
  input  logic               dqs_p_pad,
  input  logic               dqs_n_pad,

  //── DFI control (clk_dfi) ────────────────────────────────────────────────────
  input  logic               dfi_rddata_en,
  input  logic               dfi_wrdata_en,

  //── Per-lane configuration (clk_dfi) ─────────────────────────────────────────
  input  lane_cfg_t          cfg,

  //── FIFO read side (clk_dfi, driven by DFI timing engine) ────────────────────
  input  logic               fifo_ren,
  output logic [FIFO_DATA_W-1:0] lane_rdata,
  output logic               lane_rempty,

  //── Status (clk_dfi) ─────────────────────────────────────────────────────────
  output fifo_stat_t         fifo_stat,
  output gate_state_t        gate_state,
  output logic               gate_err,
  output logic               vref_ready,
  output logic               vref_err,
  output logic               fifo_overflow,
  output logic               fifo_underflow,

  //── Debug visibility (mixed domains, for APB/JTAG read-back) ─────────────────
  output logic [N_BITS-1:0]  dbg_dq_rise,
  output logic [N_BITS-1:0]  dbg_dq_fall,
  output logic               dbg_burst_active,
  output logic               dbg_preamble_det
);

  //── Internal wires ────────────────────────────────────────────────────────────
  // DFI timing engine outputs
  logic gate_req_dfi, fifo_ren_int;
  // (fifo_ren_int from DFI engine but top overrides; use external fifo_ren)
  logic rx_en, odt_en;

  // Receiver outputs
  logic [N_BITS-1:0] dq_rx;
  logic              dqs_se;
  logic              preamble_det, postamble_det, burst_active;

  // Delay outputs
  logic [N_BITS-1:0] dq_delayed;
  logic              dqs_delayed;

  // Gate outputs
  logic gate_open;
  logic dqs_gated;

  //── Stage 1: DFI timing engine ────────────────────────────────────────────────
  lpddr4_rdp_dfi u_dfi (
    .clk_dfi(clk_dfi),        .rst_n(rst_n),
    .dfi_rddata_en(dfi_rddata_en), .dfi_wrdata_en(dfi_wrdata_en),
    .cfg_rl(cfg.rl),           .cfg_gate_coarse(cfg.gate_coarse),
    .cfg_rx_en(1'b1),          // always on when instantiated
    .gate_req(gate_req_dfi),   .fifo_ren(fifo_ren_int),
    .dfi_rddata_valid(),        // not used here (driven at top level)
    .rx_en(rx_en),             .odt_en(odt_en)
  );

  //── Stage 2: Input receivers (VREF DAC + DQ×8 + DQS) ─────────────────────────
  lpddr4_rx_input_lane u_input (
    .clk_2x(clk_2x), .clk_dfi(clk_dfi), .rst_n(rst_n),
    .dq_pad(dq_pad), .dqs_p_pad(dqs_p_pad), .dqs_n_pad(dqs_n_pad),
    .rx_en(rx_en), .odt_en(odt_en), .odt_val(ODT_80),
    .vref_code(cfg.vref), .vref_wr(1'b0),
    .pin_vref(cfg.pin_vref), .pin_vref_wr('0),
    .pin_vref_en(cfg.pin_vref_en), .vref_en(1'b1),
    .dq_out(dq_rx), .dq_valid(),
    .dqs_se(dqs_se), .dqs_valid(),
    .preamble_det(preamble_det), .postamble_det(postamble_det),
    .burst_active(burst_active),
    .vref_ready(vref_ready), .vref_err(vref_err)
  );
  assign dbg_burst_active = burst_active;
  assign dbg_preamble_det = preamble_det;

  //── Stage 3: Delay lines (DQ×8 + DQS) ────────────────────────────────────────
  lpddr4_rx_delay_lane u_delay (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dq_in(dq_rx), .dqs_in(dqs_se),
    .dq_tap(cfg.dq_tap), .dq_tap_wr('0), .dq_bypass(1'b0),
    .dqs_tap(cfg.dqs_tap), .dqs_tap_wr(1'b0), .dqs_bypass(1'b0),
    .dq_out(dq_delayed), .dqs_out(dqs_delayed),
    .dq_updating(), .dqs_updating()
  );

  //── Stage 4: DQS Gate FSM + ICG ───────────────────────────────────────────────
  lpddr4_dqs_gate u_gate (
    .clk_dfi(clk_dfi), .clk_2x(clk_2x), .rst_n(rst_n),
    .gate_req_dfi(gate_req_dfi),
    .preamble_det(preamble_det), .postamble_det(postamble_det),
    .burst_active(burst_active),
    .dqs_delayed(dqs_delayed),
    .jtag_force_en(1'b0), .jtag_force_val(1'b0),
    .gate_open(gate_open), .dqs_gated(dqs_gated),
    .gate_state(gate_state), .gate_err(gate_err)
  );

  //── Stage 5: DDR capture → 2:4 deser → CDC DQS/2x → async FIFO ──────────────
  lpddr4_rx_capture_lane u_capture (
    .dqs_gated(dqs_gated),
    .clk_2x(clk_2x), .clk_dfi(clk_dfi), .rst_n(rst_n),
    .dq_delayed(dq_delayed),
    .gate_open(gate_open),
    .fifo_ren(fifo_ren),        // use external (from top-level timing engine)
    .lane_rdata(lane_rdata),    .lane_rempty(lane_rempty),
    .lane_stat(fifo_stat),
    .dbg_dq_rise(dbg_dq_rise), .dbg_dq_fall(dbg_dq_fall),
    .dbg_deser_valid()
  );

  assign fifo_overflow  = fifo_stat.overflow;
  assign fifo_underflow = fifo_stat.underflow;

endmodule : lpddr4_rdp_lane


//==============================================================================
// 3. lpddr4_rdp_top
//    Full 4-lane LPDDR4 PHY Read Channel Top-Level
//
//    External interfaces:
//      Pad side  : DQ[31:0], DQS+[3:0], DQS-[3:0]  (one set per lane)
//      DFI side  : dfi_rddata[127:0], dfi_rddata_valid, dfi_rddata_en
//      APB       : AMBA APB3 slave (PCLK domain)
//      JTAG      : IEEE 1149.1 TAP (TCK domain)
//      Clocks    : clk_2x (2133 MHz), clk_dfi (1066 MHz), PCLK, TCK
//
//    Assumed external blocks (not instantiated here):
//      • PLL:  generates clk_2x and clk_dfi from reference
//      • DLL:  per-lane DQS phase detector (output fed to delay line controls)
//      • IO:   pad ring (tri-state buffers for DQ, diff buffers for DQS)
//      • Init: lpddr4_phy_init_top (drives training values into lane_cfg)
//==============================================================================
module lpddr4_rdp_top
  import lpddr4_rdp_pkg::*;
(
  //============================================================================
  // Clocks and resets
  //============================================================================
  input  logic          clk_2x,      // 2133 MHz full-rate core clock (from PLL)
  input  logic          clk_dfi,     // 1066 MHz DFI half-rate clock  (from PLL)
  input  logic          rst_n,       // synchronous active-low, all domains

  //============================================================================
  // APB Slave Interface (PCLK domain)
  //============================================================================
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

  //============================================================================
  // JTAG Interface (TCK domain)
  //============================================================================
  input  logic          TCK,
  input  logic          TMS,
  input  logic          TDI,
  output logic          TDO,
  output logic          TDO_OE,
  input  logic          TRST_N,

  //============================================================================
  // Pad Interface — per-lane (from DRAM, via IO ring)
  //============================================================================
  input  logic [N_BITS-1:0] dq_pad    [N_LANES-1:0],  // DQ pads
  input  logic              dqs_p_pad [N_LANES-1:0],  // DQS+ pads
  input  logic              dqs_n_pad [N_LANES-1:0],  // DQS- pads

  //============================================================================
  // DFI Interface — from/to Memory Controller (clk_dfi domain)
  //============================================================================
  input  logic          dfi_rddata_en,   // MC initiates read (RL cycles ahead)
  input  logic          dfi_wrdata_en,   // MC initiates write (ODT control)

  // Read data output to Memory Controller
  output logic [N_BITS*N_LANES*N_PHASES-1:0] dfi_rddata,  // 128 bits
  output logic          dfi_rddata_valid,
  output logic [N_LANES-1:0] dfi_rddata_dnv, // data-not-valid per lane

  //============================================================================
  // Training configuration interface (from lpddr4_phy_init_top)
  // Written by the init/training controller after sweep completion.
  // Read by this block to configure delay taps, gate timing, VREF.
  //============================================================================
  input  lane_cfg_t     train_cfg [N_LANES-1:0],

  //============================================================================
  // DBI information (from write datapath / DM capture)
  // DM pins carry DBI bit; write datapath captures them and feeds here.
  //============================================================================
  input  logic [N_LANES-1:0] dbi_dm [N_PHASES-1:0],

  //============================================================================
  // Status outputs (clk_dfi domain) — to Init controller, system monitor
  //============================================================================
  output logic [N_LANES-1:0] o_gate_err,
  output logic [N_LANES-1:0] o_fifo_ov,
  output logic [N_LANES-1:0] o_fifo_un,
  output logic [N_LANES-1:0] o_vref_rdy,
  output logic [N_LANES-1:0] o_vref_err,
  output logic               o_rd_err
);

  //============================================================================
  // Merged configuration: APB takes precedence over training_cfg for
  // APB-written fields; JTAG tap_wr takes precedence over APB for tap codes.
  // In practice: training writes lane_cfg via APB during init, then
  // APB remains as read/write interface for tuning at runtime.
  //============================================================================
  // For this top, we use APB-registered config directly (training engine
  // writes to APB registers which forward to clk_dfi config outputs).

  //============================================================================
  // APB config outputs
  //============================================================================
  logic          apb_rx_en, apb_dbi_en;
  logic [3:0]    apb_rl;
  logic [COARSE_W-1:0] apb_gate_coarse;
  logic [DQS_TAP_W-1:0] apb_gate_fine;
  logic [1:0]    apb_lane_sel;
  logic [VREF_W-1:0]  apb_vref;
  logic          apb_vref_wr;
  logic          apb_pin_vref_en;
  logic [VREF_W-1:0]  apb_pin_vref [N_BITS-1:0];
  logic [N_BITS-1:0] apb_pin_vref_wr;
  logic [DQS_TAP_W-1:0] apb_dqs_tap;
  logic          apb_dqs_tap_wr;
  logic [DQ_TAP_W-1:0] apb_dq_tap [N_BITS-1:0];
  logic [N_BITS-1:0] apb_dq_tap_wr;
  logic [FIFO_PTR_W-1:0] apb_fifo_ofs;

  //============================================================================
  // JTAG config outputs
  //============================================================================
  logic          jtag_rx_en, jtag_dbi_en;
  logic [3:0]    jtag_rl;
  logic [1:0]    jtag_lane_sel;
  logic          jtag_tap_wr;
  logic [1:0]    jtag_tap_type;
  logic [DQS_TAP_W-1:0] jtag_tap_code;
  logic [1:0]    jtag_tap_lane;
  logic [3:0]    jtag_tap_bit;
  logic          jtag_vref_wr;
  logic [VREF_W-1:0] jtag_vref_code;
  logic [1:0]    jtag_vref_lane;
  logic [3:0]    jtag_vref_bit;
  logic          jtag_force_en, jtag_force_val;

  //============================================================================
  // Per-lane status
  //============================================================================
  fifo_stat_t   fifo_stat   [N_LANES-1:0];
  gate_state_t  gate_st     [N_LANES-1:0];
  logic [N_LANES-1:0] gate_err_v, fifo_ov_v, fifo_un_v, vref_rdy_v, vref_err_v;
  eye_t         eye_stat    [N_LANES-1:0][N_BITS-1:0];  // stub (from training)

  //============================================================================
  // Per-lane FIFO and DFI assembly
  //============================================================================
  logic [FIFO_DATA_W-1:0] lane_rdata  [N_LANES-1:0];
  logic [N_LANES-1:0]     lane_rempty;
  logic                   fifo_ren;
  logic                   dfi_rddata_valid_int;

  //============================================================================
  // APB slave
  //============================================================================
  lpddr4_rdp_apb u_apb (
    .PCLK(PCLK), .PRESETn(PRESETn),
    .PADDR(PADDR), .PSEL(PSEL), .PENABLE(PENABLE),
    .PWRITE(PWRITE), .PWDATA(PWDATA),
    .PRDATA(PRDATA), .PREADY(PREADY), .PSLVERR(PSLVERR),
    .clk_dfi(clk_dfi), .rst_dfi_n(rst_n),
    .cfg_rx_en(apb_rx_en),          .cfg_dbi_en(apb_dbi_en),
    .cfg_rl(apb_rl),                .cfg_gate_coarse(apb_gate_coarse),
    .cfg_gate_fine(apb_gate_fine),  .cfg_lane_sel(apb_lane_sel),
    .cfg_vref(apb_vref),            .cfg_vref_wr(apb_vref_wr),
    .cfg_pin_vref_en(apb_pin_vref_en),
    .cfg_pin_vref(apb_pin_vref),    .cfg_pin_vref_wr(apb_pin_vref_wr),
    .cfg_dqs_tap(apb_dqs_tap),      .cfg_dqs_tap_wr(apb_dqs_tap_wr),
    .cfg_dq_tap(apb_dq_tap),        .cfg_dq_tap_wr(apb_dq_tap_wr),
    .cfg_fifo_ofs(apb_fifo_ofs),
    .stat_gate_err(gate_err_v), .stat_fifo_ov(fifo_ov_v),
    .stat_fifo_un(fifo_un_v),   .stat_vref_rdy(vref_rdy_v),
    .stat_vref_err(vref_err_v),
    .stat_fifo(fifo_stat),      .stat_gst(gate_st),
    .stat_eye(eye_stat)
  );

  //============================================================================
  // JTAG TAP
  //============================================================================
  lpddr4_rdp_jtag u_jtag (
    .TCK(TCK), .TMS(TMS), .TDI(TDI),
    .TDO(TDO), .TDO_OE(TDO_OE), .TRST_N(TRST_N),
    .clk_dfi(clk_dfi), .rst_dfi_n(rst_n),
    .jtag_rx_en(jtag_rx_en),      .jtag_dbi_en(jtag_dbi_en),
    .jtag_rl(jtag_rl),            .jtag_lane_sel(jtag_lane_sel),
    .jtag_tap_wr(jtag_tap_wr),    .jtag_tap_type(jtag_tap_type),
    .jtag_tap_code(jtag_tap_code),.jtag_tap_lane(jtag_tap_lane),
    .jtag_tap_bit(jtag_tap_bit),
    .jtag_vref_wr(jtag_vref_wr),  .jtag_vref_code(jtag_vref_code),
    .jtag_vref_lane(jtag_vref_lane), .jtag_vref_bit(jtag_vref_bit),
    .jtag_gate_force_en(jtag_force_en), .jtag_gate_force_val(jtag_force_val),
    .stat_gate_err(gate_err_v),   .stat_fifo_ov(fifo_ov_v),
    .stat_fifo_un(fifo_un_v),     .stat_vref_rdy(vref_rdy_v),
    .stat_fifo(fifo_stat),        .stat_gst(gate_st)
  );

  //============================================================================
  // Top-level DFI timing engine (one shared, drives all lanes)
  //============================================================================
  lpddr4_rdp_dfi u_dfi_top (
    .clk_dfi(clk_dfi), .rst_n(rst_n),
    .dfi_rddata_en(dfi_rddata_en), .dfi_wrdata_en(dfi_wrdata_en),
    .cfg_rl(apb_rl), .cfg_gate_coarse(apb_gate_coarse),
    .cfg_rx_en(apb_rx_en),
    .gate_req(),   // gate_req per-lane provided internally to each lane
    .fifo_ren(fifo_ren),
    .dfi_rddata_valid(dfi_rddata_valid_int),
    .rx_en(), .odt_en()   // per-lane versions driven inside lpddr4_rdp_lane
  );

  //============================================================================
  // Per-lane config assembly
  // JTAG tap_wr has priority over APB for the addressed lane/bit.
  // Training cfg provides baseline; APB/JTAG override at runtime.
  //============================================================================
  lane_cfg_t lane_cfg_r [N_LANES-1:0];

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      for (int l=0; l<N_LANES; l++) begin
        lane_cfg_r[l].rl         <= 4'd14;
        lane_cfg_r[l].gate_coarse<= '0;
        lane_cfg_r[l].gate_fine  <= '0;
        lane_cfg_r[l].dqs_tap    <= '0;
        lane_cfg_r[l].vref       <= VREF_W'(VREF_NOMINAL);
        lane_cfg_r[l].pin_vref_en<= 1'b0;
        lane_cfg_r[l].fifo_ofs   <= '0;
        lane_cfg_r[l].trained    <= 1'b0;
        for (int b=0; b<N_BITS; b++) begin
          lane_cfg_r[l].dq_tap[b]  <= '0;
          lane_cfg_r[l].pin_vref[b]<= VREF_W'(VREF_NOMINAL);
        end
      end
    end else begin
      // Base: load from training config
      for (int l=0; l<N_LANES; l++) begin
        lane_cfg_r[l] <= train_cfg[l];
        // APB overrides (broadcast to all lanes; lane_sel selects target lane
        // for single-lane writes but for simplicity we broadcast RL/gate/DQS)
        lane_cfg_r[l].rl          <= apb_rl;
        lane_cfg_r[l].gate_coarse <= apb_gate_coarse;
        lane_cfg_r[l].gate_fine   <= apb_gate_fine;
        lane_cfg_r[l].dqs_tap     <= apb_dqs_tap;
        lane_cfg_r[l].vref        <= apb_vref;
        lane_cfg_r[l].pin_vref_en <= apb_pin_vref_en;
        lane_cfg_r[l].fifo_ofs    <= apb_fifo_ofs;
        for (int b=0; b<N_BITS; b++) begin
          lane_cfg_r[l].dq_tap[b]   <= apb_dq_tap[b];
          lane_cfg_r[l].pin_vref[b] <= apb_pin_vref[b];
        end
      end

      // JTAG tap write — highest priority, targets specific lane/bit
      if (jtag_tap_wr) begin
        case (jtag_tap_type)
          2'b00: // DQ delay tap
            lane_cfg_r[jtag_tap_lane].dq_tap[jtag_tap_bit[2:0]]
              <= DQ_TAP_W'(jtag_tap_code);
          2'b01: // DQS delay tap
            lane_cfg_r[jtag_tap_lane].dqs_tap <= jtag_tap_code;
          2'b10: // Gate coarse
            lane_cfg_r[jtag_tap_lane].gate_coarse
              <= COARSE_W'(jtag_tap_code);
          2'b11: // Gate fine
            lane_cfg_r[jtag_tap_lane].gate_fine <= jtag_tap_code;
        endcase
      end

      // JTAG VREF write
      if (jtag_vref_wr) begin
        if (jtag_vref_bit == 4'hF) begin
          // global VREF for addressed lane
          lane_cfg_r[jtag_vref_lane].vref <= jtag_vref_code;
        end else begin
          // per-pin VREF
          lane_cfg_r[jtag_vref_lane].pin_vref[jtag_vref_bit[2:0]]
            <= jtag_vref_code;
        end
      end
    end
  end

  //============================================================================
  // 4× byte lane instantiation
  //============================================================================
  genvar l;
  generate
    for (l=0; l<N_LANES; l++) begin : g_lane
      lpddr4_rdp_lane #(.LANE_IDX(l)) u_lane (
        .clk_2x(clk_2x), .clk_dfi(clk_dfi), .rst_n(rst_n),
        .dq_pad(dq_pad[l]),
        .dqs_p_pad(dqs_p_pad[l]),
        .dqs_n_pad(dqs_n_pad[l]),
        .dfi_rddata_en(dfi_rddata_en),
        .dfi_wrdata_en(dfi_wrdata_en),
        .cfg(lane_cfg_r[l]),
        .fifo_ren(fifo_ren),
        .lane_rdata(lane_rdata[l]),
        .lane_rempty(lane_rempty[l]),
        .fifo_stat(fifo_stat[l]),
        .gate_state(gate_st[l]),
        .gate_err(gate_err_v[l]),
        .vref_ready(vref_rdy_v[l]),
        .vref_err(vref_err_v[l]),
        .fifo_overflow(fifo_ov_v[l]),
        .fifo_underflow(fifo_un_v[l]),
        .dbg_dq_rise(), .dbg_dq_fall(),
        .dbg_burst_active(), .dbg_preamble_det()
      );
    end
  endgenerate

  // Status outputs
  assign o_gate_err = gate_err_v;
  assign o_fifo_ov  = fifo_ov_v;
  assign o_fifo_un  = fifo_un_v;
  assign o_vref_rdy = vref_rdy_v;
  assign o_vref_err = vref_err_v;

  //============================================================================
  // DFI output: 4-lane FIFO → 128-bit DFI bus + DBI decode
  //============================================================================
  lpddr4_dfi_output u_dfi_out (
    .clk_dfi(clk_dfi), .rst_n(rst_n),
    .lane_rdata(lane_rdata),
    .lane_rempty(lane_rempty),
    .fifo_ren(fifo_ren),
    .dbi_en(apb_dbi_en),
    .dbi_dm(dbi_dm),
    .dfi_rddata_valid_in(dfi_rddata_valid_int),
    .dfi_rddata(dfi_rddata),
    .dfi_rddata_valid(dfi_rddata_valid),
    .dfi_rddata_dnv(dfi_rddata_dnv),
    .rd_err(o_rd_err)
  );

  // Stub: eye_stat not yet connected (training engine provides these)
  // In full integration: training engine writes via APB registers
  always_comb
    for (int i=0; i<N_LANES; i++)
      for (int j=0; j<N_BITS; j++)
        eye_stat[i][j] = '0;

endmodule : lpddr4_rdp_top
