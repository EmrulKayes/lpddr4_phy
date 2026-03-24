//==============================================================================
// File        : lpddr4_wdp_dfi.sv
// Block       : LPDDR4 PHY Write Datapath — DFI Write Interface & Timing Engine
//
// One instance per lane (instantiated N_LANES=4 times at top-level).
// Accepts the per-lane slice of the DFI bus already extracted at top.
//
// Responsibilities:
//   1. Accept dfi_wrdata_en + per-lane dfi_wdata/wmask (clk_dfi)
//   2. Pipeline wrdata_en by (WL/2 − PHY_WR_LAT − 1) DFI cycles → fifo_wen
//   3. Pipeline data in lock-step so it is aligned at the FIFO write port
//   4. Generate tx_start: 1-cycle pulse on rising edge of pipelined enable
//      → CDC'd to clk_2x in lpddr4_wdp_lane to trigger DQS preamble
//
// Write timing (WL=4, DFI half-rate, PHY_WR_LAT=1 DFI cycle):
//
//   DFI cycle:    0    1    2    3    4    5
//   wrdata_en:   [en] [en] [en] [en]
//   wdata:       [D0] [D1] [D2] [D3]
//
//   WL/2 = 2 → data must be at DRAM in 2 DFI cycles.
//   PHY pipeline = 1 DFI cycle → tap_idx = WL/2 − LAT − 1 = 0.
//   FIFO written cycle 0 with D0, cycle 1 with D1, etc.
//
//   tx_start fires on cycle 0 rising edge → CDC to clk_2x → DQS preamble
//   starts ~2 clk_2x cycles later, well before first DQS toggle.
//
// DFI phasing convention (DFI 5.0 half-rate, 4 phases/cycle):
//   dfi_wdata[31:0] = {P3[7:0], P2[7:0], P1[7:0], P0[7:0]}   (lane slice)
//   dfi_wmask[3:0]  = {DM3, DM2, DM1, DM0}
//   BL=16: 4 DFI cycles × 4 phases = 16 DQ transitions per pin ✓
//==============================================================================
`include "01_lpddr4_wdp_pkg.sv"

module lpddr4_wdp_dfi
  import lpddr4_wdp_pkg::*;
(
  input  logic        clk_dfi,
  input  logic        rst_n,

  //── Per-lane DFI signals (slice already extracted at top) ───────────────────
  input  logic                        dfi_wrdata_en,
  input  logic [N_BITS*N_PHASES-1:0]  dfi_wdata,
  input  logic [N_PHASES-1:0]         dfi_wmask,

  //── Configuration ───────────────────────────────────────────────────────────
  input  logic [3:0]  cfg_wl,      // write latency in DDR cycles (even, 4–16)
  input  logic        cfg_tx_en,

  //── FIFO write port ─────────────────────────────────────────────────────────
  output logic [N_BITS*N_PHASES-1:0]  fifo_wdata,
  output logic [N_PHASES-1:0]         fifo_wmask,
  output logic                        fifo_wen,

  //── Burst trigger ───────────────────────────────────────────────────────────
  output logic  tx_start,      // 1-cycle pulse: start preamble
  output logic  tx_active,     // level: burst window
  output logic  dbg_en_pipe0   // diagnostic
);

  localparam int PIPE_D = WL_MAX / 2;   // 8 stages, covers WL 4..16

  logic [PIPE_D-1:0]           en_pipe;
  logic [N_BITS*N_PHASES-1:0]  dp_data [0:PIPE_D-1];
  logic [N_PHASES-1:0]         dp_mask [0:PIPE_D-1];

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      en_pipe <= '0;
      for (int d = 0; d < PIPE_D; d++) begin
        dp_data[d] <= '0;
        dp_mask[d] <= '0;
      end
    end else begin
      en_pipe      <= {en_pipe[PIPE_D-2:0], dfi_wrdata_en & cfg_tx_en};
      dp_data[0]   <= dfi_wdata;
      dp_mask[0]   <= dfi_wmask;
      for (int d = 1; d < PIPE_D; d++) begin
        dp_data[d] <= dp_data[d-1];
        dp_mask[d] <= dp_mask[d-1];
      end
    end
  end

  // tap_idx = max(0, WL/2 - PHY_WR_LAT - 1)
  logic [3:0] tap_idx;
  always_comb begin
    automatic int t = int'(cfg_wl >> 1) - PHY_WR_LAT - 1;
    tap_idx = (t > 0) ? 4'(t) : 4'h0;
  end

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin fifo_wen<=0; fifo_wdata<='0; fifo_wmask<='0; end
    else begin
      fifo_wen   <= en_pipe[tap_idx];
      fifo_wdata <= dp_data[tap_idx];
      fifo_wmask <= dp_mask[tap_idx];
    end
  end

  // Rising-edge detect → tx_start pulse
  logic en_prev;
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) en_prev <= 1'b0;
    else        en_prev <= en_pipe[tap_idx];
  end
  assign tx_start     = en_pipe[tap_idx] & ~en_prev;
  assign tx_active    = en_pipe[tap_idx];
  assign dbg_en_pipe0 = en_pipe[0];

endmodule : lpddr4_wdp_dfi
