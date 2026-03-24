//==============================================================================
// File        : lpddr4_phy_pll.sv
// Block       : LPDDR4 PHY — Clock Spine (PLL + DLL × 4)
//
// Modules contained:
//   lpddr4_pll_model     — Behavioural PLL:  ref_clk → clk_2x + clk_dfi
//   lpddr4_dll_lane      — Per-lane DLL:     clk_2x  → dll_clk_90
//   lpddr4_phy_clk_spine — Spine integration: PLL, 4× DLL, reset sync
//
// ── PLL behavioural model ─────────────────────────────────────────────────
//   Silicon: fractional-N LC-VCO PLL.  VCO runs at 4266 MHz; post-dividers
//   produce clk_2x (÷2 = 2133 MHz) and clk_dfi (÷4 = 1066 MHz).
//
//   RTL model: two free-running always-blocks.  clk_2x = 2133 MHz (half-
//   period 234.5 ps); clk_dfi = clk_2x toggle-FF ÷2.  Lock signal rises
//   after PLL_LOCK_REF_CYCLES reference clock edges (~5 µs at 100 MHz).
//
// ── DLL per-lane ─────────────────────────────────────────────────────────
//   Silicon: delay-locked loop tracks one clk_2x period and produces a
//   90° delayed tap used as the DQS gate reference clock in the read path.
//
//   RTL model: single-register re-timing of clk_2x (≈1 cycle ≈ 469 ps
//   delay, modelling the 90° shift).  dll_locked rises after
//   DLL_LOCK_2X_CYCLES clk_2x edges after dll_en.
//
// ── Reset synchronisation ─────────────────────────────────────────────────
//   rst_dfi_n : 2-FF sync of (PRESETn & pll_locked) into clk_dfi
//   rst_2x_n  : 2-FF sync of rst_dfi_n into clk_2x
//   Both outputs are the authoritative resets for each domain.
//==============================================================================
`timescale 1ps/1ps

// ─────────────────────────────────────────────────────────────────────────────
// 1. lpddr4_pll_model
// ─────────────────────────────────────────────────────────────────────────────
module lpddr4_pll_model (
  input  logic  ref_clk,      // 100 MHz reference
  input  logic  pll_en,       // 1 = PLL enabled
  input  logic  pll_reset_n,  // active-low PLL reset
  output logic  clk_2x,       // 2133 MHz output
  output logic  clk_dfi,      // 1066 MHz output (clk_2x ÷ 2)
  output logic  pll_locked    // lock indicator
);
  // Half-period: 1/(2 × 2133 MHz) ≈ 234.5 ps
  localparam real T_HALF_PS    = 234.5;
  localparam int  LOCK_REF_CYC = 500;   // 500 × 10 ns = 5 µs

  logic clk2_r = 1'b0;
  logic cdfi_r = 1'b0;
  logic lock_r = 1'b0;
  int   lcnt   = 0;

  // Free-running 2133 MHz
  always begin
    if (!pll_en || !pll_reset_n) begin
      clk2_r = 1'b0;
      #10;   // check again in 10 ps
    end else begin
      #(T_HALF_PS) clk2_r = ~clk2_r;
    end
  end

  // ÷2 for clk_dfi
  always_ff @(posedge clk2_r or negedge pll_reset_n) begin
    if (!pll_reset_n) cdfi_r <= 1'b0;
    else              cdfi_r <= ~cdfi_r;
  end

  // Lock counter on ref_clk edges
  always_ff @(posedge ref_clk or negedge pll_reset_n) begin
    if (!pll_reset_n) begin lcnt <= 0; lock_r <= 1'b0; end
    else if (pll_en) begin
      if (lcnt < LOCK_REF_CYC) lcnt <= lcnt + 1;
      else                      lock_r <= 1'b1;
    end else begin lcnt <= 0; lock_r <= 1'b0; end
  end

  assign clk_2x    = clk2_r;
  assign clk_dfi   = cdfi_r;
  assign pll_locked = lock_r;

endmodule : lpddr4_pll_model


// ─────────────────────────────────────────────────────────────────────────────
// 2. lpddr4_dll_lane
//    Per-lane DLL — produces 90° phase tap and lock signal.
// ─────────────────────────────────────────────────────────────────────────────
module lpddr4_dll_lane (
  input  logic  clk_2x,
  input  logic  rst_n,       // synchronised reset (de-asserted after PLL lock)
  input  logic  dll_en,
  output logic  clk_90,      // ~90° shifted version of clk_2x (1 FF delay)
  output logic  dll_locked
);
  localparam int LOCK_CYC = 4266; // ~2 µs at 2133 MHz

  logic lock_r;
  int   lcnt;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      clk_90 <= 1'b0;
      lock_r <= 1'b0;
      lcnt   <= 0;
    end else begin
      clk_90 <= clk_2x;                      // 1-cycle re-register ≈ 90° model
      if (dll_en) begin
        if (lcnt < LOCK_CYC) lcnt <= lcnt + 1;
        else                  lock_r <= 1'b1;
      end else begin
        lcnt   <= 0;
        lock_r <= 1'b0;
      end
    end
  end

  assign dll_locked = lock_r;

endmodule : lpddr4_dll_lane


// ─────────────────────────────────────────────────────────────────────────────
// 3. lpddr4_phy_clk_spine
//    Instantiates PLL and 4 × DLL, distributes clocks, synchronises resets.
// ─────────────────────────────────────────────────────────────────────────────
module lpddr4_phy_clk_spine
  import lpddr4_phy_pkg::*;
(
  // ── External clocks / resets ──────────────────────────────────────────────
  input  logic  ref_clk,       // 100 MHz board reference
  input  logic  pll_reset_n,   // PLL hardware reset (active-low, async)
  input  logic  pll_en,        // PLL enable (from APB)
  input  logic  PRESETn,       // SoC APB reset (PCLK domain)
  input  logic  PCLK,          // APB clock (for reset sync)

  // ── Clock outputs ──────────────────────────────────────────────────────────
  output logic  clk_2x,        // 2133 MHz → all lane data paths
  output logic  clk_dfi,       // 1066 MHz → DFI core, Init, APB adapters
  output logic  pll_locked,    // PLL lock status

  // ── Per-lane DLL ────────────────────────────────────────────────────────────
  output logic [PHY_N_LANES-1:0] dll_locked,   // per-lane DLL lock
  output logic [PHY_N_LANES-1:0] dll_clk_90,   // 90° taps for DQS gate

  // ── Domain-synchronised resets ─────────────────────────────────────────────
  //    rst_dfi_n : released when PRESETn=1 AND pll_locked=1
  //    rst_2x_n  : rst_dfi_n re-synchronised into clk_2x
  output logic  rst_dfi_n,
  output logic  rst_2x_n
);

  // ── PLL ────────────────────────────────────────────────────────────────────
  lpddr4_pll_model u_pll (
    .ref_clk    (ref_clk),
    .pll_en     (pll_en),
    .pll_reset_n(pll_reset_n),
    .clk_2x     (clk_2x),
    .clk_dfi    (clk_dfi),
    .pll_locked (pll_locked)
  );

  // ── DLL × N_LANES ──────────────────────────────────────────────────────────
  // DLLs are held in reset until PLL is locked.
  genvar l;
  generate
    for (l = 0; l < PHY_N_LANES; l++) begin : g_dll
      lpddr4_dll_lane u_dll (
        .clk_2x    (clk_2x),
        .rst_n     (pll_locked),
        .dll_en    (pll_locked),
        .clk_90    (dll_clk_90[l]),
        .dll_locked(dll_locked[l])
      );
    end
  endgenerate

  // ── Reset synchronisation ─────────────────────────────────────────────────
  // rst_dfi_n: (PRESETn & pll_locked) synchronised into clk_dfi
  logic pre_and_pll;
  assign pre_and_pll = PRESETn & pll_locked;

  logic s1d, s2d;
  always_ff @(posedge clk_dfi or negedge pre_and_pll) begin
    if (!pre_and_pll) begin s1d <= 1'b0; s2d <= 1'b0; end
    else              begin s1d <= 1'b1; s2d <= s1d;   end
  end
  assign rst_dfi_n = s2d;

  // rst_2x_n: rst_dfi_n synchronised into clk_2x
  logic s1x, s2x;
  always_ff @(posedge clk_2x or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin s1x <= 1'b0; s2x <= 1'b0; end
    else            begin s1x <= 1'b1; s2x <= s1x;   end
  end
  assign rst_2x_n = s2x;

endmodule : lpddr4_phy_clk_spine
