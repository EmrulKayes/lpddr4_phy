//==============================================================================
// File        : lpddr4_phy_pkg.sv
// Block       : LPDDR4 PHY Top — Package
//
// PHY-wide shared parameters, DFI interface widths, APB address regions,
// and global status/control types used at the lpddr4_phy_top integration
// level.  Sub-block packages (lpddr4_phy_init_pkg, lpddr4_rdp_pkg,
// lpddr4_wdp_pkg) are imported locally within their own files.
//
// LPDDR4-4266 reference:
//   Data rate   :  4266 Mbps/pin
//   clk_2x      :  2133 MHz  (tCK = 469 ps)  — full-rate serializer
//   clk_dfi     :  1066 MHz                   — DFI half-rate, 4 phases/cycle
//   BL          :  16 (fixed per JEDEC)
//   Org         :  x32, 4 byte-lanes
//==============================================================================
package lpddr4_phy_pkg;

  // ── Physical topology ──────────────────────────────────────────────────────
  parameter int PHY_N_LANES   = 4;     // byte lanes
  parameter int PHY_N_BITS    = 8;     // DQ bits per lane
  parameter int PHY_N_PHASES  = 4;     // DFI phases per clk_dfi cycle
  parameter int PHY_N_RANKS   = 2;     // supported DRAM ranks
  parameter int PHY_CA_WIDTH  = 6;     // CA bus width (LPDDR4)

  // ── Derived DFI widths ─────────────────────────────────────────────────────
  parameter int PHY_DFI_DATA_W = PHY_N_BITS * PHY_N_LANES * PHY_N_PHASES; // 128
  parameter int PHY_DFI_MASK_W = PHY_N_LANES * PHY_N_PHASES;              // 16

  // ── APB address space layout (PADDR[15:12] selects slave region) ──────────
  //   Region 0 : 0x0_0000 – 0x0_0FFF  Init controller (4 KB)
  //   Region 1 : 0x0_1000 – 0x0_1FFF  Read channel  RDP (4 KB)
  //   Region 2 : 0x0_2000 – 0x0_2FFF  Write channel WDP (4 KB)
  //   Region 3 : 0x0_3000 – 0x0_3FFF  PHY Top global  (4 KB)
  localparam logic [3:0]
    APB_RGN_INIT = 4'h0,
    APB_RGN_RDP  = 4'h1,
    APB_RGN_WDP  = 4'h2,
    APB_RGN_TOP  = 4'h3;

  // ── PHY Top APB register offsets (within the 4 KB global region) ──────────
  localparam logic [11:0]
    PHY_REG_CTRL     = 12'h000,  // [0]:phy_en  [1]:loopback  [31:2]:rsvd
    PHY_REG_STATUS   = 12'h004,  // RO: {pll_lock, dll_lock[3:0], init_done}
    PHY_REG_CLK_CFG  = 12'h008,  // PLL multiplier / divider config
    PHY_REG_RST_CTRL = 12'h00C,  // Manual reset override
    PHY_REG_ERR      = 12'h010,  // Sticky error flags (W1C)
    PHY_REG_TRAIN_ST = 12'h014,  // Training step status (RO)
    PHY_REG_VERSION  = 12'h0FC;  // RO: 32'h4C50_0100

  localparam logic [31:0] PHY_VERSION_ID = 32'h4C50_0100;  // "LP" v1.0

  // ── Global PHY status record ───────────────────────────────────────────────
  typedef struct packed {
    logic        init_done;      // full init + training complete
    logic        pll_locked;     // PLL has locked
    logic [3:0]  dll_locked;     // per-lane DLL lock [3:0]
    logic        zq_done;        // ZQ calibration complete
    logic [3:0]  lane_rd_err;    // per-lane read error
    logic [3:0]  lane_wr_err;    // per-lane write FIFO underrun
    logic        train_error;    // any training step failed
  } phy_status_t;

  // ── Clock source select (for test / DFT clock mux) ────────────────────────
  typedef enum logic [1:0] {
    CLK_SRC_PLL  = 2'b00,   // normal: PLL output
    CLK_SRC_REF  = 2'b01,   // debug: direct ref_clk passthrough
    CLK_SRC_EXT  = 2'b10,   // ATE: externally supplied clk_2x
    CLK_SRC_RSVD = 2'b11
  } clk_src_sel_t;

endpackage : lpddr4_phy_pkg
