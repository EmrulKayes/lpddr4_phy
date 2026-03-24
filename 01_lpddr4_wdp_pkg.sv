//==============================================================================
// File        : lpddr4_wdp_pkg.sv
// Block       : LPDDR4 PHY Write Datapath
// Description : Package — all parameters, types, enums, structs,
//               APB register map, and JTAG instruction table.
//
// LPDDR4-4266 write-path reference:
//   Data rate    : 4266 Mbps/pin
//   Bit clock    : 2133 MHz  (tCK = 469 ps)
//   clk_2x       : 2133 MHz  (PHY full-rate core clock from PLL)
//   clk_dfi      : 1066 MHz  (DFI half-rate, 4 phases/cycle)
//   BL           : 16        (fixed, JEDEC LPDDR4)
//   Write Latency: WL = 4    (DDR clocks; MR2, lower than RL=14)
//   tWPRE        : 2 tCK     (DQS LOW preamble before first toggle)
//   tWPST        : 1 tCK     (DQS LOW postamble after last toggle)
//   tDQSS        : ±0.25 tCK (DQS-to-CK setup/hold at DRAM)
//
// DFI write timing (WL=4, DFI half-rate):
//   dfi_wrdata_en asserted at DFI cycle N
//   dfi_wrdata[127:0] valid at DFI cycle N (same cycle as en)
//   Data appears at DRAM pads at DFI cycle N + WL/2 = N+2
//   PHY pipeline latency (serializer + IO) ≈ 1 DFI cycle
//   → PHY must hold and re-issue data with 1-cycle delay
//
// Serializer note (4:1 DDR):
//   1 DFI cycle = 4 DFI phases = 2 clk_2x cycles = 4 data bits per DQ pin
//   clk_2x tick 0 posedge: output P0 (DQS rising  — DRAM latches bit 0)
//   clk_2x tick 0 negedge: output P1 (DQS falling — DRAM latches bit 1)
//   clk_2x tick 1 posedge: output P2 (DQS rising  — DRAM latches bit 2)
//   clk_2x tick 1 negedge: output P3 (DQS falling — DRAM latches bit 3)
//   BL=16 → 4 DFI cycles × 4 bits = 16 bits per DQ pin ✓
//
// Block hierarchy:
//   lpddr4_wdp_top
//   ├── lpddr4_wdp_apb          APB slave register file
//   ├── lpddr4_wdp_jtag         JTAG TAP controller
//   ├── lpddr4_wdp_dfi          DFI write interface + WL pipeline
//   └── lpddr4_wdp_lane [×4]   Per-lane write datapath
//       ├── lpddr4_wdp_ser      4:1 DDR serializer
//       ├── lpddr4_tx_dq_delay  Per-bit TX DQ delay line
//       ├── lpddr4_tx_dqs_delay TX DQS delay line (write leveling)
//       ├── lpddr4_dqs_gen      DQS generator + preamble/postamble FSM
//       ├── lpddr4_dm_enc       DM / DBI encoder
//       └── lpddr4_tx_drivers   Output pad drivers (DQ, DQS, DM)
//==============================================================================
package lpddr4_wdp_pkg;

  //============================================================================
  // Physical topology
  //============================================================================
  parameter int N_LANES   = 4;    // byte lanes (x32)
  parameter int N_BITS    = 8;    // DQ bits per lane
  parameter int N_PHASES  = 4;    // DFI phases per half-rate clock
  parameter int N_DM      = 1;    // DM/DBI bits per lane

  //============================================================================
  // TX delay lines
  //============================================================================
  parameter int TX_DQ_TAP_W   = 6;   // DQ TX delay: 64 taps × ~10 ps
  parameter int TX_DQS_TAP_W  = 7;   // DQS TX delay: 128 taps × ~8 ps
  //   DQS range needed: write leveling requires ±0.5 tCK = ±235 ps
  //   128 × 8 ps = 1024 ps → sufficient for full tDQSS centering

  //============================================================================
  // Write timing
  //============================================================================
  parameter int WL_MAX        = 16;  // max supported write latency (DDR clocks)
  parameter int WL_MIN        = 4;   // min supported write latency
  parameter int WL_DFI_PIPE   = WL_MAX; // wrdata_en shift-register depth
  parameter int PHY_WR_LAT    = 1;   // fixed PHY pipeline latency (DFI cycles)
  parameter int BL            = 16;  // burst length (LPDDR4 fixed)
  parameter int BL_DFI        = 4;   // DFI cycles per burst (BL / N_PHASES)

  //============================================================================
  // DQS preamble / postamble generator
  //============================================================================
  parameter int WPRE_HALF    = 4;   // tWPRE = 2 tCK = 4 half-cycles (clk_2x)
  parameter int WPOST_HALF   = 2;   // tWPST = 1 tCK = 2 half-cycles
  parameter int DQS_IDLE_LVL = 0;   // DQS held LOW when idle (LPDDR4 spec)

  //============================================================================
  // ODT control
  //============================================================================
  typedef enum logic [1:0] {
    ODT_OFF = 2'b00,
    ODT_60  = 2'b01,
    ODT_80  = 2'b10,
    ODT_120 = 2'b11
  } odt_t;

  //============================================================================
  // DQS generator / serializer FSM states
  //============================================================================
  typedef enum logic [2:0] {
    TX_IDLE      = 3'd0,  // bus idle, all outputs tristated / LOW
    TX_PREAMBLE  = 3'd1,  // DQS LOW for tWPRE, DQ valid-hold
    TX_BURST     = 3'd2,  // DQS toggling, DQ driven
    TX_POSTAMBLE = 3'd3,  // DQS LOW for tWPST, DQ hold
    TX_TRISTATE  = 3'd4   // release bus to Hi-Z
  } tx_state_t;

  //============================================================================
  // Write leveling result (per lane)
  //============================================================================
  typedef struct packed {
    logic [TX_DQS_TAP_W-1:0]  opt_tap;    // optimal DQS tap after leveling
    logic [TX_DQS_TAP_W-1:0]  left_edge;  // left passing tap
    logic [TX_DQS_TAP_W-1:0]  right_edge; // right passing tap
    logic [TX_DQS_TAP_W-1:0]  margin;     // right - left
    logic                      pass;       // margin >= min threshold
  } wl_result_t;

  //============================================================================
  // Per-bit TX DQ skew result (from Write DQ training)
  //============================================================================
  typedef struct packed {
    logic [TX_DQ_TAP_W-1:0]   opt_tap;    // per-bit optimal DQ delay
    logic [TX_DQ_TAP_W-1:0]   margin_l;   // left margin
    logic [TX_DQ_TAP_W-1:0]   margin_r;   // right margin
    logic                      pass;
  } wdq_result_t;

  //============================================================================
  // Per-lane TX configuration record
  //============================================================================
  typedef struct packed {
    logic [TX_DQ_TAP_W-1:0]   dq_tap   [N_BITS-1:0]; // per-bit DQ TX delay
    logic [TX_DQS_TAP_W-1:0]  dqs_tap;               // DQS TX delay (write leveling)
    logic [3:0]                wl;                    // write latency (DDR cycles)
    logic                      dbi_en;                // DBI encoding enable
    logic                      dm_dis;                // disable DM (always HIGH)
    logic                      odt_en;                // enable PHY-side ODT
    odt_t                      odt_val;               // ODT impedance
    logic                      trained;               // training valid
  } tx_lane_cfg_t;

  //============================================================================
  // APB register map (12-bit, 4 KB space)
  //
  //  ┌────────────┬──────┬──────────────────────────────────────────────┐
  //  │ Offset     │ R/W  │ Description                                  │
  //  ├────────────┼──────┼──────────────────────────────────────────────┤
  //  │ 0x000      │  RW  │ TX_CTRL  [0]:tx_en [1]:dbi_en [2]:dm_dis    │
  //  │ 0x004      │  RO  │ TX_STATUS [3:0]:lane_active                  │
  //  │ 0x008      │  RO  │ TX_ERR   sticky: underrun, fifo errors       │
  //  │ 0x00C      │  WO  │ TX_ERR_CLR write-1-to-clear                 │
  //  │ 0x010      │  RW  │ WL_CFG   [3:0]:wl_val                       │
  //  │ 0x014      │  RW  │ ODT_CFG  [0]:odt_en [2:1]:odt_val           │
  //  │ 0x018      │  RW  │ LANE_SEL [1:0]:active lane                  │
  //  │ 0x020      │  RW  │ DQS_TAP  [6:0]:dqs_tx_tap                  │
  //  │ 0x024      │  RW  │ DQS_TAP_WR write-1 applies tap              │
  //  │ 0x030–04F  │  RW  │ DQ_TAP[0..7] per-bit TX DQ tap             │
  //  │ 0x100–11F  │  RO  │ WL_OPT_TAP[0..3] WL result per lane        │
  //  │ 0x120–13F  │  RO  │ WL_MARGIN[0..3]  WL margin per lane        │
  //  │ 0x140–15F  │  RO  │ WDQ_OPT[0..7]    write DQ result per bit   │
  //  │ 0x1A0      │  RO  │ TX_STATE [2:0] FSM state                    │
  //  └────────────┴──────┴──────────────────────────────────────────────┘
  //============================================================================
  localparam logic [11:0]
    APB_TX_CTRL      = 12'h000,
    APB_TX_STATUS    = 12'h004,
    APB_TX_ERR       = 12'h008,
    APB_TX_ERR_CLR   = 12'h00C,
    APB_WL_CFG       = 12'h010,
    APB_ODT_CFG      = 12'h014,
    APB_LANE_SEL     = 12'h018,
    APB_DQS_TAP      = 12'h020,
    APB_DQS_TAP_WR   = 12'h024,
    APB_DQ_TAP_BASE  = 12'h030,  // +b*4 for bit b
    APB_WL_OPT_BASE  = 12'h100,  // +l*4 for lane l
    APB_WL_MRG_BASE  = 12'h120,
    APB_WDQ_OPT_BASE = 12'h140,  // +b*4 for bit b in selected lane
    APB_TX_STATE     = 12'h1A0;

  //============================================================================
  // JTAG instructions (4-bit IR)
  //============================================================================
  localparam logic [3:0]
    JTAG_IDCODE    = 4'h1,
    JTAG_BYPASS    = 4'hF,
    JTAG_TX_CTRL   = 4'h2,   // 16-bit: {lane_sel,wl,dbi_en,tx_en}
    JTAG_TX_STAT   = 4'h3,   // 32-bit read-back
    JTAG_TAP_WR    = 4'h4,   // 24-bit: {bit_sel,lane,tap,type}
    JTAG_WL_RESULT = 4'h5,   // 32-bit read-back write-level result
    JTAG_ODT_CTRL  = 4'h6,   // 8-bit: {odt_val,odt_en}
    JTAG_TX_LPBK   = 4'h7;   // 8-bit: loopback control (bringup)

  localparam logic [31:0] JTAG_IDCODE_VAL = 32'h2B4D_5007; // PHY TX block

endpackage : lpddr4_wdp_pkg
