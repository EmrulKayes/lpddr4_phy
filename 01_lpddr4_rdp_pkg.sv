//==============================================================================
// File        : lpddr4_rdp_pkg.sv
// Block       : LPDDR4 PHY Read Datapath
// Description : Package — all parameters, types, enums, structs,
//               APB register addresses, and JTAG instruction codes.
//
// LPDDR4-4266 reference parameters:
//   Data rate   : 4266 Mbps/pin
//   Bit clock   : 2133 MHz  (tCK = 469 ps)
//   PHY 2x clk  : 2133 MHz  (clk_2x, full-rate core)
//   DFI clock   : 1066 MHz  (clk_dfi, half-rate, 4 phases/cycle)
//   Burst length: BL=16 (fixed, JEDEC LPDDR4)
//   Read Latency: RL=14 tCK nominal (MR2 default; range 6–16)
//   DQS preamble: 2 tCK (DQS held LOW before first toggle)
//   DQS postamble:1 tCK
//   tDQSCK      : 2.5–4.5 ns (DRAM DQS-to-CK, absorbed by delay lines)
//
// Block hierarchy:
//   lpddr4_rdp_top
//   ├── lpddr4_rdp_apb           APB slave register file
//   ├── lpddr4_rdp_jtag          JTAG TAP controller (IEEE 1149.1)
//   ├── lpddr4_rdp_dfi           DFI timing engine
//   └── lpddr4_rdp_lane [×4]     Per-lane read datapath
//       ├── lpddr4_rx_input_lane  VREF DAC + DQ/DQS receivers
//       ├── lpddr4_rx_delay_lane  DQ per-bit + DQS delay lines
//       ├── lpddr4_dqs_gate       DQS gate FSM + ICG
//       └── lpddr4_rx_capture     DDR FFs + 2:4 deser + CDC + async FIFO
//
//==============================================================================
package lpddr4_rdp_pkg;

  //============================================================================
  // Topology
  //============================================================================
  parameter int N_LANES   = 4;    // byte lanes (x32 configuration)
  parameter int N_BITS    = 8;    // DQ bits per lane
  parameter int N_PHASES  = 4;    // DFI phases per half-rate clock

  //============================================================================
  // Delay line
  //============================================================================
  parameter int DQ_TAP_W    = 6;    // per-bit DQ delay: 64 taps × ~10 ps
  parameter int DQS_TAP_W   = 7;    // DQS delay: 128 taps × ~8 ps
  parameter int DQ_TAP_MAX  = 63;
  parameter int DQS_TAP_MAX = 127;

  //============================================================================
  // VREF DAC
  //============================================================================
  parameter int VREF_W       = 7;   // 128-step DAC
  parameter int VREF_NOMINAL = 22;  // ~22% VDDQ = 242 mV @ 1.1 V
  parameter int VREF_MIN     = 6;   // ~10% VDDQ  (hardware limit)
  parameter int VREF_MAX     = 88;  // ~43% VDDQ  (hardware limit)
  parameter int VREF_SETTLE  = 24;  // DFI cycles for DAC to settle

  //============================================================================
  // DQS gate
  //============================================================================
  parameter int COARSE_W     = 4;   // gate coarse offset: 0..15 tCK
  parameter int GATE_WDG     = 24;  // watchdog count (no DQS after gate_req)
  parameter int PRE_MIN_CYC  = 2;   // min low cycles to detect preamble
  parameter int POST_DRAIN   = 3;   // cycles to stay open in postamble

  //============================================================================
  // Burst
  //============================================================================
  parameter int BL       = 16;   // burst length (LPDDR4 fixed)
  parameter int BL_HALF  = 8;    // BL/2 = DQS toggles per burst
  parameter int BL_DFI   = 4;    // DFI cycles per burst (BL/N_PHASES)

  //============================================================================
  // Read FIFO
  //============================================================================
  parameter int FIFO_DEPTH  = 8;   // entries (must be power-of-2)
  parameter int FIFO_PTR_W  = 3;   // log2(FIFO_DEPTH)
  parameter int FIFO_DATA_W = N_BITS * N_PHASES; // 32 b per lane per DFI cycle

  //============================================================================
  // DFI timing pipeline
  //============================================================================
  parameter int RL_MAX       = 16;   // max supported RL
  parameter int RL_DFI_PIPE  = RL_MAX; // rddata_en shift register depth
  parameter int PHY_PIPE_LAT = 2;    // fixed PHY pipeline cycles

  //============================================================================
  // APB register map (12-bit address, 4 KB space)
  //  ┌─────────────┬──────┬──────────────────────────────────────────┐
  //  │ Offset      │ R/W  │ Description                              │
  //  ├─────────────┼──────┼──────────────────────────────────────────┤
  //  │ 0x000       │  RW  │ RX_CTRL   [0]:en [1]:dbi_en             │
  //  │ 0x004       │  RO  │ RX_STATUS [3:0]:gate_err per lane       │
  //  │ 0x008       │  RO  │ RX_ERR    sticky error flags             │
  //  │ 0x00C       │  WO  │ RX_ERR_CLR write-1-to-clear             │
  //  │ 0x010       │  RW  │ RL_CFG    [3:0]:rl_value                │
  //  │ 0x014       │  RW  │ GATE_CFG  [3:0]:coarse [10:4]:fine_tap  │
  //  │ 0x018       │  RW  │ VREF_CFG  [6:0]:code [7]:per_pin_en     │
  //  │ 0x01C       │  RO  │ VREF_STAT [0]:ready [1]:range_err       │
  //  │ 0x020       │  RW  │ LANE_SEL  [1:0]:active lane index       │
  //  │ 0x024       │  RW  │ DQS_TAP   [6:0]:dqs_delay_tap           │
  //  │ 0x028       │  RW  │ FIFO_OFS  [2:0]:fifo_rd_offset          │
  //  │ 0x030–0x04F │  RW  │ DQ_TAP[0..7]  per-bit DQ delay tap     │
  //  │ 0x050–0x06F │  RW  │ PIN_VREF[0..7] per-bit VREF code        │
  //  │ 0x100–0x11F │  RO  │ EYE_LEFT[0..7]  training result         │
  //  │ 0x120–0x13F │  RO  │ EYE_CENTER[0..7]                        │
  //  │ 0x140–0x15F │  RO  │ EYE_WIDTH[0..7]                         │
  //  │ 0x160–0x17F │  RO  │ OPT_VREF[0..7]                         │
  //  │ 0x1A0       │  RO  │ FIFO_FILL   [3:0]:fill_level            │
  //  │ 0x1A4       │  RO  │ FIFO_FLAGS  empty/full/ov/un            │
  //  │ 0x1B0       │  RO  │ GATE_STATE  [2:0]:FSM state             │
  //  └─────────────┴──────┴──────────────────────────────────────────┘
  //============================================================================
  localparam logic [11:0]
    APB_RX_CTRL     = 12'h000,
    APB_RX_STATUS   = 12'h004,
    APB_RX_ERR      = 12'h008,
    APB_RX_ERR_CLR  = 12'h00C,
    APB_RL_CFG      = 12'h010,
    APB_GATE_CFG    = 12'h014,
    APB_VREF_CFG    = 12'h018,
    APB_VREF_STAT   = 12'h01C,
    APB_LANE_SEL    = 12'h020,
    APB_DQS_TAP     = 12'h024,
    APB_FIFO_OFS    = 12'h028,
    APB_DQ_TAP_BASE = 12'h030,   // +b*4 for bit b
    APB_PIN_VREF_BASE= 12'h050,  // +b*4 for bit b
    APB_EYE_LEFT    = 12'h100,
    APB_EYE_CENTER  = 12'h120,
    APB_EYE_WIDTH   = 12'h140,
    APB_OPT_VREF    = 12'h160,
    APB_FIFO_FILL   = 12'h1A0,
    APB_FIFO_FLAGS  = 12'h1A4,
    APB_GATE_STATE  = 12'h1B0;

  //============================================================================
  // JTAG instructions (4-bit IR)
  //  ┌────────┬─────────┬──────────────────────────────────────────────────┐
  //  │ IR     │ DR width│ Purpose                                          │
  //  ├────────┼─────────┼──────────────────────────────────────────────────┤
  //  │  4'h1  │  32     │ IDCODE  — PHY RX block ID                        │
  //  │  4'hF  │   1     │ BYPASS  — mandatory                              │
  //  │  4'h2  │  16     │ RX_CTRL — {lane_sel[1:0],rl[3:0],dbi,en}        │
  //  │  4'h3  │  32     │ RX_STAT — read gate/fifo/vref status             │
  //  │  4'h4  │  24     │ TAP_WR  — write delay tap to lane/bit            │
  //  │  4'h5  │  16     │ VREF_WR — write VREF code to lane/bit           │
  //  │  4'h6  │   8     │ GATE_DBG— force gate open/closed                 │
  //  └────────┴─────────┴──────────────────────────────────────────────────┘
  localparam logic [3:0]
    JTAG_IDCODE   = 4'h1,
    JTAG_BYPASS   = 4'hF,
    JTAG_RX_CTRL  = 4'h2,
    JTAG_RX_STAT  = 4'h3,
    JTAG_TAP_WR   = 4'h4,
    JTAG_VREF_WR  = 4'h5,
    JTAG_GATE_DBG = 4'h6;

  localparam logic [31:0] JTAG_IDCODE_VAL = 32'h2B4D_4007;

  //============================================================================
  // ODT impedance encoding
  //============================================================================
  typedef enum logic [1:0] {
    ODT_OFF = 2'b00,
    ODT_60  = 2'b01,   // 60 Ω
    ODT_80  = 2'b10,   // 80 Ω
    ODT_120 = 2'b11    // 120 Ω
  } odt_t;

  //============================================================================
  // DQS gate FSM states
  //============================================================================
  typedef enum logic [2:0] {
    GS_IDLE      = 3'd0,  // no burst expected
    GS_WAIT_PRE  = 3'd1,  // waiting to see preamble LOW
    GS_PREAMBLE  = 3'd2,  // in preamble, opening gate
    GS_OPEN      = 3'd3,  // gate open — burst active
    GS_POSTAMBLE = 3'd4,  // burst done, draining postamble
    GS_CLOSE     = 3'd5,  // closing gate
    GS_ERROR     = 3'd6   // timeout: no DQS after req
  } gate_state_t;

  //============================================================================
  // FIFO status record
  //============================================================================
  typedef struct packed {
    logic [FIFO_PTR_W:0] fill;
    logic                full;
    logic                empty;
    logic                overflow;
    logic                underflow;
  } fifo_stat_t;

  //============================================================================
  // Per-bit eye measurement (from training engine, read back via APB)
  //============================================================================
  typedef struct packed {
    logic [DQ_TAP_W-1:0] left;
    logic [DQ_TAP_W-1:0] center;
    logic [DQ_TAP_W-1:0] width;
    logic [VREF_W-1:0]   opt_vref;
    logic                pass;
  } eye_t;

  //============================================================================
  // Per-lane training configuration record
  // Written by training engine after sweep; read by datapath
  //============================================================================
  typedef struct packed {
    logic [DQ_TAP_W-1:0]   dq_tap  [N_BITS-1:0]; // per-bit DQ delay
    logic [DQS_TAP_W-1:0]  dqs_tap;              // DQS fine delay
    logic [COARSE_W-1:0]   gate_coarse;           // gate coarse offset (tCK)
    logic [DQS_TAP_W-1:0]  gate_fine;             // gate fine offset
    logic [VREF_W-1:0]     vref;                  // global VREF
    logic [VREF_W-1:0]     pin_vref[N_BITS-1:0];  // per-bit VREF
    logic                   pin_vref_en;           // use per-bit VREF
    logic [3:0]             rl;                    // read latency
    logic [FIFO_PTR_W-1:0] fifo_ofs;              // FIFO read pointer offset
    logic                   trained;               // results are valid
  } lane_cfg_t;

  //============================================================================
  // Gray-code helpers (for async FIFO pointer CDC)
  //============================================================================
  function automatic logic [FIFO_PTR_W:0] bin2gray (input logic [FIFO_PTR_W:0] b);
    return b ^ (b >> 1);
  endfunction

  function automatic logic [FIFO_PTR_W:0] gray2bin (input logic [FIFO_PTR_W:0] g);
    logic [FIFO_PTR_W:0] b;
    b[FIFO_PTR_W] = g[FIFO_PTR_W];
    for (int i = FIFO_PTR_W-1; i >= 0; i--)
      b[i] = b[i+1] ^ g[i];
    return b;
  endfunction

endpackage : lpddr4_rdp_pkg
