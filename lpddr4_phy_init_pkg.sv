//==============================================================================
// lpddr4_phy_init_pkg.sv
// LPDDR4 PHY Initialization Package
// Defines all types, parameters, structs, and enums used across the design
//==============================================================================
package lpddr4_phy_init_pkg;

  //--------------------------------------------------------------------------
  // Global parameters
  //--------------------------------------------------------------------------
  parameter int N_LANES       = 4;       // Number of byte lanes (x32 PHY)
  parameter int N_BITS        = 8;       // DQ bits per lane
  parameter int TAP_BITS      = 6;       // Delay line tap resolution (64 taps)
  parameter int DLL_TAP_BITS  = 7;       // DLL tap resolution (128 taps)
  parameter int CA_WIDTH      = 6;       // CA bus width
  parameter int MR_ADDR_W     = 8;       // Mode register address width
  parameter int MR_DATA_W     = 8;       // Mode register data width
  parameter int APB_ADDR_W    = 12;      // APB address width (4KB space)
  parameter int APB_DATA_W    = 32;      // APB data width
  parameter int DFI_DATA_W    = N_BITS * N_LANES * 4; // 128-bit DFI data
  parameter int N_MR_ENTRIES  = 8;       // Number of mode registers to program
  parameter int N_TRAIN_STEPS = 5;       // Number of training steps
  parameter int SETTLE_CYCLES = 6'd16;   // Default tap settle time
  parameter int MIN_EYE_WIDTH = 4;       // Minimum acceptable eye width (taps)
  parameter int SAR_BITS      = 6;       // ZQ SAR resolution
  parameter int LOCK_CONFIRM  = 8;       // DLL lock confirmation count

  //--------------------------------------------------------------------------
  // Init FSM states
  //--------------------------------------------------------------------------
  typedef enum logic [3:0] {
    S_RESET       = 4'd0,
    S_PLL_START   = 4'd1,
    S_PLL_WAIT    = 4'd2,
    S_CLK_DIST    = 4'd3,
    S_DLL_WAIT    = 4'd4,
    S_ZQ_CAL      = 4'd5,
    S_DRAM_RESET  = 4'd6,
    S_DRAM_CKE    = 4'd7,
    S_WAIT_INIT3  = 4'd8,
    S_MR_PROG     = 4'd9,
    S_TRAINING    = 4'd10,
    S_HANDOFF     = 4'd11,
    S_DONE        = 4'd12,
    S_ERROR       = 4'd13
  } init_state_t;

  //--------------------------------------------------------------------------
  // Training step IDs
  //--------------------------------------------------------------------------
  typedef enum logic [2:0] {
    TR_WL    = 3'd0,   // Write Leveling
    TR_RG    = 3'd1,   // Read Gate
    TR_RDQ   = 3'd2,   // Read DQ
    TR_WDQ   = 3'd3,   // Write DQ
    TR_VREF  = 3'd4    // VREF
  } train_step_t;

  //--------------------------------------------------------------------------
  // Training sweep modes
  //--------------------------------------------------------------------------
  typedef enum logic [1:0] {
    SW_RDQ  = 2'd0,   // RX delay sweep
    SW_WDQ  = 2'd1,   // TX delay sweep
    SW_RG   = 2'd2,   // DQS gate sweep
    SW_WL   = 2'd3    // Write level sweep
  } sweep_mode_t;

  //--------------------------------------------------------------------------
  // ZQ Cal FSM states
  //--------------------------------------------------------------------------
  typedef enum logic [2:0] {
    ZQ_IDLE      = 3'd0,
    ZQ_PU_SETTLE = 3'd1,
    ZQ_PU_SAR    = 3'd2,
    ZQ_PD_SETTLE = 3'd3,
    ZQ_PD_SAR    = 3'd4,
    ZQ_BROADCAST = 3'd5,
    ZQ_DONE      = 3'd6
  } zq_state_t;

  //--------------------------------------------------------------------------
  // DLL FSM states
  //--------------------------------------------------------------------------
  typedef enum logic [2:0] {
    DLL_IDLE    = 3'd0,
    DLL_INIT    = 3'd1,
    DLL_SETTLE  = 3'd2,
    DLL_SAMPLE  = 3'd3,
    DLL_ADJUST  = 3'd4,
    DLL_LOCKED  = 3'd5,
    DLL_TRACK   = 3'd6,
    DLL_ERROR   = 3'd7
  } dll_state_t;

  //--------------------------------------------------------------------------
  // JTAG IR instructions
  //--------------------------------------------------------------------------
  typedef enum logic [3:0] {
    JTAG_IDCODE    = 4'h1,
    JTAG_BYPASS    = 4'hF,
    JTAG_PHY_CTRL  = 4'h2,   // Write to PHY init control registers
    JTAG_PHY_STAT  = 4'h3,   // Read PHY init status
    JTAG_MR_PROG   = 4'h4,   // Directly program a mode register
    JTAG_TRAIN_CTRL= 4'h5,   // Control training engine
    JTAG_TAP_RDBACK= 4'h6,   // Read back trained tap values
    JTAG_BSCAN     = 4'h7    // Boundary scan
  } jtag_ir_t;

  //--------------------------------------------------------------------------
  // APB register addresses
  //--------------------------------------------------------------------------
  // Global control
  parameter logic [APB_ADDR_W-1:0] ADDR_INIT_CTRL      = 12'h000;
  parameter logic [APB_ADDR_W-1:0] ADDR_INIT_STATUS     = 12'h004;
  parameter logic [APB_ADDR_W-1:0] ADDR_INIT_ERR        = 12'h008;
  parameter logic [APB_ADDR_W-1:0] ADDR_TIMING_CFG0     = 12'h00C; // t_INIT0, t_INIT1
  parameter logic [APB_ADDR_W-1:0] ADDR_TIMING_CFG1     = 12'h010; // t_INIT3, t_MRW
  parameter logic [APB_ADDR_W-1:0] ADDR_TIMING_CFG2     = 12'h014; // WL, RL, BL
  parameter logic [APB_ADDR_W-1:0] ADDR_TIMING_CFG3     = 12'h018; // wr2rd, rd2wr gaps
  // PLL/DLL
  parameter logic [APB_ADDR_W-1:0] ADDR_PLL_CFG         = 12'h020;
  parameter logic [APB_ADDR_W-1:0] ADDR_PLL_STATUS      = 12'h024;
  parameter logic [APB_ADDR_W-1:0] ADDR_DLL_STATUS      = 12'h028;
  // ZQ
  parameter logic [APB_ADDR_W-1:0] ADDR_ZQ_CFG          = 12'h030;
  parameter logic [APB_ADDR_W-1:0] ADDR_ZQ_STATUS       = 12'h034;
  parameter logic [APB_ADDR_W-1:0] ADDR_ZQ_CODES        = 12'h038;
  // Mode registers (shadow)
  parameter logic [APB_ADDR_W-1:0] ADDR_MR1_VAL         = 12'h040;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR2_VAL         = 12'h044;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR3_VAL         = 12'h048;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR11_VAL        = 12'h04C;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR12_VAL        = 12'h050;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR13_VAL        = 12'h054;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR14_VAL        = 12'h058;
  parameter logic [APB_ADDR_W-1:0] ADDR_MR22_VAL        = 12'h05C;
  // Training control
  parameter logic [APB_ADDR_W-1:0] ADDR_TRAIN_CTRL      = 12'h060;
  parameter logic [APB_ADDR_W-1:0] ADDR_TRAIN_STATUS    = 12'h064;
  parameter logic [APB_ADDR_W-1:0] ADDR_TRAIN_PATTERN   = 12'h068;
  // Per-lane trained results (read-only), base + lane_offset
  parameter logic [APB_ADDR_W-1:0] ADDR_LANE_BASE       = 12'h100;
  // Offsets within per-lane block (stride = 12'h020 per lane)
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_WL_TAP      = 12'h000;
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_RG_TAP      = 12'h004;
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_RDQ_TAP0    = 12'h008; // bits 0-3
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_RDQ_TAP1    = 12'h00C; // bits 4-7
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_WDQ_TAP0    = 12'h010; // bits 0-3
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_WDQ_TAP1    = 12'h014; // bits 4-7
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_EYE_WIDTH0  = 12'h018; // bits 0-3
  parameter logic [APB_ADDR_W-1:0] LANE_OFF_EYE_WIDTH1  = 12'h01C; // bits 4-7
  // JTAG ID
  parameter logic [31:0] JTAG_IDCODE_VAL = 32'h1A4D_4003; // vendor:0x1A, part:LPDDR4PHY

  //--------------------------------------------------------------------------
  // Struct: Mode Register Entry
  //--------------------------------------------------------------------------
  typedef struct packed {
    logic [MR_ADDR_W-1:0] addr;
    logic [MR_DATA_W-1:0] data_val;
  } mr_entry_t;

  //--------------------------------------------------------------------------
  // Struct: Per-lane Training Results
  //--------------------------------------------------------------------------
  typedef struct packed {
    logic [DLL_TAP_BITS-1:0] wl_tap;
    logic [DLL_TAP_BITS-1:0] rg_tap;
    logic [TAP_BITS-1:0]     rdq_tap [N_BITS-1:0];
    logic [TAP_BITS-1:0]     wdq_tap [N_BITS-1:0];
    logic [TAP_BITS-1:0]     eye_width[N_BITS-1:0];
    logic [N_BITS-1:0]       bit_pass;
  } lane_train_result_t;

  //--------------------------------------------------------------------------
  // Struct: APB transaction
  //--------------------------------------------------------------------------
  typedef struct packed {
    logic [APB_ADDR_W-1:0] addr;
    logic [APB_DATA_W-1:0] wdata;
    logic                  write;
    logic                  valid;
  } apb_req_t;

endpackage : lpddr4_phy_init_pkg
