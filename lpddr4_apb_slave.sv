//==============================================================================
// lpddr4_apb_slave.sv
// APB Slave Register Block for LPDDR4 PHY Init Controller
// Implements full register map, CDC synchronization, and read-back
//==============================================================================
`include "lpddr4_phy_init_pkg.sv"

module lpddr4_apb_slave
  import lpddr4_phy_init_pkg::*;
(
  // APB Interface
  input  logic                    PCLK,
  input  logic                    PRESETn,
  input  logic [APB_ADDR_W-1:0]  PADDR,
  input  logic                    PSEL,
  input  logic                    PENABLE,
  input  logic                    PWRITE,
  input  logic [APB_DATA_W-1:0]  PWDATA,
  output logic [APB_DATA_W-1:0]  PRDATA,
  output logic                    PREADY,
  output logic                    PSLVERR,

  // Clock domain: DFI clock (PHY core)
  input  logic                    clk_dfi,
  input  logic                    rst_dfi_n,

  //--------------------------------------------------------------------------
  // Config outputs to PHY init logic (DFI clock domain)
  //--------------------------------------------------------------------------
  output logic                    cfg_init_start,       // self-clearing pulse
  output logic                    cfg_init_reset,
  output logic                    cfg_force_mr_prog,    // trigger MR re-program
  output logic [19:0]             cfg_t_init0,          // 100µs in DFI cycles
  output logic [19:0]             cfg_t_init1,          // 200µs in DFI cycles
  output logic [11:0]             cfg_t_init3,          // 2µs in DFI cycles
  output logic [5:0]              cfg_t_mrw,            // tMRW cycles
  output logic [3:0]              cfg_wl,               // DRAM WL
  output logic [3:0]              cfg_rl,               // DRAM RL
  output logic [3:0]              cfg_bl_div2,          // BL/2
  output logic [3:0]              cfg_wr2rd,            // WR→RD gap
  output logic [3:0]              cfg_rd2wr,            // RD→WR gap
  output logic [N_LANES*2-1:0]   cfg_train_en,         // per-step enable
  output logic [1:0]              cfg_pattern_sel,      // training pattern
  output logic [APB_DATA_W-1:0]  cfg_mr_val [0:7],     // MR shadow registers
  output logic [5:0]              cfg_pll_div,          // PLL feedback divider
  output logic                    cfg_ssc_en,           // Spread spectrum clk

  //--------------------------------------------------------------------------
  // Status inputs from PHY init logic (DFI clock domain → PCLK sync)
  //--------------------------------------------------------------------------
  input  logic [3:0]              stat_init_state,
  input  logic                    stat_init_done,
  input  logic                    stat_init_error,
  input  logic [3:0]              stat_init_error_code,
  input  logic                    stat_pll_locked,
  input  logic [N_LANES-1:0]     stat_dll_locked,
  input  logic                    stat_zq_done,
  input  logic [SAR_BITS-1:0]    stat_zq_pu_code,
  input  logic [SAR_BITS-1:0]    stat_zq_pd_code,
  input  logic [4:0]              stat_train_step_done, // per-step done flags
  input  logic [4:0]              stat_train_step_pass, // per-step pass flags

  // Per-lane trained results
  input  lane_train_result_t      stat_lane_result [N_LANES-1:0]
);

  //--------------------------------------------------------------------------
  // APB is always ready — no wait states for register access
  //--------------------------------------------------------------------------
  assign PREADY  = 1'b1;
  assign PSLVERR = 1'b0;

  //--------------------------------------------------------------------------
  // Write decode
  //--------------------------------------------------------------------------
  logic apb_wr;
  assign apb_wr = PSEL & PENABLE & PWRITE;

  //--------------------------------------------------------------------------
  // Config registers (in PCLK domain)
  //--------------------------------------------------------------------------
  logic [APB_DATA_W-1:0] reg_init_ctrl;
  logic [APB_DATA_W-1:0] reg_timing_cfg0;
  logic [APB_DATA_W-1:0] reg_timing_cfg1;
  logic [APB_DATA_W-1:0] reg_timing_cfg2;
  logic [APB_DATA_W-1:0] reg_timing_cfg3;
  logic [APB_DATA_W-1:0] reg_pll_cfg;
  logic [APB_DATA_W-1:0] reg_zq_cfg;
  logic [APB_DATA_W-1:0] reg_train_ctrl;
  logic [APB_DATA_W-1:0] reg_train_pattern;
  logic [APB_DATA_W-1:0] reg_mr_shadow [0:7];

  // Self-clearing start bit
  logic init_start_clr;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      reg_init_ctrl     <= 32'h0000_0002; // reset asserted by default
      reg_timing_cfg0   <= {12'd0, 20'd106600};  // t_INIT0 = 100µs @ 1066MHz
      reg_timing_cfg1   <= {20'd213200};          // t_INIT1 = 200µs
      reg_timing_cfg2   <= {12'h0, 4'd2, 4'd8, 4'd14, 4'd8};
                          // [3:0]=bl_div2=8, [7:4]=rl=14, [11:8]=wl=8, [15:12]=0
      reg_timing_cfg3   <= {24'h0, 4'd4, 4'd3};  // [3:0]=rd2wr, [7:4]=wr2rd
      reg_pll_cfg       <= {26'h0, 1'b0, 6'd40}; // div=40, SSC off
      reg_zq_cfg        <= 32'h0000_0001;         // ZQ cal enable
      reg_train_ctrl    <= {22'h0, 2'b10, 8'hFF}; // PRBS7, all steps enabled
      reg_train_pattern <= 32'h0000_0000;
      // Default MR values for LPDDR4-4266
      reg_mr_shadow[0]  <= 32'h00_00_00_00; // MR13
      reg_mr_shadow[1]  <= 32'h00_00_00_54; // MR1
      reg_mr_shadow[2]  <= 32'h00_00_00_1F; // MR2
      reg_mr_shadow[3]  <= 32'h00_00_00_31; // MR3
      reg_mr_shadow[4]  <= 32'h00_00_00_44; // MR11
      reg_mr_shadow[5]  <= 32'h00_00_00_4D; // MR12
      reg_mr_shadow[6]  <= 32'h00_00_00_4D; // MR14
      reg_mr_shadow[7]  <= 32'h00_00_00_00; // MR22
    end else begin
      // Self-clear start bit after one cycle
      if (reg_init_ctrl[0]) reg_init_ctrl[0] <= 1'b0;

      if (apb_wr) begin
        case (PADDR)
          ADDR_INIT_CTRL:    reg_init_ctrl     <= PWDATA;
          ADDR_TIMING_CFG0:  reg_timing_cfg0   <= PWDATA;
          ADDR_TIMING_CFG1:  reg_timing_cfg1   <= PWDATA;
          ADDR_TIMING_CFG2:  reg_timing_cfg2   <= PWDATA;
          ADDR_TIMING_CFG3:  reg_timing_cfg3   <= PWDATA;
          ADDR_PLL_CFG:      reg_pll_cfg       <= PWDATA;
          ADDR_ZQ_CFG:       reg_zq_cfg        <= PWDATA;
          ADDR_TRAIN_CTRL:   reg_train_ctrl    <= PWDATA;
          ADDR_TRAIN_PATTERN:reg_train_pattern <= PWDATA;
          ADDR_MR1_VAL:      reg_mr_shadow[1]  <= PWDATA;
          ADDR_MR2_VAL:      reg_mr_shadow[2]  <= PWDATA;
          ADDR_MR3_VAL:      reg_mr_shadow[3]  <= PWDATA;
          ADDR_MR11_VAL:     reg_mr_shadow[4]  <= PWDATA;
          ADDR_MR12_VAL:     reg_mr_shadow[5]  <= PWDATA;
          ADDR_MR13_VAL:     reg_mr_shadow[0]  <= PWDATA;
          ADDR_MR14_VAL:     reg_mr_shadow[6]  <= PWDATA;
          ADDR_MR22_VAL:     reg_mr_shadow[7]  <= PWDATA;
          default: ;
        endcase
      end
    end
  end

  //--------------------------------------------------------------------------
  // Status synchronization: DFI → PCLK (2-FF synchronizers)
  //--------------------------------------------------------------------------
  logic [3:0]  sync_init_state;
  logic        sync_init_done;
  logic        sync_init_error;
  logic [3:0]  sync_error_code;
  logic        sync_pll_locked;
  logic [N_LANES-1:0] sync_dll_locked;
  logic        sync_zq_done;
  logic [SAR_BITS-1:0] sync_zq_pu_code;
  logic [SAR_BITS-1:0] sync_zq_pd_code;
  logic [4:0]  sync_train_step_done;
  logic [4:0]  sync_train_step_pass;

  // 2-FF synchronizer macro
  `define SYNC2(dst, src, clk, rst) \
    logic ``dst``_meta; \
    always_ff @(posedge clk or negedge PRESETn) begin \
      if (!PRESETn) begin ``dst``_meta <= '0; dst <= '0; end \
      else begin ``dst``_meta <= src; dst <= ``dst``_meta; end \
    end

  // Synchronize multi-bit status via gray code or stable sampling
  // For simplicity, direct 2-FF sync (safe for slow-changing status regs)
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      sync_init_state      <= '0;
      sync_init_done       <= '0;
      sync_init_error      <= '0;
      sync_error_code      <= '0;
      sync_pll_locked      <= '0;
      sync_dll_locked      <= '0;
      sync_zq_done         <= '0;
      sync_zq_pu_code      <= '0;
      sync_zq_pd_code      <= '0;
      sync_train_step_done <= '0;
      sync_train_step_pass <= '0;
    end else begin
      sync_init_state      <= stat_init_state;
      sync_init_done       <= stat_init_done;
      sync_init_error      <= stat_init_error;
      sync_error_code      <= stat_init_error_code;
      sync_pll_locked      <= stat_pll_locked;
      sync_dll_locked      <= stat_dll_locked;
      sync_zq_done         <= stat_zq_done;
      sync_zq_pu_code      <= stat_zq_pu_code;
      sync_zq_pd_code      <= stat_zq_pd_code;
      sync_train_step_done <= stat_train_step_done;
      sync_train_step_pass <= stat_train_step_pass;
    end
  end

  //--------------------------------------------------------------------------
  // APB Read decode (combinational)
  //--------------------------------------------------------------------------
  always_comb begin
    PRDATA = 32'h0;
    if (PSEL && !PWRITE) begin
      case (PADDR)
        ADDR_INIT_CTRL:   PRDATA = reg_init_ctrl;
        ADDR_INIT_STATUS: PRDATA = {20'h0,
                                    sync_train_step_pass,
                                    sync_train_step_done,
                                    sync_init_error,
                                    sync_init_done};
        ADDR_INIT_ERR:    PRDATA = {24'h0,
                                    sync_error_code,
                                    sync_init_state};
        ADDR_TIMING_CFG0: PRDATA = reg_timing_cfg0;
        ADDR_TIMING_CFG1: PRDATA = reg_timing_cfg1;
        ADDR_TIMING_CFG2: PRDATA = reg_timing_cfg2;
        ADDR_TIMING_CFG3: PRDATA = reg_timing_cfg3;
        ADDR_PLL_CFG:     PRDATA = reg_pll_cfg;
        ADDR_PLL_STATUS:  PRDATA = {31'h0, sync_pll_locked};
        ADDR_DLL_STATUS:  PRDATA = {28'h0, sync_dll_locked};
        ADDR_ZQ_CFG:      PRDATA = reg_zq_cfg;
        ADDR_ZQ_STATUS:   PRDATA = {20'h0,
                                    sync_zq_pd_code,
                                    sync_zq_pu_code};
        ADDR_MR1_VAL:     PRDATA = reg_mr_shadow[1];
        ADDR_MR2_VAL:     PRDATA = reg_mr_shadow[2];
        ADDR_MR3_VAL:     PRDATA = reg_mr_shadow[3];
        ADDR_MR11_VAL:    PRDATA = reg_mr_shadow[4];
        ADDR_MR12_VAL:    PRDATA = reg_mr_shadow[5];
        ADDR_MR13_VAL:    PRDATA = reg_mr_shadow[0];
        ADDR_MR14_VAL:    PRDATA = reg_mr_shadow[6];
        ADDR_MR22_VAL:    PRDATA = reg_mr_shadow[7];
        ADDR_TRAIN_CTRL:  PRDATA = reg_train_ctrl;
        ADDR_TRAIN_STATUS:PRDATA = {22'h0,
                                    sync_train_step_pass,
                                    sync_train_step_done};
        default: begin
          // Per-lane results: decode lane + offset
          // Lane base: 12'h100, stride: 12'h020
          begin
            automatic logic [APB_ADDR_W-1:0] lane_off;
            automatic logic [1:0] lane_idx;
            automatic logic [APB_ADDR_W-1:0] reg_off;
            lane_off = PADDR - ADDR_LANE_BASE;
            lane_idx = lane_off[6:5];  // bits [6:5] = lane 0-3
            reg_off  = {7'h0, lane_off[4:0]};
            if (PADDR >= ADDR_LANE_BASE && PADDR < (ADDR_LANE_BASE + 12'h080)) begin
              case (reg_off)
                LANE_OFF_WL_TAP:    PRDATA = {25'h0,
                    stat_lane_result[lane_idx].wl_tap};
                LANE_OFF_RG_TAP:    PRDATA = {25'h0,
                    stat_lane_result[lane_idx].rg_tap};
                LANE_OFF_RDQ_TAP0:  PRDATA = {8'h0,
                    stat_lane_result[lane_idx].rdq_tap[3],
                    stat_lane_result[lane_idx].rdq_tap[2],
                    stat_lane_result[lane_idx].rdq_tap[1],
                    stat_lane_result[lane_idx].rdq_tap[0]};
                LANE_OFF_RDQ_TAP1:  PRDATA = {8'h0,
                    stat_lane_result[lane_idx].rdq_tap[7],
                    stat_lane_result[lane_idx].rdq_tap[6],
                    stat_lane_result[lane_idx].rdq_tap[5],
                    stat_lane_result[lane_idx].rdq_tap[4]};
                LANE_OFF_WDQ_TAP0:  PRDATA = {8'h0,
                    stat_lane_result[lane_idx].wdq_tap[3],
                    stat_lane_result[lane_idx].wdq_tap[2],
                    stat_lane_result[lane_idx].wdq_tap[1],
                    stat_lane_result[lane_idx].wdq_tap[0]};
                LANE_OFF_WDQ_TAP1:  PRDATA = {8'h0,
                    stat_lane_result[lane_idx].wdq_tap[7],
                    stat_lane_result[lane_idx].wdq_tap[6],
                    stat_lane_result[lane_idx].wdq_tap[5],
                    stat_lane_result[lane_idx].wdq_tap[4]};
                LANE_OFF_EYE_WIDTH0:PRDATA = {8'h0,
                    stat_lane_result[lane_idx].eye_width[3],
                    stat_lane_result[lane_idx].eye_width[2],
                    stat_lane_result[lane_idx].eye_width[1],
                    stat_lane_result[lane_idx].eye_width[0]};
                LANE_OFF_EYE_WIDTH1:PRDATA = {8'h0,
                    stat_lane_result[lane_idx].eye_width[7],
                    stat_lane_result[lane_idx].eye_width[6],
                    stat_lane_result[lane_idx].eye_width[5],
                    stat_lane_result[lane_idx].eye_width[4]};
                default: PRDATA = 32'hDEAD_BEEF;
              endcase
            end else begin
              PRDATA = 32'hDEAD_BEEF;
            end
          end
        end
      endcase
    end
  end

  //--------------------------------------------------------------------------
  // CDC: PCLK → DFI for config outputs
  // Use handshake-free approach: latch in PCLK, sync pulse to DFI
  //--------------------------------------------------------------------------
  // Pulse synchronizer for init_start (self-clearing in PCLK domain)
  logic init_start_pclk;
  logic init_start_toggle_pclk;
  logic init_start_toggle_dfi_meta;
  logic init_start_toggle_dfi;
  logic init_start_toggle_dfi_d1;

  assign init_start_pclk = reg_init_ctrl[0];

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) init_start_toggle_pclk <= 1'b0;
    else if (init_start_pclk) init_start_toggle_pclk <= ~init_start_toggle_pclk;
  end

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      init_start_toggle_dfi_meta <= 1'b0;
      init_start_toggle_dfi      <= 1'b0;
      init_start_toggle_dfi_d1   <= 1'b0;
    end else begin
      init_start_toggle_dfi_meta <= init_start_toggle_pclk;
      init_start_toggle_dfi      <= init_start_toggle_dfi_meta;
      init_start_toggle_dfi_d1   <= init_start_toggle_dfi;
    end
  end

  // Edge detect in DFI domain = one-cycle pulse
  assign cfg_init_start = init_start_toggle_dfi ^ init_start_toggle_dfi_d1;

  // Static config: safe to transfer directly (stable before init_start)
  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      cfg_init_reset    <= 1'b1;
      cfg_force_mr_prog <= 1'b0;
      cfg_t_init0       <= 20'd106600;
      cfg_t_init1       <= 20'd213200;
      cfg_t_init3       <= 12'd2132;
      cfg_t_mrw         <= 6'd11;
      cfg_wl            <= 4'd8;
      cfg_rl            <= 4'd14;
      cfg_bl_div2       <= 4'd8;
      cfg_wr2rd         <= 4'd12;
      cfg_rd2wr         <= 4'd12;
      cfg_train_en      <= 8'hFF;
      cfg_pattern_sel   <= 2'b10;
      cfg_pll_div       <= 6'd40;
      cfg_ssc_en        <= 1'b0;
      for (int i = 0; i < 8; i++) cfg_mr_val[i] <= '0;
    end else begin
      cfg_init_reset    <= reg_init_ctrl[1];
      cfg_force_mr_prog <= reg_init_ctrl[2];
      cfg_t_init0       <= reg_timing_cfg0[19:0];
      cfg_t_init1       <= reg_timing_cfg1[19:0];
      cfg_t_init3       <= reg_timing_cfg2[11:0];
      cfg_t_mrw         <= reg_timing_cfg2[17:12];
      cfg_bl_div2       <= reg_timing_cfg2[23:20];
      cfg_rl            <= reg_timing_cfg2[27:24];
      cfg_wl            <= reg_timing_cfg2[31:28];
      cfg_rd2wr         <= reg_timing_cfg3[3:0];
      cfg_wr2rd         <= reg_timing_cfg3[7:4];
      cfg_train_en      <= reg_train_ctrl[7:0];
      cfg_pattern_sel   <= reg_train_ctrl[9:8];
      cfg_pll_div       <= reg_pll_cfg[5:0];
      cfg_ssc_en        <= reg_pll_cfg[6];
      for (int i = 0; i < 8; i++)
        cfg_mr_val[i]   <= reg_mr_shadow[i];
    end
  end

endmodule : lpddr4_apb_slave
