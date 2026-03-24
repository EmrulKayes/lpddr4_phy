//==============================================================================
// lpddr4_phy_init_fsm.sv
// Main LPDDR4 PHY Initialization FSM
// Sequences through: PLL → DLL → ZQ → DRAM reset → MR prog → Training
//==============================================================================
`include "lpddr4_phy_init_pkg.sv"

module lpddr4_phy_init_fsm
  import lpddr4_phy_init_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,

  // Config inputs (from APB/JTAG register block)
  input  logic        cfg_init_start,
  input  logic        cfg_init_reset,
  input  logic [19:0] cfg_t_init0,
  input  logic [19:0] cfg_t_init1,
  input  logic [11:0] cfg_t_init3,
  input  logic [5:0]  cfg_t_mrw,
  input  logic [3:0]  cfg_wl,
  input  logic [3:0]  cfg_rl,
  input  logic [N_TRAIN_STEPS-1:0] cfg_train_en,
  input  logic [1:0]  cfg_pattern_sel,

  // Also accept JTAG-sourced start/reset
  input  logic        jtag_init_start,
  input  logic        jtag_init_reset,

  // PLL interface
  output logic        pll_rstn,
  output logic [5:0]  pll_div_cfg,
  input  logic        pll_locked,

  // DLL interface (broadcast to all lanes)
  output logic        dll_rstn,
  output logic        dll_start,
  input  logic [N_LANES-1:0] dll_locked_all_vec,
  output logic        dll_update_req,
  input  logic [N_LANES-1:0] dll_update_ack_vec,

  // ZQ Cal interface
  output logic        zq_start,
  input  logic        zq_done,
  input  logic        zq_error,

  // DRAM control
  output logic        dram_resetn,
  output logic        cke,

  // MRW sequencer interface
  output logic        mr_seq_start,
  input  logic        mr_seq_done,

  // Training engine interface
  output logic        train_start,
  output logic [N_TRAIN_STEPS-1:0] train_step_en,
  input  logic        train_done,
  input  logic        train_error,

  // Timer interface (shared single timer)
  output logic        timer_start,
  output logic [19:0] timer_target,
  input  logic        timer_done,

  // DFI override MUX control
  output logic        init_mode,          // 1=init owns DFI
  input  logic        bus_busy,
  input  logic        switchover_done,

  // Status outputs (to APB status registers)
  output logic [3:0]  stat_state,
  output logic        stat_init_done,
  output logic        stat_init_error,
  output logic [3:0]  stat_error_code,
  output logic        stat_pll_locked,
  output logic [N_LANES-1:0] stat_dll_locked
);

  //--------------------------------------------------------------------------
  // Derived signals
  //--------------------------------------------------------------------------
  logic do_start;
  logic do_reset;
  logic dll_all_locked;

  assign do_start     = cfg_init_start | jtag_init_start;
  assign do_reset     = cfg_init_reset | jtag_init_reset;
  assign dll_all_locked = &dll_locked_all_vec;

  //--------------------------------------------------------------------------
  // State register
  //--------------------------------------------------------------------------
  init_state_t state, next_state;
  logic        state_entry;  // one-cycle pulse on any state transition

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n || do_reset)
      state <= S_RESET;
    else
      state <= next_state;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) state_entry <= 1'b0;
    else        state_entry <= (state != next_state);
  end

  //--------------------------------------------------------------------------
  // Watchdog counter
  //--------------------------------------------------------------------------
  localparam int WDG_CYCLES = 20'd900000; // ~845µs at 1066MHz
  logic [19:0] wdg_cnt;
  logic        wdg_en;
  logic        wdg_expire;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n || !wdg_en || state_entry)
      wdg_cnt <= WDG_CYCLES;
    else if (wdg_en && wdg_cnt != 0)
      wdg_cnt <= wdg_cnt - 1;
  end
  assign wdg_expire = wdg_en && (wdg_cnt == 0);

  //--------------------------------------------------------------------------
  // Next-state logic (combinational)
  //--------------------------------------------------------------------------
  always_comb begin
    next_state = state;
    case (state)
      S_RESET:      if (do_start)       next_state = S_PLL_START;
      S_PLL_START:                      next_state = S_PLL_WAIT;
      S_PLL_WAIT:   begin
                    if (pll_locked)     next_state = S_CLK_DIST;
                    if (wdg_expire)     next_state = S_ERROR;
                    end
      S_CLK_DIST:                       next_state = S_DLL_WAIT;
      S_DLL_WAIT:   begin
                    if (dll_all_locked) next_state = S_ZQ_CAL;
                    if (wdg_expire)     next_state = S_ERROR;
                    end
      S_ZQ_CAL:     begin
                    if (zq_done)        next_state = S_DRAM_RESET;
                    if (zq_error)       next_state = S_ERROR;
                    if (wdg_expire)     next_state = S_ERROR;
                    end
      S_DRAM_RESET: if (timer_done)     next_state = S_DRAM_CKE;
      S_DRAM_CKE:   if (timer_done)     next_state = S_WAIT_INIT3;
      S_WAIT_INIT3: if (timer_done)     next_state = S_MR_PROG;
      S_MR_PROG:    begin
                    if (mr_seq_done)    next_state = S_TRAINING;
                    if (wdg_expire)     next_state = S_ERROR;
                    end
      S_TRAINING:   begin
                    if (train_done)     next_state = S_HANDOFF;
                    if (train_error)    next_state = S_ERROR;
                    if (wdg_expire)     next_state = S_ERROR;
                    end
      S_HANDOFF:    if (switchover_done)next_state = S_DONE;
      S_DONE:       if (do_start)       next_state = S_RESET;
      S_ERROR:      if (do_reset)       next_state = S_RESET;
      default:                          next_state = S_RESET;
    endcase
  end

  //--------------------------------------------------------------------------
  // Output logic (registered for clean transitions)
  //--------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pll_rstn      <= 1'b0;
      pll_div_cfg   <= 6'd40;
      dll_rstn      <= 1'b0;
      dll_start     <= 1'b0;
      zq_start      <= 1'b0;
      dram_resetn   <= 1'b0;
      cke           <= 1'b0;
      mr_seq_start  <= 1'b0;
      train_start   <= 1'b0;
      train_step_en <= '0;
      timer_start   <= 1'b0;
      timer_target  <= '0;
      init_mode     <= 1'b1;
      wdg_en        <= 1'b0;
      dll_update_req<= 1'b0;
    end else begin
      // Default deasserts (one-cycle pulses)
      dll_start    <= 1'b0;
      zq_start     <= 1'b0;
      mr_seq_start <= 1'b0;
      train_start  <= 1'b0;
      timer_start  <= 1'b0;

      case (next_state)

        S_RESET: begin
          pll_rstn    <= 1'b0;
          dll_rstn    <= 1'b0;
          dram_resetn <= 1'b0;
          cke         <= 1'b0;
          init_mode   <= 1'b1;
          wdg_en      <= 1'b0;
        end

        S_PLL_START: begin
          pll_rstn    <= 1'b1;   // Release PLL reset
          wdg_en      <= 1'b1;
        end

        S_PLL_WAIT: begin
          pll_rstn    <= 1'b1;
          wdg_en      <= 1'b1;
        end

        S_CLK_DIST: begin
          pll_rstn    <= 1'b1;
          dll_rstn    <= 1'b1;   // Release DLL resets
          dll_start   <= 1'b1;   // Start DLL lock sequence (all lanes)
          wdg_en      <= 1'b1;
        end

        S_DLL_WAIT: begin
          pll_rstn    <= 1'b1;
          dll_rstn    <= 1'b1;
          wdg_en      <= 1'b1;
        end

        S_ZQ_CAL: begin
          pll_rstn    <= 1'b1;
          dll_rstn    <= 1'b1;
          wdg_en      <= 1'b1;
          if (state_entry) zq_start <= 1'b1;
        end

        S_DRAM_RESET: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b0;  // Hold DRAM in reset
          cke          <= 1'b0;
          if (state_entry) begin
            timer_start  <= 1'b1;
            timer_target <= {8'h0, cfg_t_init0[19:8]};
            // Note: using full cfg_t_init0 properly:
            timer_target <= cfg_t_init0;
          end
        end

        S_DRAM_CKE: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b1;  // Release DRAM reset
          cke          <= 1'b1;  // Assert CKE
          if (state_entry) begin
            timer_start  <= 1'b1;
            timer_target <= cfg_t_init1;
          end
        end

        S_WAIT_INIT3: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b1;
          cke          <= 1'b1;
          if (state_entry) begin
            timer_start  <= 1'b1;
            timer_target <= {8'h0, cfg_t_init3};
          end
        end

        S_MR_PROG: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b1;
          cke          <= 1'b1;
          wdg_en       <= 1'b1;
          if (state_entry) mr_seq_start <= 1'b1;
        end

        S_TRAINING: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b1;
          cke          <= 1'b1;
          wdg_en       <= 1'b1;
          train_step_en <= cfg_train_en;
          if (state_entry) train_start <= 1'b1;
        end

        S_HANDOFF: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b1;
          cke          <= 1'b1;
          init_mode    <= 1'b0;  // Request DFI handoff to MC
          wdg_en       <= 1'b0;
        end

        S_DONE: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          dram_resetn  <= 1'b1;
          cke          <= 1'b1;
          init_mode    <= 1'b0;
          wdg_en       <= 1'b0;
          // Periodic DLL update
          dll_update_req <= &dll_update_ack_vec ? 1'b0 : 1'b1;
        end

        S_ERROR: begin
          pll_rstn     <= 1'b1;
          dll_rstn     <= 1'b1;
          init_mode    <= 1'b1;  // Retain DFI ownership during error
          wdg_en       <= 1'b0;
        end

      endcase
    end
  end

  //--------------------------------------------------------------------------
  // Status outputs
  //--------------------------------------------------------------------------
  assign stat_state      = state[3:0];
  assign stat_pll_locked = pll_locked;
  assign stat_dll_locked = dll_locked_all_vec;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      stat_init_done  <= 1'b0;
      stat_init_error <= 1'b0;
      stat_error_code <= '0;
    end else begin
      stat_init_done  <= (state == S_DONE);
      stat_init_error <= (state == S_ERROR);
      // Latch error code (which state caused the error)
      if (next_state == S_ERROR && state != S_ERROR)
        stat_error_code <= state[3:0];
    end
  end

endmodule : lpddr4_phy_init_fsm
