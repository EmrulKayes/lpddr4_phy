//==============================================================================
// lpddr4_phy_submodules.sv
// Sub-modules: Init Timer, ZQ SAR Calibration, DLL SAR Controller
//==============================================================================
`include "lpddr4_phy_init_pkg.sv"

//==============================================================================
// lpddr4_init_timer
// Programmable countdown timer used for all JEDEC init delays
//==============================================================================
module lpddr4_init_timer (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        timer_start,      // pulse: load and start
  input  logic [19:0] timer_target,     // countdown value (DFI cycles)
  output logic        timer_done        // one-cycle pulse when expired
);
  logic [19:0] cnt;
  logic        running;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cnt        <= '0;
      running    <= 1'b0;
      timer_done <= 1'b0;
    end else begin
      timer_done <= 1'b0;
      if (timer_start) begin
        cnt     <= timer_target;
        running <= 1'b1;
      end else if (running) begin
        if (cnt == 20'd0) begin
          running    <= 1'b0;
          timer_done <= 1'b1;
        end else begin
          cnt <= cnt - 20'd1;
        end
      end
    end
  end
endmodule : lpddr4_init_timer


//==============================================================================
// lpddr4_zq_cal
// ZQ SAR Calibration: independently calibrates PMOS pull-up and
// NMOS pull-down drive impedance against external 240Ω ZQREF resistor
//==============================================================================
module lpddr4_zq_cal
  import lpddr4_phy_init_pkg::*;
(
  input  logic                  clk,
  input  logic                  rst_n,
  input  logic                  zq_start,       // pulse to begin

  // Comparator interface (from analog ZQ block)
  input  logic                  comp_out_pu,    // 1=PU too strong
  input  logic                  comp_out_pd,    // 1=PD too strong
  output logic [SAR_BITS-1:0]   pu_drive_code,  // to analog PU array
  output logic [SAR_BITS-1:0]   pd_drive_code,  // to analog PD array
  output logic                  pu_cal_en,      // enable PU to comparator
  output logic                  pd_cal_en,      // enable PD to comparator

  // Outputs to IO drivers (broadcast after calibration)
  output logic [SAR_BITS-1:0]   zq_pu_code,
  output logic [SAR_BITS-1:0]   zq_pd_code,
  output logic                  zq_done,
  output logic                  zq_error
);
  import lpddr4_phy_init_pkg::zq_state_t;
  import lpddr4_phy_init_pkg::ZQ_IDLE, ZQ_PU_SETTLE, ZQ_PU_SAR;
  import lpddr4_phy_init_pkg::ZQ_PD_SETTLE, ZQ_PD_SAR, ZQ_BROADCAST, ZQ_DONE;

  localparam int SETTLE = 32;         // comparator settle cycles
  localparam int WDG    = 10'd512;    // watchdog: max SAR iterations

  zq_state_t          state;
  logic [SAR_BITS-1:0] sar_reg;
  logic [2:0]          sar_bit;        // current SAR bit (MSB first)
  logic [5:0]          settle_cnt;
  logic [9:0]          wdg_cnt;
  logic [SAR_BITS-1:0] pu_code_lat;
  logic [SAR_BITS-1:0] pd_code_lat;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= ZQ_IDLE;
      sar_reg     <= '0;
      sar_bit     <= SAR_BITS - 1;
      settle_cnt  <= '0;
      wdg_cnt     <= WDG;
      pu_code_lat <= '0;
      pd_code_lat <= '0;
      pu_cal_en   <= 1'b0;
      pd_cal_en   <= 1'b0;
      zq_done     <= 1'b0;
      zq_error    <= 1'b0;
    end else begin
      zq_done <= 1'b0;
      wdg_cnt <= (wdg_cnt > 0) ? wdg_cnt - 1 : '0;

      case (state)

        ZQ_IDLE: begin
          pu_cal_en <= 1'b0;
          pd_cal_en <= 1'b0;
          zq_error  <= 1'b0;
          if (zq_start) begin
            sar_reg             <= '0;
            sar_bit             <= SAR_BITS - 1;
            sar_reg[SAR_BITS-1] <= 1'b1;
            settle_cnt          <= SETTLE;
            wdg_cnt             <= WDG;
            pu_cal_en           <= 1'b1;
            pd_cal_en           <= 1'b0;
            state               <= ZQ_PU_SETTLE;
          end
        end

        ZQ_PU_SETTLE: begin
          if (settle_cnt == 0) state <= ZQ_PU_SAR;
          else                 settle_cnt <= settle_cnt - 1;
          if (wdg_cnt == 0)    state <= ZQ_IDLE; // watchdog
        end

        ZQ_PU_SAR: begin
          // SAR decision: if too strong, clear this bit
          if (comp_out_pu) sar_reg[sar_bit] <= 1'b0;

          if (sar_bit == 0) begin
            // Finalize PU result
            pu_code_lat <= comp_out_pu ? (sar_reg & ~({1'b1} << sar_bit))
                                       : sar_reg;
            // Reset for PD
            sar_reg             <= '0;
            sar_bit             <= SAR_BITS - 1;
            sar_reg[SAR_BITS-1] <= 1'b1;
            settle_cnt          <= SETTLE;
            pu_cal_en           <= 1'b0;
            pd_cal_en           <= 1'b1;
            state               <= ZQ_PD_SETTLE;
          end else begin
            sar_bit            <= sar_bit - 1;
            sar_reg[sar_bit-1] <= 1'b1;
            settle_cnt         <= SETTLE;
            state              <= ZQ_PU_SETTLE;
          end
        end

        ZQ_PD_SETTLE: begin
          if (settle_cnt == 0) state <= ZQ_PD_SAR;
          else                 settle_cnt <= settle_cnt - 1;
          if (wdg_cnt == 0)    state <= ZQ_IDLE;
        end

        ZQ_PD_SAR: begin
          if (comp_out_pd) sar_reg[sar_bit] <= 1'b0;

          if (sar_bit == 0) begin
            pd_code_lat <= comp_out_pd ? (sar_reg & ~({1'b1} << sar_bit))
                                       : sar_reg;
            pd_cal_en   <= 1'b0;
            state       <= ZQ_BROADCAST;
          end else begin
            sar_bit            <= sar_bit - 1;
            sar_reg[sar_bit-1] <= 1'b1;
            settle_cnt         <= SETTLE;
            state              <= ZQ_PD_SETTLE;
          end
        end

        ZQ_BROADCAST: begin
          zq_pu_code    <= pu_code_lat;
          zq_pd_code    <= pd_code_lat;
          pu_drive_code <= pu_code_lat;
          pd_drive_code <= pd_code_lat;
          state         <= ZQ_DONE;
        end

        ZQ_DONE: begin
          zq_done <= 1'b1;
          state   <= ZQ_IDLE;
        end

        default: state <= ZQ_IDLE;
      endcase
    end
  end

  // Drive current SAR code to comparator
  always_comb begin
    pu_drive_code = (state == ZQ_PU_SAR || state == ZQ_PU_SETTLE)
                    ? sar_reg : pu_code_lat;
    pd_drive_code = (state == ZQ_PD_SAR || state == ZQ_PD_SETTLE)
                    ? sar_reg : pd_code_lat;
  end

endmodule : lpddr4_zq_cal


//==============================================================================
// lpddr4_dll_ctrl
// DLL Successive Approximation Lock Controller (one per byte lane)
// Finds the tap setting where delay = 360° (one full clock period)
//==============================================================================
module lpddr4_dll_ctrl
  import lpddr4_phy_init_pkg::*;
(
  input  logic                    clk,       // DFI clock (control logic)
  input  logic                    rst_n,
  input  logic                    dll_start, // pulse: begin SAR lock
  input  logic                    dll_rstn,  // DLL analog reset

  // Phase detector (from DLL analog block)
  input  logic                    phase_lag,    // 1=delay too short (need more)
  input  logic                    phase_det_vld,// comparator result is stable

  // DLL tap output
  output logic [DLL_TAP_BITS-1:0] tap_sel,   // 0–127 tap code
  output logic                    tap_wr,    // latch tap into DLL

  // Background update (for periodic DLL tracking)
  input  logic                    update_req,
  output logic                    update_ack,

  // Status
  output logic                    dll_locked,
  output logic                    dll_error
);
  import lpddr4_phy_init_pkg::dll_state_t;
  import lpddr4_phy_init_pkg::DLL_IDLE, DLL_INIT, DLL_SETTLE, DLL_SAMPLE;
  import lpddr4_phy_init_pkg::DLL_ADJUST, DLL_LOCKED, DLL_TRACK, DLL_ERROR;

  localparam int TAP_MID   = 64;   // SAR start point (midrange)
  localparam int SETTLE    = 24;   // cycles per tap settle
  localparam int MAX_ITER  = 128;  // SAR watchdog

  dll_state_t          state;
  logic [DLL_TAP_BITS-1:0] sar_tap;
  logic [DLL_TAP_BITS-1:0] sar_step;
  logic [DLL_TAP_BITS-1:0] locked_tap;
  logic [5:0]              settle_cnt;
  logic [3:0]              lock_conf_cnt;
  logic [7:0]              iter_cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n || !dll_rstn) begin
      state         <= DLL_IDLE;
      sar_tap       <= DLL_TAP_BITS'(TAP_MID);
      sar_step      <= DLL_TAP_BITS'(64);
      locked_tap    <= DLL_TAP_BITS'(TAP_MID);
      settle_cnt    <= '0;
      lock_conf_cnt <= '0;
      iter_cnt      <= '0;
      tap_sel       <= DLL_TAP_BITS'(TAP_MID);
      tap_wr        <= 1'b0;
      dll_locked    <= 1'b0;
      dll_error     <= 1'b0;
      update_ack    <= 1'b0;
    end else begin
      tap_wr     <= 1'b0;
      update_ack <= 1'b0;

      case (state)

        DLL_IDLE: begin
          dll_locked    <= 1'b0;
          dll_error     <= 1'b0;
          lock_conf_cnt <= '0;
          if (dll_start) begin
            sar_tap  <= DLL_TAP_BITS'(TAP_MID);
            sar_step <= DLL_TAP_BITS'(64);
            iter_cnt <= '0;
            state    <= DLL_INIT;
          end
        end

        DLL_INIT: begin
          tap_sel    <= DLL_TAP_BITS'(TAP_MID);
          tap_wr     <= 1'b1;
          settle_cnt <= SETTLE;
          state      <= DLL_SETTLE;
        end

        DLL_SETTLE: begin
          if (settle_cnt == 0) state <= DLL_SAMPLE;
          else                 settle_cnt <= settle_cnt - 1;
        end

        DLL_SAMPLE: begin
          if (phase_det_vld) begin
            iter_cnt <= iter_cnt + 1;
            if (iter_cnt >= MAX_ITER) state <= DLL_ERROR;
            else                      state <= DLL_ADJUST;
          end
        end

        DLL_ADJUST: begin
          // Halve step
          sar_step <= {1'b0, sar_step[DLL_TAP_BITS-1:1]};

          if (phase_lag) begin
            // Too short → increase tap
            sar_tap <= sar_tap + {1'b0, sar_step[DLL_TAP_BITS-1:1]};
          end else begin
            // Too long → decrease tap
            sar_tap <= sar_tap - {1'b0, sar_step[DLL_TAP_BITS-1:1]};
          end

          if (sar_step[DLL_TAP_BITS-1:1] == 0) begin
            // SAR converged
            locked_tap <= sar_tap;
            tap_sel    <= sar_tap;
            tap_wr     <= 1'b1;
            settle_cnt <= SETTLE;
            state      <= DLL_SETTLE;
            // go to confirmation after next settle
          end else begin
            tap_sel    <= phase_lag
                         ? sar_tap + {1'b0, sar_step[DLL_TAP_BITS-1:1]}
                         : sar_tap - {1'b0, sar_step[DLL_TAP_BITS-1:1]};
            tap_wr     <= 1'b1;
            settle_cnt <= SETTLE;
            state      <= DLL_SETTLE;
          end
        end

        DLL_LOCKED: begin
          if (lock_conf_cnt >= LOCK_CONFIRM) begin
            dll_locked <= 1'b1;
            state      <= DLL_TRACK;
          end else begin
            lock_conf_cnt <= lock_conf_cnt + 1;
            settle_cnt    <= SETTLE;
            state         <= DLL_SETTLE;
          end
        end

        DLL_TRACK: begin
          if (update_req) begin
            settle_cnt <= SETTLE;
            state      <= DLL_SETTLE;
          end else if (phase_det_vld) begin
            // Fine ±1 tap tracking
            if (phase_lag && locked_tap < DLL_TAP_BITS'(126)) begin
              locked_tap <= locked_tap + 1;
              tap_sel    <= locked_tap + 1;
              tap_wr     <= 1'b1;
            end else if (!phase_lag && locked_tap > DLL_TAP_BITS'(1)) begin
              locked_tap <= locked_tap - 1;
              tap_sel    <= locked_tap - 1;
              tap_wr     <= 1'b1;
            end
            update_ack <= update_req;
          end
        end

        DLL_ERROR: begin
          dll_error  <= 1'b1;
          dll_locked <= 1'b0;
          if (dll_start) state <= DLL_IDLE;
        end

        default: state <= DLL_IDLE;
      endcase
    end
  end

endmodule : lpddr4_dll_ctrl
