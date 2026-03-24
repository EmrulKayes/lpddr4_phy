//==============================================================================
// lpddr4_phy_training.sv
// MRW Engine, MRW Sequencer, Training Eye Analyzer, Training Sweep Controller
//==============================================================================
`include "lpddr4_phy_init_pkg.sv"

//==============================================================================
// lpddr4_mrw_engine
// Issues a single LPDDR4 Mode Register Write (MRW) over the CA bus
// LPDDR4 MRW uses 2 CK cycles on the 6-bit CA bus (DDR CA)
//==============================================================================
module lpddr4_mrw_engine
  import lpddr4_phy_init_pkg::*;
(
  input  logic                clk,      // DFI clock
  input  logic                rst_n,

  // Request interface
  input  logic                mr_req,
  input  logic [7:0]          mr_addr,  // MA[7:0]
  input  logic [7:0]          mr_data,  // OP[7:0]
  output logic                mr_ack,   // one-cycle done pulse

  // CA bus outputs (override DFI during init)
  output logic [CA_WIDTH-1:0] ca_out,
  output logic                cs_n_out,
  output logic                cke_out,

  // Timing config
  input  logic [5:0]          cfg_t_mrw  // tMRW in DFI cycles
);

  typedef enum logic [2:0] {
    MRW_IDLE,
    MRW_CYC1_RISE,
    MRW_CYC1_FALL,
    MRW_CYC2_RISE,
    MRW_CYC2_FALL,
    MRW_WAIT_TMRW,
    MRW_DONE
  } mrw_state_t;

  mrw_state_t state;
  logic [7:0] ma_lat, op_lat;
  logic [5:0] tmrw_cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state    <= MRW_IDLE;
      cs_n_out <= 1'b1;
      ca_out   <= '0;
      cke_out  <= 1'b1;
      mr_ack   <= 1'b0;
      ma_lat   <= '0;
      op_lat   <= '0;
      tmrw_cnt <= '0;
    end else begin
      mr_ack <= 1'b0;

      case (state)

        MRW_IDLE: begin
          cs_n_out <= 1'b1;
          if (mr_req) begin
            ma_lat <= mr_addr;
            op_lat <= mr_data;
            state  <= MRW_CYC1_RISE;
          end
        end

        // Cycle 1 Rising: CA = MA[7:2]
        MRW_CYC1_RISE: begin
          ca_out   <= {ma_lat[7], ma_lat[6], ma_lat[5],
                       ma_lat[4], ma_lat[3], ma_lat[2]};
          cs_n_out <= 1'b0;
          state    <= MRW_CYC1_FALL;
        end

        // Cycle 1 Falling: CA = {MA[1:0], OP[5:2]}
        MRW_CYC1_FALL: begin
          ca_out   <= {ma_lat[1], ma_lat[0], op_lat[5],
                       op_lat[4], op_lat[3], op_lat[2]};
          cs_n_out <= 1'b0;
          state    <= MRW_CYC2_RISE;
        end

        // Cycle 2 Rising: CA = {OP[7:6], 4'b0000}
        MRW_CYC2_RISE: begin
          ca_out   <= {op_lat[7], op_lat[6], 4'b0000};
          cs_n_out <= 1'b0;
          state    <= MRW_CYC2_FALL;
        end

        // Cycle 2 Falling: NOP – deassert CS
        MRW_CYC2_FALL: begin
          ca_out   <= '0;
          cs_n_out <= 1'b1;
          tmrw_cnt <= cfg_t_mrw;
          state    <= MRW_WAIT_TMRW;
        end

        MRW_WAIT_TMRW: begin
          if (tmrw_cnt == 0) state <= MRW_DONE;
          else               tmrw_cnt <= tmrw_cnt - 1;
        end

        MRW_DONE: begin
          mr_ack <= 1'b1;
          state  <= MRW_IDLE;
        end

        default: state <= MRW_IDLE;
      endcase
    end
  end

endmodule : lpddr4_mrw_engine


//==============================================================================
// lpddr4_mrw_sequencer
// Programs a fixed sequence of MRW commands during init
// Also supports JTAG-triggered direct MR writes
//==============================================================================
module lpddr4_mrw_sequencer
  import lpddr4_phy_init_pkg::*;
(
  input  logic                   clk,
  input  logic                   rst_n,

  // Sequence trigger
  input  logic                   mr_seq_start,    // start auto-sequence
  output logic                   mr_seq_done,

  // JTAG direct write (takes priority over sequencer)
  input  logic                   jtag_mr_req,
  input  logic [7:0]             jtag_mr_addr,
  input  logic [7:0]             jtag_mr_data,

  // MRW engine interface
  output logic                   mr_req,
  output logic [7:0]             mr_addr,
  output logic [7:0]             mr_data,
  input  logic                   mr_ack,

  // Config register overrides (from APB/JTAG)
  input  logic [APB_DATA_W-1:0]  cfg_mr_val [0:7]  // index maps to mr_table
);

  //--------------------------------------------------------------------------
  // MR programming table
  // Index → {MR address, default data}
  //--------------------------------------------------------------------------
  typedef struct packed {
    logic [7:0] addr;
    logic [7:0] def_data;
  } mr_rom_entry_t;

  mr_rom_entry_t mr_table [0:N_MR_ENTRIES-1];

  // ROM initialization (constant lookup table)
  function automatic mr_rom_entry_t get_rom (input int i);
    case (i)
      0: get_rom = '{8'd13, 8'h00}; // MR13: FSP-WR setup
      1: get_rom = '{8'd1,  8'h54}; // MR1:  nWR=16, BL=16
      2: get_rom = '{8'd2,  8'h1F}; // MR2:  RL=14, WL=8
      3: get_rom = '{8'd3,  8'h31}; // MR3:  drive strength
      4: get_rom = '{8'd11, 8'h44}; // MR11: ODT config
      5: get_rom = '{8'd12, 8'h4D}; // MR12: CA VREF
      6: get_rom = '{8'd14, 8'h4D}; // MR14: DQ VREF
      7: get_rom = '{8'd22, 8'h00}; // MR22: SOC ODT
      default: get_rom = '{8'hFF, 8'h00};
    endcase
  endfunction

  // Config override: use APB value if non-zero, else ROM default
  function automatic logic [7:0] get_data(input int idx);
    automatic mr_rom_entry_t e = get_rom(idx);
    get_data = (cfg_mr_val[idx][7:0] != 8'h0) ? cfg_mr_val[idx][7:0]
                                                : e.def_data;
  endfunction

  //--------------------------------------------------------------------------
  // Sequencer FSM
  //--------------------------------------------------------------------------
  typedef enum logic [1:0] {
    SEQ_IDLE,
    SEQ_ISSUE,
    SEQ_WAIT,
    SEQ_DONE
  } seq_state_t;

  seq_state_t  state;
  logic [3:0]  entry_idx;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= SEQ_IDLE;
      entry_idx   <= '0;
      mr_req      <= 1'b0;
      mr_addr     <= '0;
      mr_data     <= '0;
      mr_seq_done <= 1'b0;
    end else begin
      mr_req      <= 1'b0;
      mr_seq_done <= 1'b0;

      // JTAG direct write takes priority
      if (jtag_mr_req && state == SEQ_IDLE) begin
        mr_req  <= 1'b1;
        mr_addr <= jtag_mr_addr;
        mr_data <= jtag_mr_data;
        // Wait for ack
      end else begin
        case (state)

          SEQ_IDLE: begin
            entry_idx <= '0;
            if (mr_seq_start) state <= SEQ_ISSUE;
          end

          SEQ_ISSUE: begin
            mr_req  <= 1'b1;
            mr_addr <= get_rom(entry_idx).addr;
            mr_data <= get_data(entry_idx);
            state   <= SEQ_WAIT;
          end

          SEQ_WAIT: begin
            if (mr_ack) begin
              if (entry_idx == N_MR_ENTRIES - 1)
                state <= SEQ_DONE;
              else begin
                entry_idx <= entry_idx + 1;
                state     <= SEQ_ISSUE;
              end
            end
          end

          SEQ_DONE: begin
            mr_seq_done <= 1'b1;
            state       <= SEQ_IDLE;
          end

        endcase
      end
    end
  end

endmodule : lpddr4_mrw_sequencer


//==============================================================================
// lpddr4_eye_analyzer
// Analyzes sweep pass/fail data to find optimal DQ delay tap codes
// Processes one byte lane (8 DQ bits) per invocation
//==============================================================================
module lpddr4_eye_analyzer
  import lpddr4_phy_init_pkg::*;
(
  input  logic                  clk,
  input  logic                  rst_n,

  // Result SRAM write port (from sweep controller)
  input  logic                  result_we,
  input  logic [TAP_BITS-1:0]  result_addr,
  input  logic [N_BITS-1:0]    result_data,  // pass/fail per bit at this tap

  // Control
  input  logic                  analyze_start,
  input  logic [TAP_BITS-1:0]  sweep_max_tap,

  // Per-bit results
  output logic [TAP_BITS-1:0]  left_edge  [N_BITS-1:0],
  output logic [TAP_BITS-1:0]  right_edge [N_BITS-1:0],
  output logic [TAP_BITS-1:0]  center_tap [N_BITS-1:0],
  output logic [TAP_BITS-1:0]  eye_width  [N_BITS-1:0],
  output logic [N_BITS-1:0]    bit_pass,      // 1=eye width >= MIN_EYE_WIDTH
  output logic                  all_pass,
  output logic                  analyze_done
);

  //--------------------------------------------------------------------------
  // Result SRAM: 2^TAP_BITS entries × N_BITS
  //--------------------------------------------------------------------------
  logic [N_BITS-1:0] result_mem [0:(1<<TAP_BITS)-1];

  always_ff @(posedge clk) begin
    if (result_we) result_mem[result_addr] <= result_data;
  end

  //--------------------------------------------------------------------------
  // Analyzer FSM
  //--------------------------------------------------------------------------
  typedef enum logic [1:0] {
    ANA_IDLE,
    ANA_SCAN,
    ANA_CALC,
    ANA_DONE
  } ana_state_t;

  ana_state_t          ana_state;
  logic [TAP_BITS-1:0] scan_tap;
  logic [N_BITS-1:0]   in_window;
  logic [N_BITS-1:0]   left_found;
  logic [N_BITS-1:0]   right_found;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ana_state    <= ANA_IDLE;
      scan_tap     <= '0;
      in_window    <= '0;
      left_found   <= '0;
      right_found  <= '0;
      bit_pass     <= '0;
      all_pass     <= 1'b0;
      analyze_done <= 1'b0;
      for (int b = 0; b < N_BITS; b++) begin
        left_edge[b]  <= '0;
        right_edge[b] <= '0;
        center_tap[b] <= '0;
        eye_width[b]  <= '0;
      end
    end else begin
      analyze_done <= 1'b0;

      case (ana_state)

        ANA_IDLE: begin
          if (analyze_start) begin
            scan_tap    <= '0;
            in_window   <= '0;
            left_found  <= '0;
            right_found <= '0;
            bit_pass    <= '0;
            ana_state   <= ANA_SCAN;
          end
        end

        ANA_SCAN: begin
          begin
            automatic logic [N_BITS-1:0] cur = result_mem[scan_tap];
            for (int b = 0; b < N_BITS; b++) begin
              if (!left_found[b]) begin
                if (cur[b]) begin
                  left_edge[b]  <= scan_tap;
                  left_found[b] <= 1'b1;
                  in_window[b]  <= 1'b1;
                end
              end else if (!right_found[b]) begin
                if (!cur[b]) begin
                  right_edge[b]  <= scan_tap - {{(TAP_BITS-1){1'b0}}, 1'b1};
                  right_found[b] <= 1'b1;
                  in_window[b]   <= 1'b0;
                end
              end
            end
          end

          if (scan_tap == sweep_max_tap) begin
            // Close any still-open windows
            for (int b = 0; b < N_BITS; b++) begin
              if (left_found[b] && !right_found[b]) begin
                right_edge[b]  <= scan_tap;
                right_found[b] <= 1'b1;
              end
            end
            ana_state <= ANA_CALC;
          end else begin
            scan_tap <= scan_tap + 1;
          end
        end

        ANA_CALC: begin
          for (int b = 0; b < N_BITS; b++) begin
            if (left_found[b] && right_found[b]) begin
              eye_width[b]  <= right_edge[b] - left_edge[b] + 1;
              center_tap[b] <= (right_edge[b] + left_edge[b]) >> 1;
              bit_pass[b]   <= ((right_edge[b] - left_edge[b] + 1) >=
                                TAP_BITS'(MIN_EYE_WIDTH)) ? 1'b1 : 1'b0;
            end else begin
              eye_width[b]  <= '0;
              center_tap[b] <= '0;
              bit_pass[b]   <= 1'b0;
            end
          end
          ana_state <= ANA_DONE;
        end

        ANA_DONE: begin
          all_pass     <= &bit_pass;
          analyze_done <= 1'b1;
          ana_state    <= ANA_IDLE;
        end

      endcase
    end
  end

endmodule : lpddr4_eye_analyzer


//==============================================================================
// lpddr4_sweep_ctrl
// Per-training-step sweep controller
// Drives delay tap codes, issues READ commands, collects pass/fail
// Invokes eye analyzer, applies resulting center codes
//==============================================================================
module lpddr4_sweep_ctrl
  import lpddr4_phy_init_pkg::*;
#(
  parameter int N_ITER   = 4    // read iterations per tap point
)(
  input  logic                         clk,
  input  logic                         rst_n,

  // Control
  input  logic                         sweep_start,
  input  logic [1:0]                   sweep_mode,      // SW_RDQ, SW_WDQ, etc.
  input  logic [TAP_BITS-1:0]         tap_start,
  input  logic [TAP_BITS-1:0]         tap_end,
  input  logic [TAP_BITS-1:0]         tap_step,
  output logic                         sweep_done,
  output logic                         sweep_error,

  // Per-bit delay config write bus (to data slices, all lanes)
  output logic [N_LANES-1:0]          cfg_lane_sel,
  output logic [2:0]                  cfg_bit_sel,
  output logic [TAP_BITS-1:0]        cfg_tap_val,
  output logic                         cfg_wr_en,
  output logic                         cfg_is_rx,

  // DFI read command
  output logic                         dfi_rd_req,
  input  logic                         dfi_rd_ack,
  input  logic [DFI_DATA_W-1:0]       dfi_rddata,
  input  logic                         dfi_rddata_valid,

  // Pattern generator
  input  logic [DFI_DATA_W-1:0]       expected_data,
  input  logic [1:0]                   cfg_pattern_sel,

  // Eye analyzer interface (broadcast to all lanes via lane_idx)
  output logic                         result_we,
  output logic [TAP_BITS-1:0]        result_addr,
  output logic [N_BITS-1:0]          result_data  [N_LANES-1:0],

  output logic                         analyze_start,
  output logic [TAP_BITS-1:0]        sweep_max_tap,
  input  logic                         analyze_done,
  input  logic [N_BITS-1:0]          center_tap   [N_LANES-1:0][N_BITS-1:0],
  input  logic                         all_pass     [N_LANES-1:0]
);

  //--------------------------------------------------------------------------
  // FSM
  //--------------------------------------------------------------------------
  typedef enum logic [3:0] {
    SW_IDLE, SW_SET_TAP, SW_SETTLE, SW_ISSUE_RD,
    SW_WAIT_DATA, SW_COMPARE, SW_ACCUM, SW_STORE,
    SW_NEXT_TAP, SW_ANALYZE, SW_WAIT_ANA, SW_APPLY, SW_DONE, SW_ERROR
  } sw_state_t;

  sw_state_t           state;
  logic [TAP_BITS-1:0] cur_tap;
  logic [2:0]          iter_cnt;
  logic [4:0]          settle_cnt;
  logic [2:0]          bit_idx;
  logic [1:0]          lane_idx;
  logic [N_BITS-1:0]  pass_accum [N_LANES-1:0];
  logic [2:0]          apply_bit;
  logic [1:0]          apply_lane;

  // Pattern LFSR (PRBS7)
  logic [6:0] lfsr;
  logic [DFI_DATA_W-1:0] prbs_pattern;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) lfsr <= 7'h01;
    else        lfsr <= {lfsr[5:0], lfsr[6] ^ lfsr[5]};
  end

  always_comb begin
    case (cfg_pattern_sel)
      2'b00:   prbs_pattern = {(DFI_DATA_W/8){8'h55}};  // 0101 pattern
      2'b01:   prbs_pattern = {(DFI_DATA_W/8){8'hFF}};  // all ones
      2'b10:   prbs_pattern = {DFI_DATA_W{lfsr[0]}};    // PRBS7
      default: prbs_pattern = {(DFI_DATA_W/8){8'hAA}};  // 1010 pattern
    endcase
  end

  //--------------------------------------------------------------------------
  // Main FSM
  //--------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state         <= SW_IDLE;
      sweep_done    <= 1'b0;
      sweep_error   <= 1'b0;
      cfg_wr_en     <= 1'b0;
      dfi_rd_req    <= 1'b0;
      result_we     <= 1'b0;
      analyze_start <= 1'b0;
      cur_tap       <= '0;
      iter_cnt      <= '0;
      settle_cnt    <= '0;
      bit_idx       <= '0;
      lane_idx      <= '0;
      apply_bit     <= '0;
      apply_lane    <= '0;
      for (int l = 0; l < N_LANES; l++) pass_accum[l] <= '0;
    end else begin
      cfg_wr_en     <= 1'b0;
      dfi_rd_req    <= 1'b0;
      result_we     <= 1'b0;
      analyze_start <= 1'b0;
      sweep_done    <= 1'b0;

      case (state)

        SW_IDLE: begin
          if (sweep_start) begin
            cur_tap    <= tap_start;
            iter_cnt   <= '0;
            bit_idx    <= '0;
            lane_idx   <= '0;
            apply_bit  <= '0;
            apply_lane <= '0;
            for (int l = 0; l < N_LANES; l++) pass_accum[l] <= '0;
            state <= SW_SET_TAP;
          end
        end

        // Write tap code to every bit of every lane
        SW_SET_TAP: begin
          cfg_lane_sel <= N_LANES'(1 << lane_idx);
          cfg_bit_sel  <= bit_idx;
          cfg_tap_val  <= cur_tap;
          cfg_is_rx    <= (sweep_mode == 2'(SW_RDQ));
          cfg_wr_en    <= 1'b1;

          if (bit_idx == N_BITS - 1) begin
            if (lane_idx == N_LANES - 1) begin
              bit_idx    <= '0;
              lane_idx   <= '0;
              settle_cnt <= SETTLE_CYCLES;
              state      <= SW_SETTLE;
            end else begin
              lane_idx <= lane_idx + 1;
              bit_idx  <= '0;
            end
          end else begin
            bit_idx <= bit_idx + 1;
          end
        end

        SW_SETTLE: begin
          if (settle_cnt == 0) state <= SW_ISSUE_RD;
          else                 settle_cnt <= settle_cnt - 1;
        end

        SW_ISSUE_RD: begin
          dfi_rd_req <= 1'b1;
          if (dfi_rd_ack) begin
            dfi_rd_req <= 1'b0;
            state      <= SW_WAIT_DATA;
          end
        end

        SW_WAIT_DATA: begin
          if (dfi_rddata_valid) state <= SW_COMPARE;
        end

        SW_COMPARE: begin
          // Per-lane, per-bit compare
          for (int l = 0; l < N_LANES; l++) begin
            automatic logic [N_BITS-1:0] rcv, exp, match;
            rcv   = dfi_rddata[l*N_BITS +: N_BITS];
            exp   = expected_data[l*N_BITS +: N_BITS];
            match = ~(rcv ^ exp);  // 1=match
            pass_accum[l] <= pass_accum[l] | match;
          end
          state <= SW_ACCUM;
        end

        SW_ACCUM: begin
          iter_cnt <= iter_cnt + 1;
          if (iter_cnt == N_ITER - 1) state <= SW_STORE;
          else                        state <= SW_ISSUE_RD;
        end

        SW_STORE: begin
          for (int l = 0; l < N_LANES; l++) begin
            result_data[l] <= pass_accum[l];
            pass_accum[l]  <= '0;
          end
          result_we   <= 1'b1;
          result_addr <= cur_tap;
          iter_cnt    <= '0;
          state       <= SW_NEXT_TAP;
        end

        SW_NEXT_TAP: begin
          if ((cur_tap + tap_step > tap_end) || (cur_tap == tap_end)) begin
            sweep_max_tap <= cur_tap;
            state         <= SW_ANALYZE;
          end else begin
            cur_tap <= cur_tap + tap_step;
            bit_idx <= '0;
            state   <= SW_SET_TAP;
          end
        end

        SW_ANALYZE: begin
          analyze_start <= 1'b1;
          state         <= SW_WAIT_ANA;
        end

        SW_WAIT_ANA: begin
          if (analyze_done) begin
            automatic logic ok = 1'b1;
            for (int l = 0; l < N_LANES; l++) ok &= all_pass[l];
            state <= ok ? SW_APPLY : SW_ERROR;
          end
        end

        // Write center codes back to delay registers
        SW_APPLY: begin
          cfg_lane_sel <= N_LANES'(1 << apply_lane);
          cfg_bit_sel  <= apply_bit;
          cfg_tap_val  <= center_tap[apply_lane][apply_bit];
          cfg_is_rx    <= (sweep_mode == 2'(SW_RDQ));
          cfg_wr_en    <= 1'b1;

          if (apply_bit == N_BITS - 1) begin
            if (apply_lane == N_LANES - 1) begin
              apply_bit  <= '0;
              apply_lane <= '0;
              state      <= SW_DONE;
            end else begin
              apply_lane <= apply_lane + 1;
              apply_bit  <= '0;
            end
          end else begin
            apply_bit <= apply_bit + 1;
          end
        end

        SW_DONE: begin
          sweep_done <= 1'b1;
          state      <= SW_IDLE;
        end

        SW_ERROR: begin
          sweep_error <= 1'b1;
          state       <= SW_IDLE;
        end

        default: state <= SW_IDLE;
      endcase
    end
  end

endmodule : lpddr4_sweep_ctrl


//==============================================================================
// lpddr4_training_top
// Top-level training sequencer: orders and runs all training steps
// WL → RG → RDQ → WDQ → VREF
//==============================================================================
module lpddr4_training_top
  import lpddr4_phy_init_pkg::*;
(
  input  logic                   clk,
  input  logic                   rst_n,

  // Control
  input  logic                   train_start,
  input  logic [N_TRAIN_STEPS-1:0] train_step_en,  // which steps to run
  output logic                   train_done,
  output logic                   train_error,

  // Step completion status (for APB read-back)
  output logic [N_TRAIN_STEPS-1:0] step_done,
  output logic [N_TRAIN_STEPS-1:0] step_pass,

  // Sweep controller interface (shared, muxed per step)
  output logic                   sweep_start,
  output logic [1:0]             sweep_mode,
  output logic [TAP_BITS-1:0]  tap_start_out,
  output logic [TAP_BITS-1:0]  tap_end_out,
  output logic [TAP_BITS-1:0]  tap_step_out,
  input  logic                   sweep_done,
  input  logic                   sweep_error,

  // MRW interface (for DRAM training mode entry/exit)
  output logic                   mr_req,
  output logic [7:0]             mr_addr,
  output logic [7:0]             mr_data,
  input  logic                   mr_ack,

  // DFI write enable (for pattern injection in WL/WDQ)
  output logic                   train_dfi_wr_en,

  // Config
  input  logic [3:0]             cfg_rl,
  input  logic [3:0]             cfg_wl,
  input  logic [1:0]             cfg_pattern_sel
);

  typedef enum logic [3:0] {
    TR_IDLE,
    TR_WL_ENTER,    TR_WL_SWEEP,    TR_WL_EXIT,
    TR_RG_SWEEP,
    TR_RDQ_SWEEP,
    TR_WDQ_ENTER,   TR_WDQ_SWEEP,   TR_WDQ_EXIT,
    TR_VREF_SWEEP,
    TR_DONE,
    TR_ERROR
  } train_fsm_t;

  train_fsm_t   state;
  logic         mr_pending;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state         <= TR_IDLE;
      train_done    <= 1'b0;
      train_error   <= 1'b0;
      sweep_start   <= 1'b0;
      sweep_mode    <= '0;
      mr_req        <= 1'b0;
      mr_addr       <= '0;
      mr_data       <= '0;
      train_dfi_wr_en <= 1'b0;
      step_done     <= '0;
      step_pass     <= '0;
      mr_pending    <= 1'b0;
      tap_start_out <= '0;
      tap_end_out   <= TAP_BITS'((1<<TAP_BITS)-1);
      tap_step_out  <= TAP_BITS'(1);
    end else begin
      sweep_start <= 1'b0;
      mr_req      <= 1'b0;
      train_done  <= 1'b0;

      case (state)

        TR_IDLE: begin
          step_done  <= '0;
          step_pass  <= '0;
          if (train_start) begin
            // Start with WL if enabled
            if (train_step_en[TR_WL]) state <= TR_WL_ENTER;
            else if (train_step_en[TR_RG]) state <= TR_RG_SWEEP;
            else if (train_step_en[TR_RDQ]) state <= TR_RDQ_SWEEP;
            else if (train_step_en[TR_WDQ]) state <= TR_WDQ_ENTER;
            else if (train_step_en[TR_VREF]) state <= TR_VREF_SWEEP;
            else state <= TR_DONE;
          end
        end

        //--------------------------------------------------------------------
        // Write Leveling
        // Enter via MR1[7]=1, sweep DQS phase vs CK, exit MR1[7]=0
        //--------------------------------------------------------------------
        TR_WL_ENTER: begin
          if (!mr_pending) begin
            mr_req   <= 1'b1;
            mr_addr  <= 8'd1;         // MR1
            mr_data  <= 8'h54 | 8'h80; // set bit7 = WL enable
            mr_pending <= 1'b1;
          end
          if (mr_ack) begin
            mr_pending <= 1'b0;
            sweep_start   <= 1'b1;
            sweep_mode    <= 2'(SW_WL);
            tap_start_out <= '0;
            tap_end_out   <= DLL_TAP_BITS'(127);
            tap_step_out  <= TAP_BITS'(1);
            state         <= TR_WL_SWEEP;
          end
        end

        TR_WL_SWEEP: begin
          if (sweep_done) begin
            step_done[TR_WL] <= 1'b1;
            step_pass[TR_WL] <= !sweep_error;
            if (sweep_error) state <= TR_ERROR;
            else             state <= TR_WL_EXIT;
          end else if (sweep_error) state <= TR_ERROR;
        end

        TR_WL_EXIT: begin
          if (!mr_pending) begin
            mr_req     <= 1'b1;
            mr_addr    <= 8'd1;       // MR1
            mr_data    <= 8'h54;      // clear WL bit
            mr_pending <= 1'b1;
          end
          if (mr_ack) begin
            mr_pending <= 1'b0;
            state <= train_step_en[TR_RG] ? TR_RG_SWEEP :
                     train_step_en[TR_RDQ] ? TR_RDQ_SWEEP :
                     train_step_en[TR_WDQ] ? TR_WDQ_ENTER :
                     train_step_en[TR_VREF] ? TR_VREF_SWEEP : TR_DONE;
          end
        end

        //--------------------------------------------------------------------
        // Read Gate Training
        //--------------------------------------------------------------------
        TR_RG_SWEEP: begin
          if (!step_done[TR_RG]) begin
            sweep_start   <= 1'b1;
            sweep_mode    <= 2'(SW_RG);
            tap_start_out <= '0;
            tap_end_out   <= DLL_TAP_BITS'(127);
            tap_step_out  <= TAP_BITS'(2); // coarse first
          end
          if (sweep_done) begin
            step_done[TR_RG] <= 1'b1;
            step_pass[TR_RG] <= !sweep_error;
            if (sweep_error) state <= TR_ERROR;
            else
              state <= train_step_en[TR_RDQ] ? TR_RDQ_SWEEP :
                       train_step_en[TR_WDQ] ? TR_WDQ_ENTER :
                       train_step_en[TR_VREF] ? TR_VREF_SWEEP : TR_DONE;
          end else if (sweep_error) state <= TR_ERROR;
        end

        //--------------------------------------------------------------------
        // Read DQ Training
        //--------------------------------------------------------------------
        TR_RDQ_SWEEP: begin
          if (!step_done[TR_RDQ]) begin
            sweep_start   <= 1'b1;
            sweep_mode    <= 2'(SW_RDQ);
            tap_start_out <= '0;
            tap_end_out   <= TAP_BITS'((1<<TAP_BITS)-1);
            tap_step_out  <= TAP_BITS'(1);
          end
          if (sweep_done) begin
            step_done[TR_RDQ] <= 1'b1;
            step_pass[TR_RDQ] <= !sweep_error;
            if (sweep_error) state <= TR_ERROR;
            else
              state <= train_step_en[TR_WDQ] ? TR_WDQ_ENTER :
                       train_step_en[TR_VREF] ? TR_VREF_SWEEP : TR_DONE;
          end else if (sweep_error) state <= TR_ERROR;
        end

        //--------------------------------------------------------------------
        // Write DQ Training: enable DRAM loopback via MR32 (vendor-specific)
        //--------------------------------------------------------------------
        TR_WDQ_ENTER: begin
          if (!mr_pending) begin
            mr_req     <= 1'b1;
            mr_addr    <= 8'd32;  // vendor-specific loopback MR
            mr_data    <= 8'h01;  // enable write loopback
            mr_pending <= 1'b1;
          end
          if (mr_ack) begin
            mr_pending    <= 1'b0;
            train_dfi_wr_en <= 1'b1;
            sweep_start   <= 1'b1;
            sweep_mode    <= 2'(SW_WDQ);
            tap_start_out <= '0;
            tap_end_out   <= TAP_BITS'((1<<TAP_BITS)-1);
            tap_step_out  <= TAP_BITS'(1);
            state         <= TR_WDQ_SWEEP;
          end
        end

        TR_WDQ_SWEEP: begin
          if (sweep_done) begin
            step_done[TR_WDQ] <= 1'b1;
            step_pass[TR_WDQ] <= !sweep_error;
            train_dfi_wr_en   <= 1'b0;
            if (sweep_error) state <= TR_ERROR;
            else             state <= TR_WDQ_EXIT;
          end else if (sweep_error) state <= TR_ERROR;
        end

        TR_WDQ_EXIT: begin
          if (!mr_pending) begin
            mr_req     <= 1'b1;
            mr_addr    <= 8'd32;
            mr_data    <= 8'h00;  // disable loopback
            mr_pending <= 1'b1;
          end
          if (mr_ack) begin
            mr_pending <= 1'b0;
            state <= train_step_en[TR_VREF] ? TR_VREF_SWEEP : TR_DONE;
          end
        end

        //--------------------------------------------------------------------
        // VREF Training (sweeps both timing and VREF DAC code)
        //--------------------------------------------------------------------
        TR_VREF_SWEEP: begin
          if (!step_done[TR_VREF]) begin
            sweep_start   <= 1'b1;
            sweep_mode    <= 2'(SW_RDQ); // RDQ at each VREF step
            tap_start_out <= '0;
            tap_end_out   <= TAP_BITS'((1<<TAP_BITS)-1);
            tap_step_out  <= TAP_BITS'(1);
          end
          if (sweep_done) begin
            step_done[TR_VREF] <= 1'b1;
            step_pass[TR_VREF] <= !sweep_error;
            if (sweep_error) state <= TR_ERROR;
            else             state <= TR_DONE;
          end else if (sweep_error) state <= TR_ERROR;
        end

        TR_DONE: begin
          train_done  <= 1'b1;
          train_error <= 1'b0;
          state       <= TR_IDLE;
        end

        TR_ERROR: begin
          train_done  <= 1'b0;
          train_error <= 1'b1;
          state       <= TR_IDLE;
        end

        default: state <= TR_IDLE;
      endcase
    end
  end

endmodule : lpddr4_training_top
