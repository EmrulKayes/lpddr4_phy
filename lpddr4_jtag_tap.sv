//==============================================================================
// lpddr4_jtag_tap.sv
// JTAG TAP Controller for LPDDR4 PHY Init
// Implements IEEE 1149.1 TAP with PHY-specific DR registers:
//   - IDCODE (32-bit)
//   - PHY_CTRL (write init control)
//   - PHY_STAT (read back status)
//   - MR_PROG  (direct MR write)
//   - TRAIN_CTRL (training engine control)
//   - TAP_RDBACK (read trained tap values)
//   - BYPASS (1-bit)
//==============================================================================
`include "lpddr4_phy_init_pkg.sv"

module lpddr4_jtag_tap
  import lpddr4_phy_init_pkg::*;
(
  // JTAG signals
  input  logic        TCK,
  input  logic        TMS,
  input  logic        TDI,
  output logic        TDO,
  output logic        TDO_EN,    // TDO output enable (tri-state control)
  input  logic        TRST_N,    // Optional async reset

  // System clock domain for register outputs
  input  logic        clk_dfi,
  input  logic        rst_dfi_n,

  //--------------------------------------------------------------------------
  // JTAG → PHY Init control outputs (DFI clock domain)
  //--------------------------------------------------------------------------
  output logic        jtag_init_start,    // pulse
  output logic        jtag_init_reset,
  output logic        jtag_mr_req,        // direct MR write request
  output logic [7:0]  jtag_mr_addr,
  output logic [7:0]  jtag_mr_data,
  input  logic        jtag_mr_ack,

  output logic        jtag_train_start,
  output logic [4:0]  jtag_train_step_sel,

  //--------------------------------------------------------------------------
  // PHY Init status inputs (for JTAG read-back)
  //--------------------------------------------------------------------------
  input  logic [31:0] jtag_status_word,   // init_done, state, errors
  input  logic [31:0] jtag_tap_rdback,    // selected tap value read-back
  input  logic [3:0]  jtag_lane_sel_stat  // reflects which lane was selected
);

  //--------------------------------------------------------------------------
  // TAP State Machine (IEEE 1149.1)
  //--------------------------------------------------------------------------
  typedef enum logic [3:0] {
    TAP_RESET       = 4'h0,
    TAP_IDLE        = 4'h1,
    TAP_SELECT_DR   = 4'h2,
    TAP_CAPTURE_DR  = 4'h3,
    TAP_SHIFT_DR    = 4'h4,
    TAP_EXIT1_DR    = 4'h5,
    TAP_PAUSE_DR    = 4'h6,
    TAP_EXIT2_DR    = 4'h7,
    TAP_UPDATE_DR   = 4'h8,
    TAP_SELECT_IR   = 4'h9,
    TAP_CAPTURE_IR  = 4'hA,
    TAP_SHIFT_IR    = 4'hB,
    TAP_EXIT1_IR    = 4'hC,
    TAP_PAUSE_IR    = 4'hD,
    TAP_EXIT2_IR    = 4'hE,
    TAP_UPDATE_IR   = 4'hF
  } tap_state_t;

  tap_state_t tap_state;

  //--------------------------------------------------------------------------
  // TAP state machine transitions (TCK rising edge)
  //--------------------------------------------------------------------------
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin
      tap_state <= TAP_RESET;
    end else begin
      case (tap_state)
        TAP_RESET:      tap_state <= TMS ? TAP_RESET     : TAP_IDLE;
        TAP_IDLE:       tap_state <= TMS ? TAP_SELECT_DR : TAP_IDLE;
        TAP_SELECT_DR:  tap_state <= TMS ? TAP_SELECT_IR : TAP_CAPTURE_DR;
        TAP_CAPTURE_DR: tap_state <= TMS ? TAP_EXIT1_DR  : TAP_SHIFT_DR;
        TAP_SHIFT_DR:   tap_state <= TMS ? TAP_EXIT1_DR  : TAP_SHIFT_DR;
        TAP_EXIT1_DR:   tap_state <= TMS ? TAP_UPDATE_DR : TAP_PAUSE_DR;
        TAP_PAUSE_DR:   tap_state <= TMS ? TAP_EXIT2_DR  : TAP_PAUSE_DR;
        TAP_EXIT2_DR:   tap_state <= TMS ? TAP_UPDATE_DR : TAP_SHIFT_DR;
        TAP_UPDATE_DR:  tap_state <= TMS ? TAP_SELECT_DR : TAP_IDLE;
        TAP_SELECT_IR:  tap_state <= TMS ? TAP_RESET     : TAP_CAPTURE_IR;
        TAP_CAPTURE_IR: tap_state <= TMS ? TAP_EXIT1_IR  : TAP_SHIFT_IR;
        TAP_SHIFT_IR:   tap_state <= TMS ? TAP_EXIT1_IR  : TAP_SHIFT_IR;
        TAP_EXIT1_IR:   tap_state <= TMS ? TAP_UPDATE_IR : TAP_PAUSE_IR;
        TAP_PAUSE_IR:   tap_state <= TMS ? TAP_EXIT2_IR  : TAP_PAUSE_IR;
        TAP_EXIT2_IR:   tap_state <= TMS ? TAP_UPDATE_IR : TAP_SHIFT_IR;
        TAP_UPDATE_IR:  tap_state <= TMS ? TAP_SELECT_DR : TAP_IDLE;
        default:        tap_state <= TAP_RESET;
      endcase
    end
  end

  //--------------------------------------------------------------------------
  // IR register (4-bit)
  //--------------------------------------------------------------------------
  logic [3:0] ir_shift;    // shift register
  logic [3:0] ir_capture;  // captured IR

  // Capture/shift IR
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin
      ir_shift   <= 4'hF;  // BYPASS on reset
      ir_capture <= 4'hF;
    end else begin
      case (tap_state)
        TAP_CAPTURE_IR: ir_shift <= 4'b0001;    // capture: fixed pattern per spec
        TAP_SHIFT_IR:   ir_shift <= {TDI, ir_shift[3:1]};
        default: ;
      endcase
    end
  end

  // Update IR on falling edge (IEEE spec: update on falling TCK)
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) ir_capture <= 4'hF;
    else if (tap_state == TAP_UPDATE_IR)
      ir_capture <= ir_shift;
  end

  //--------------------------------------------------------------------------
  // DR Registers
  //--------------------------------------------------------------------------

  // BYPASS register (1-bit)
  logic bypass_dr;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) bypass_dr <= 1'b0;
    else if (tap_state == TAP_SHIFT_DR && ir_capture == JTAG_BYPASS)
      bypass_dr <= TDI;
  end

  // IDCODE register (32-bit, read-only)
  logic [31:0] idcode_dr;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) idcode_dr <= JTAG_IDCODE_VAL;
    else begin
      case (tap_state)
        TAP_CAPTURE_DR: if (ir_capture == JTAG_IDCODE)
                          idcode_dr <= JTAG_IDCODE_VAL;
        TAP_SHIFT_DR:   if (ir_capture == JTAG_IDCODE)
                          idcode_dr <= {TDI, idcode_dr[31:1]};
        default: ;
      endcase
    end
  end

  // PHY_CTRL register (32-bit write)
  // [0]:init_start [1]:init_reset [7:4]:reserved [31:8]:reserved
  logic [31:0] phy_ctrl_dr;
  logic [31:0] phy_ctrl_update;
  logic        phy_ctrl_update_en;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) phy_ctrl_dr <= '0;
    else begin
      case (tap_state)
        TAP_CAPTURE_DR: if (ir_capture == JTAG_PHY_CTRL)
                          phy_ctrl_dr <= '0;
        TAP_SHIFT_DR:   if (ir_capture == JTAG_PHY_CTRL)
                          phy_ctrl_dr <= {TDI, phy_ctrl_dr[31:1]};
        default: ;
      endcase
    end
  end

  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin
      phy_ctrl_update    <= '0;
      phy_ctrl_update_en <= 1'b0;
    end else begin
      phy_ctrl_update_en <= 1'b0;
      if (tap_state == TAP_UPDATE_DR && ir_capture == JTAG_PHY_CTRL) begin
        phy_ctrl_update    <= phy_ctrl_dr;
        phy_ctrl_update_en <= 1'b1;
      end
    end
  end

  // PHY_STAT register (32-bit read-back of status)
  logic [31:0] phy_stat_dr;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) phy_stat_dr <= '0;
    else begin
      case (tap_state)
        TAP_CAPTURE_DR: if (ir_capture == JTAG_PHY_STAT)
                          phy_stat_dr <= jtag_status_word;
        TAP_SHIFT_DR:   if (ir_capture == JTAG_PHY_STAT)
                          phy_stat_dr <= {TDI, phy_stat_dr[31:1]};
        default: ;
      endcase
    end
  end

  // MR_PROG register (24-bit: [7:0]=data, [15:8]=addr, [23:16]=cmd)
  logic [23:0] mr_prog_dr;
  logic [23:0] mr_prog_update;
  logic        mr_prog_update_en;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) mr_prog_dr <= '0;
    else begin
      case (tap_state)
        TAP_CAPTURE_DR: if (ir_capture == JTAG_MR_PROG) mr_prog_dr <= '0;
        TAP_SHIFT_DR:   if (ir_capture == JTAG_MR_PROG)
                          mr_prog_dr <= {TDI, mr_prog_dr[23:1]};
        default: ;
      endcase
    end
  end

  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin
      mr_prog_update    <= '0;
      mr_prog_update_en <= 1'b0;
    end else begin
      mr_prog_update_en <= 1'b0;
      if (tap_state == TAP_UPDATE_DR && ir_capture == JTAG_MR_PROG) begin
        mr_prog_update    <= mr_prog_dr;
        mr_prog_update_en <= 1'b1;
      end
    end
  end

  // TRAIN_CTRL register (8-bit: [4:0]=step_sel, [7:5]=reserved)
  logic [7:0] train_ctrl_dr;
  logic [7:0] train_ctrl_update;
  logic       train_ctrl_update_en;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) train_ctrl_dr <= '0;
    else begin
      case (tap_state)
        TAP_CAPTURE_DR: if (ir_capture == JTAG_TRAIN_CTRL)
                          train_ctrl_dr <= '0;
        TAP_SHIFT_DR:   if (ir_capture == JTAG_TRAIN_CTRL)
                          train_ctrl_dr <= {TDI, train_ctrl_dr[7:1]};
        default: ;
      endcase
    end
  end

  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin
      train_ctrl_update    <= '0;
      train_ctrl_update_en <= 1'b0;
    end else begin
      train_ctrl_update_en <= 1'b0;
      if (tap_state == TAP_UPDATE_DR && ir_capture == JTAG_TRAIN_CTRL) begin
        train_ctrl_update    <= train_ctrl_dr;
        train_ctrl_update_en <= 1'b1;
      end
    end
  end

  // TAP_RDBACK register (32-bit, read-back trained tap values)
  logic [31:0] tap_rdback_dr;
  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) tap_rdback_dr <= '0;
    else begin
      case (tap_state)
        TAP_CAPTURE_DR: if (ir_capture == JTAG_TAP_RDBACK)
                          tap_rdback_dr <= jtag_tap_rdback;
        TAP_SHIFT_DR:   if (ir_capture == JTAG_TAP_RDBACK)
                          tap_rdback_dr <= {TDI, tap_rdback_dr[31:1]};
        default: ;
      endcase
    end
  end

  //--------------------------------------------------------------------------
  // TDO mux (driven on falling edge of TCK per IEEE 1149.1)
  //--------------------------------------------------------------------------
  always_ff @(negedge TCK or negedge TRST_N) begin
    if (!TRST_N) begin
      TDO    <= 1'b0;
      TDO_EN <= 1'b0;
    end else if (tap_state == TAP_SHIFT_DR || tap_state == TAP_SHIFT_IR) begin
      TDO_EN <= 1'b1;
      case (ir_capture)
        JTAG_IDCODE:    TDO <= idcode_dr[0];
        JTAG_BYPASS:    TDO <= bypass_dr;
        JTAG_PHY_CTRL:  TDO <= phy_ctrl_dr[0];
        JTAG_PHY_STAT:  TDO <= phy_stat_dr[0];
        JTAG_MR_PROG:   TDO <= mr_prog_dr[0];
        JTAG_TRAIN_CTRL:TDO <= train_ctrl_dr[0];
        JTAG_TAP_RDBACK:TDO <= tap_rdback_dr[0];
        default:        TDO <= bypass_dr;
      endcase
      // IR shift
      if (tap_state == TAP_SHIFT_IR)
        TDO <= ir_shift[0];
    end else begin
      TDO_EN <= 1'b0;
    end
  end

  //--------------------------------------------------------------------------
  // CDC: TCK domain → DFI clock domain
  // Use toggle-based pulse synchronizers for update signals
  //--------------------------------------------------------------------------

  // jtag_init_start pulse synchronizer (TCK → DFI)
  logic jtag_ctrl_toggle_tck;
  logic jtag_ctrl_toggle_dfi_m, jtag_ctrl_toggle_dfi;
  logic jtag_ctrl_toggle_dfi_d1;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) jtag_ctrl_toggle_tck <= 1'b0;
    else if (phy_ctrl_update_en && phy_ctrl_update[0])
      jtag_ctrl_toggle_tck <= ~jtag_ctrl_toggle_tck;
  end

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      jtag_ctrl_toggle_dfi_m  <= 1'b0;
      jtag_ctrl_toggle_dfi    <= 1'b0;
      jtag_ctrl_toggle_dfi_d1 <= 1'b0;
    end else begin
      jtag_ctrl_toggle_dfi_m  <= jtag_ctrl_toggle_tck;
      jtag_ctrl_toggle_dfi    <= jtag_ctrl_toggle_dfi_m;
      jtag_ctrl_toggle_dfi_d1 <= jtag_ctrl_toggle_dfi;
    end
  end
  assign jtag_init_start = jtag_ctrl_toggle_dfi ^ jtag_ctrl_toggle_dfi_d1;

  // jtag_init_reset (level, sync to DFI)
  logic jtag_rst_toggle_tck;
  logic jtag_rst_m, jtag_rst_s;
  logic jtag_rst_d1;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) jtag_rst_toggle_tck <= 1'b0;
    else if (phy_ctrl_update_en)
      jtag_rst_toggle_tck <= phy_ctrl_update[1] ? ~jtag_rst_toggle_tck
                                                 : jtag_rst_toggle_tck;
  end

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      jtag_rst_m <= 1'b0;
      jtag_rst_s <= 1'b0;
      jtag_rst_d1<= 1'b0;
    end else begin
      jtag_rst_m  <= jtag_rst_toggle_tck;
      jtag_rst_s  <= jtag_rst_m;
      jtag_rst_d1 <= jtag_rst_s;
    end
  end
  assign jtag_init_reset = jtag_rst_s ^ jtag_rst_d1;

  // MR_PROG → DFI sync
  logic mr_prog_toggle_tck;
  logic mr_prog_toggle_m, mr_prog_toggle_s;
  logic mr_prog_toggle_d1;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) mr_prog_toggle_tck <= 1'b0;
    else if (mr_prog_update_en) mr_prog_toggle_tck <= ~mr_prog_toggle_tck;
  end

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      mr_prog_toggle_m <= 1'b0;
      mr_prog_toggle_s <= 1'b0;
      mr_prog_toggle_d1<= 1'b0;
    end else begin
      mr_prog_toggle_m  <= mr_prog_toggle_tck;
      mr_prog_toggle_s  <= mr_prog_toggle_m;
      mr_prog_toggle_d1 <= mr_prog_toggle_s;
    end
  end

  // Latch MR data in DFI domain when pulse detected
  logic mr_req_pulse;
  assign mr_req_pulse = mr_prog_toggle_s ^ mr_prog_toggle_d1;

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      jtag_mr_req  <= 1'b0;
      jtag_mr_addr <= '0;
      jtag_mr_data <= '0;
    end else begin
      jtag_mr_req <= mr_req_pulse;
      if (mr_req_pulse) begin
        jtag_mr_addr <= mr_prog_update[15:8];
        jtag_mr_data <= mr_prog_update[7:0];
      end
    end
  end

  // TRAIN_CTRL → DFI sync
  logic train_toggle_tck;
  logic train_toggle_m, train_toggle_s;
  logic train_toggle_d1;

  always_ff @(posedge TCK or negedge TRST_N) begin
    if (!TRST_N) train_toggle_tck <= 1'b0;
    else if (train_ctrl_update_en) train_toggle_tck <= ~train_toggle_tck;
  end

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      train_toggle_m  <= 1'b0;
      train_toggle_s  <= 1'b0;
      train_toggle_d1 <= 1'b0;
    end else begin
      train_toggle_m  <= train_toggle_tck;
      train_toggle_s  <= train_toggle_m;
      train_toggle_d1 <= train_toggle_s;
    end
  end

  logic train_req_pulse;
  assign train_req_pulse = train_toggle_s ^ train_toggle_d1;

  always_ff @(posedge clk_dfi or negedge rst_dfi_n) begin
    if (!rst_dfi_n) begin
      jtag_train_start    <= 1'b0;
      jtag_train_step_sel <= '0;
    end else begin
      jtag_train_start    <= train_req_pulse;
      if (train_req_pulse)
        jtag_train_step_sel <= train_ctrl_update[4:0];
    end
  end

endmodule : lpddr4_jtag_tap
