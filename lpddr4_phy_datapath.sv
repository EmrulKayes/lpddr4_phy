//==============================================================================
// lpddr4_phy_datapath.sv
// CA Path Controller, Write Path, Read Path, RW Turnaround, DFI Override MUX
//==============================================================================
`include "lpddr4_phy_init_pkg.sv"

//==============================================================================
// lpddr4_ca_path
// CA (Command/Address) path controller
// Handles normal DFI CA forwarding and init-mode CA override (for MRW/training)
// LPDDR4: 6-bit CA bus, DDR (commands on both rising and falling edges of CK)
//==============================================================================
module lpddr4_ca_path
  import lpddr4_phy_init_pkg::*;
(
  input  logic                  clk_2x,    // 2× clock for DDR serialization
  input  logic                  clk_dfi,   // DFI half-rate clock
  input  logic                  rst_n,

  // DFI CA inputs (from MC during normal operation)
  input  logic [CA_WIDTH-1:0]  dfi_address_p0,  // phase 0 (rising CK)
  input  logic [CA_WIDTH-1:0]  dfi_address_p1,  // phase 1 (falling CK)
  input  logic [1:0]           dfi_cs_n,
  input  logic [1:0]           dfi_cke,
  input  logic [1:0]           dfi_odt,

  // Init override CA inputs (from MRW engine during init)
  input  logic [CA_WIDTH-1:0]  init_ca,
  input  logic                 init_cs_n,
  input  logic                 init_cke,
  input  logic                 init_mode,   // 1=init owns CA, 0=MC owns CA

  // Physical outputs (to DRAM)
  output logic [CA_WIDTH-1:0]  phy_ca,      // serialized CA output
  output logic                 phy_cs_n_a,  // Channel A CS
  output logic                 phy_cs_n_b,  // Channel B CS
  output logic                 phy_cke_a,   // Channel A CKE
  output logic                 phy_cke_b,   // Channel B CKE
  output logic                 phy_ck_p,    // CK differential+
  output logic                 phy_ck_n,    // CK differential-

  // CA training control
  input  logic                 ca_train_en, // reflect CA on DQ[5:0] for training
  output logic [CA_WIDTH-1:0]  ca_loopback  // captured CA for training check
);

  //--------------------------------------------------------------------------
  // MUX: Init vs MC CA source
  //--------------------------------------------------------------------------
  logic [CA_WIDTH-1:0] mux_ca_p0;
  logic [CA_WIDTH-1:0] mux_ca_p1;
  logic                mux_cs_n;
  logic                mux_cke;

  always_comb begin
    if (init_mode) begin
      mux_ca_p0 = init_ca;      // init drives same CA on both edges
      mux_ca_p1 = init_ca;
      mux_cs_n  = init_cs_n;
      mux_cke   = init_cke;
    end else begin
      mux_ca_p0 = dfi_address_p0;
      mux_ca_p1 = dfi_address_p1;
      mux_cs_n  = dfi_cs_n[0];  // Channel A
      mux_cke   = dfi_cke[0];
    end
  end

  //--------------------------------------------------------------------------
  // DDR serializer: 2:1 (DFI half-rate → full-rate DDR on CA bus)
  // Rising edge of CK gets p0, falling edge gets p1
  //--------------------------------------------------------------------------
  logic [CA_WIDTH-1:0] ca_rise_ff;
  logic [CA_WIDTH-1:0] ca_fall_latch;

  // Registered at rising edge of 2× clock
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) ca_rise_ff <= '0;
    else        ca_rise_ff <= mux_ca_p0;
  end

  // Latch on falling edge (or transparent when clk_2x=0)
  always_latch begin
    if (!clk_2x) ca_fall_latch = mux_ca_p1;
  end

  // DDR output mux
  assign phy_ca = clk_2x ? ca_rise_ff : ca_fall_latch;

  //--------------------------------------------------------------------------
  // CS / CKE: single-ended, registered
  //--------------------------------------------------------------------------
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      phy_cs_n_a <= 1'b1;
      phy_cs_n_b <= 1'b1;
      phy_cke_a  <= 1'b0;
      phy_cke_b  <= 1'b0;
    end else begin
      phy_cs_n_a <= mux_cs_n;
      phy_cs_n_b <= init_mode ? init_cs_n : dfi_cs_n[1];  // Chan B
      phy_cke_a  <= mux_cke;
      phy_cke_b  <= init_mode ? init_cke  : dfi_cke[1];
    end
  end

  //--------------------------------------------------------------------------
  // CK differential pair (from PLL 2× clock)
  // In real implementation this is a clock buffer, not logic
  //--------------------------------------------------------------------------
  assign phy_ck_p = clk_2x;
  assign phy_ck_n = ~clk_2x;

  //--------------------------------------------------------------------------
  // CA training loopback capture
  //--------------------------------------------------------------------------
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) ca_loopback <= '0;
    else if (ca_train_en) ca_loopback <= phy_ca;
  end

endmodule : lpddr4_ca_path


//==============================================================================
// lpddr4_write_path
// DQ write path: FIFO → Serializer → TX delay → Output driver
// Handles one byte lane
//==============================================================================
module lpddr4_write_path
  import lpddr4_phy_init_pkg::*;
(
  input  logic               clk_2x,    // Full-rate core clock
  input  logic               clk_dfi,   // Half-rate DFI clock
  input  logic               rst_n,

  // DFI write data (4 phases = one DFI cycle = 2 DRAM tCK)
  input  logic [N_BITS*4-1:0] dfi_wrdata,
  input  logic [3:0]          dfi_wrdata_mask,
  input  logic                dfi_wrdata_en,

  // Per-bit TX delay tap codes (from training)
  input  logic [TAP_BITS-1:0] tx_tap [N_BITS-1:0],

  // DQS timing: write level trained tap
  input  logic [DLL_TAP_BITS-1:0] dqs_wl_tap,

  // ZQ impedance codes
  input  logic [SAR_BITS-1:0] zq_pu_code,
  input  logic [SAR_BITS-1:0] zq_pd_code,

  // DRAM outputs
  output logic [N_BITS-1:0]   dq_out,
  output logic [N_BITS-1:0]   dq_oe,    // output enable per bit
  output logic                 dm_out,   // data mask
  output logic                 dqs_out,
  output logic                 dqs_n_out,
  output logic                 dqs_oe
);

  //--------------------------------------------------------------------------
  // Write FIFO: 4-entry async FIFO, DFI clk → 2× clk
  //--------------------------------------------------------------------------
  logic [N_BITS*4-1:0] wr_fifo [0:3];
  logic [3:0]          dm_fifo [0:3];
  logic [1:0]          wr_ptr_dfi, rd_ptr_2x;

  // Write side (DFI clock)
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) wr_ptr_dfi <= '0;
    else if (dfi_wrdata_en) begin
      wr_fifo[wr_ptr_dfi] <= dfi_wrdata;
      dm_fifo[wr_ptr_dfi] <= dfi_wrdata_mask;
      wr_ptr_dfi          <= wr_ptr_dfi + 1;
    end
  end

  // Read side (2× clock — reads 2 phases per cycle)
  logic [N_BITS-1:0] fifo_rddata_even; // P0, P2
  logic [N_BITS-1:0] fifo_rddata_odd;  // P1, P3
  logic              fifo_dm_even;
  logic              fifo_dm_odd;
  logic              wr_en_2x_sync;

  // Synchronize wrdata_en to 2× clock domain (2-FF)
  logic wr_en_meta, wr_en_2x;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin wr_en_meta <= 0; wr_en_2x <= 0; end
    else begin
      wr_en_meta <= dfi_wrdata_en;
      wr_en_2x   <= wr_en_meta;
    end
  end

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) rd_ptr_2x <= '0;
    else if (wr_en_2x) rd_ptr_2x <= rd_ptr_2x + 1;
  end

  assign fifo_rddata_even = wr_fifo[rd_ptr_2x][0*N_BITS +: N_BITS];
  assign fifo_rddata_odd  = wr_fifo[rd_ptr_2x][1*N_BITS +: N_BITS];
  assign fifo_dm_even     = dm_fifo[rd_ptr_2x][0];
  assign fifo_dm_odd      = dm_fifo[rd_ptr_2x][1];

  //--------------------------------------------------------------------------
  // 2:1 Serializer: parallel 2×-clock data → DDR serial
  //--------------------------------------------------------------------------
  logic [N_BITS-1:0] ser_even_ff; // captured on rising edge
  logic [N_BITS-1:0] ser_odd_ff;  // captured on falling edge
  logic              dm_even_ff, dm_odd_ff;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      ser_even_ff <= '0;
      dm_even_ff  <= 1'b0;
    end else begin
      ser_even_ff <= fifo_rddata_even;
      dm_even_ff  <= fifo_dm_even;
    end
  end

  always_ff @(negedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      ser_odd_ff <= '0;
      dm_odd_ff  <= 1'b0;
    end else begin
      ser_odd_ff <= fifo_rddata_odd;
      dm_odd_ff  <= fifo_dm_odd;
    end
  end

  // DDR MUX: select rise/fall data based on clock phase
  logic [N_BITS-1:0] ser_out_pre_delay;
  logic              dm_pre_delay;

  assign ser_out_pre_delay = clk_2x ? ser_even_ff : ser_odd_ff;
  assign dm_pre_delay      = clk_2x ? dm_even_ff  : dm_odd_ff;

  //--------------------------------------------------------------------------
  // Per-bit TX delay lines (simplified: parameterized shift register)
  // In silicon: implemented as programmable RC/inverter delay chain
  //--------------------------------------------------------------------------
  logic [N_BITS-1:0] dq_delayed;

  genvar b;
  generate
    for (b = 0; b < N_BITS; b++) begin : gen_tx_delay
      // Model: shift register of depth tap_bits bits
      // In real implementation, this is a mux-based delay line
      logic [TAP_BITS-1:0] delay_line [0:(1<<TAP_BITS)-1];
      always_ff @(posedge clk_2x or negedge rst_n) begin
        if (!rst_n) begin
          for (int t = 0; t < (1<<TAP_BITS); t++) delay_line[t] <= '0;
        end else begin
          delay_line[0] <= ser_out_pre_delay[b];
          for (int t = 1; t < (1<<TAP_BITS); t++)
            delay_line[t] <= delay_line[t-1];
        end
      end
      assign dq_delayed[b] = delay_line[tx_tap[b]];
    end
  endgenerate

  //--------------------------------------------------------------------------
  // Output driver enable (gate from dfi_wrdata_en pipeline)
  //--------------------------------------------------------------------------
  logic oe_pipe;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) oe_pipe <= 1'b0;
    else        oe_pipe <= wr_en_2x;
  end

  assign dq_out = dq_delayed;
  assign dq_oe  = {N_BITS{oe_pipe}};
  assign dm_out = dm_pre_delay;

  //--------------------------------------------------------------------------
  // DQS Generator
  // Preamble (2tCK low) → Toggle (burst) → Postamble (0.5tCK low)
  //--------------------------------------------------------------------------
  typedef enum logic [1:0] {
    DQS_IDLE,
    DQS_PREAMBLE,
    DQS_BURST,
    DQS_POSTAMBLE
  } dqs_state_t;

  dqs_state_t dqs_state;
  logic [3:0] dqs_cnt;
  logic       dqs_raw;

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      dqs_state <= DQS_IDLE;
      dqs_cnt   <= '0;
      dqs_oe    <= 1'b0;
    end else begin
      case (dqs_state)
        DQS_IDLE: begin
          dqs_oe <= 1'b0;
          if (dfi_wrdata_en) begin
            dqs_cnt   <= 4'd4;  // 2tCK preamble = 4 half-cycles
            dqs_oe    <= 1'b1;
            dqs_state <= DQS_PREAMBLE;
          end
        end
        DQS_PREAMBLE: begin
          if (dqs_cnt == 0) begin
            dqs_cnt   <= 4'd15; // BL16 = 16 half-cycles
            dqs_state <= DQS_BURST;
          end else dqs_cnt <= dqs_cnt - 1;
        end
        DQS_BURST: begin
          if (dqs_cnt == 0) begin
            dqs_cnt   <= 4'd1;  // 0.5tCK postamble
            dqs_state <= DQS_POSTAMBLE;
          end else dqs_cnt <= dqs_cnt - 1;
        end
        DQS_POSTAMBLE: begin
          if (dqs_cnt == 0) begin
            dqs_oe    <= 1'b0;
            dqs_state <= DQS_IDLE;
          end else dqs_cnt <= dqs_cnt - 1;
        end
      endcase
    end
  end

  // DQS toggles at 2× rate during burst, held low during pre/postamble
  assign dqs_raw   = (dqs_state == DQS_BURST) ? clk_2x : 1'b0;
  assign dqs_out   = dqs_raw;
  assign dqs_n_out = ~dqs_raw;

endmodule : lpddr4_write_path


//==============================================================================
// lpddr4_read_path
// DQ read path: RX → Delay → DQS gate → Capture → Deserialize → FIFO
// Handles one byte lane
//==============================================================================
module lpddr4_read_path
  import lpddr4_phy_init_pkg::*;
(
  input  logic               clk_2x,
  input  logic               clk_dfi,
  input  logic               rst_n,

  // DRAM inputs
  input  logic [N_BITS-1:0]  dq_in,
  input  logic               dqs_in,
  input  logic               dqs_n_in,

  // Per-bit RX delay taps (from training)
  input  logic [TAP_BITS-1:0] rx_tap [N_BITS-1:0],

  // DQS gate timing (from training)
  input  logic [DLL_TAP_BITS-1:0] rg_tap,

  // VREF code (for comparator threshold)
  input  logic [5:0]         vref_code,

  // DQS gate control (from init FSM during burst)
  input  logic               dqs_gate_en,   // open gate for this burst

  // DFI read data output
  output logic [N_BITS*4-1:0] dfi_rddata,
  output logic               dfi_rddata_valid,
  input  logic               dfi_rddata_en   // pipeline trigger from MC
);

  //--------------------------------------------------------------------------
  // Differential DQS receiver
  //--------------------------------------------------------------------------
  logic dqs_diff;
  assign dqs_diff = dqs_in ^ ~dqs_n_in; // differential → single-ended

  //--------------------------------------------------------------------------
  // DQS gate
  // Only passes DQS when dqs_gate_en is active
  // Prevents noise capture between bursts
  //--------------------------------------------------------------------------
  logic dqs_gated;
  logic gate_open;

  // Gate FSM: opens during preamble, closes after burst
  typedef enum logic [1:0] {
    GATE_CLOSED, GATE_OPENING, GATE_OPEN, GATE_CLOSING
  } gate_state_t;

  gate_state_t gate_state;
  logic [3:0] gate_cnt;

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      gate_state <= GATE_CLOSED;
      gate_open  <= 1'b0;
      gate_cnt   <= '0;
    end else begin
      case (gate_state)
        GATE_CLOSED: begin
          gate_open <= 1'b0;
          if (dqs_gate_en) begin
            gate_cnt   <= 4'd3; // wait for preamble
            gate_state <= GATE_OPENING;
          end
        end
        GATE_OPENING: begin
          if (gate_cnt == 0) begin
            gate_open  <= 1'b1;
            gate_cnt   <= 4'd15; // BL16 = 16 half-cycles
            gate_state <= GATE_OPEN;
          end else gate_cnt <= gate_cnt - 1;
        end
        GATE_OPEN: begin
          if (gate_cnt == 0) begin
            gate_open  <= 1'b0;
            gate_state <= GATE_CLOSED;
          end else gate_cnt <= gate_cnt - 1;
        end
        default: gate_state <= GATE_CLOSED;
      endcase
    end
  end

  assign dqs_gated = gate_open ? dqs_diff : 1'b0;

  //--------------------------------------------------------------------------
  // Per-bit RX delay lines (symmetric to TX)
  //--------------------------------------------------------------------------
  logic [N_BITS-1:0] dq_delayed;

  genvar b;
  generate
    for (b = 0; b < N_BITS; b++) begin : gen_rx_delay
      logic [TAP_BITS-1:0] rx_delay_line [0:(1<<TAP_BITS)-1];
      always_ff @(posedge clk_2x or negedge rst_n) begin
        if (!rst_n) begin
          for (int t = 0; t < (1<<TAP_BITS); t++) rx_delay_line[t] <= '0;
        end else begin
          rx_delay_line[0] <= dq_in[b];
          for (int t = 1; t < (1<<TAP_BITS); t++)
            rx_delay_line[t] <= rx_delay_line[t-1];
        end
      end
      // VREF threshold applied (simplified: direct assignment for RTL model)
      // In silicon: dq_in[b] → sense amplifier with VREF → digital out
      assign dq_delayed[b] = rx_delay_line[rx_tap[b]];
    end
  endgenerate

  //--------------------------------------------------------------------------
  // DDR capture flip-flops (using gated DQS as clock)
  // posFF: captures on DQS rising edge
  // negFF: captures on DQS falling edge
  //--------------------------------------------------------------------------
  logic [N_BITS-1:0] dq_rise; // captured on DQS rising
  logic [N_BITS-1:0] dq_fall; // captured on DQS falling

  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) dq_rise <= '0;
    else        dq_rise <= dq_delayed;
  end

  always_ff @(negedge dqs_gated or negedge rst_n) begin
    if (!rst_n) dq_fall <= '0;
    else        dq_fall <= dq_delayed;
  end

  //--------------------------------------------------------------------------
  // 2:4 Deserializer
  // Every 2 DQS cycles produces 4 phases (P0–P3) for DFI
  //--------------------------------------------------------------------------
  logic [N_BITS-1:0] deser_p0, deser_p1, deser_p2, deser_p3;
  logic              deser_toggle; // alternates every DQS cycle

  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) begin
      deser_toggle <= 1'b0;
      deser_p0     <= '0;
      deser_p1     <= '0;
      deser_p2     <= '0;
      deser_p3     <= '0;
    end else begin
      deser_toggle <= ~deser_toggle;
      if (!deser_toggle) begin
        deser_p0 <= dq_rise;
        deser_p1 <= dq_fall;
      end else begin
        deser_p2 <= dq_rise;
        deser_p3 <= dq_fall;
      end
    end
  end

  //--------------------------------------------------------------------------
  // Read FIFO: async, DQS domain (write) → DFI clock (read)
  // Depth: 8 entries
  //--------------------------------------------------------------------------
  localparam int FIFO_DEPTH = 8;
  localparam int FIFO_ADDR  = 3;

  logic [N_BITS*4-1:0] rd_fifo [0:FIFO_DEPTH-1];
  logic [FIFO_ADDR:0]  wr_ptr_dqs;   // extra bit for full/empty
  logic [FIFO_ADDR:0]  rd_ptr_dfi;
  logic [FIFO_ADDR:0]  wr_ptr_gray;
  logic [FIFO_ADDR:0]  rd_ptr_gray;

  // Binary to gray
  function automatic logic [FIFO_ADDR:0] bin2gray(input logic [FIFO_ADDR:0] b);
    bin2gray = b ^ (b >> 1);
  endfunction

  // Write side (DQS domain)
  logic fifo_wr_en;
  assign fifo_wr_en = deser_toggle; // write once every 2 DQS cycles

  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr_dqs  <= '0;
      wr_ptr_gray <= '0;
    end else if (fifo_wr_en) begin
      rd_fifo[wr_ptr_dqs[FIFO_ADDR-1:0]] <=
        {deser_p3, deser_p2, deser_p1, deser_p0};
      wr_ptr_dqs  <= wr_ptr_dqs + 1;
      wr_ptr_gray <= bin2gray(wr_ptr_dqs + 1);
    end
  end

  // Sync wr_ptr to DFI domain
  logic [FIFO_ADDR:0] wr_ptr_gray_dfi_m, wr_ptr_gray_dfi;
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr_gray_dfi_m <= '0;
      wr_ptr_gray_dfi   <= '0;
    end else begin
      wr_ptr_gray_dfi_m <= wr_ptr_gray;
      wr_ptr_gray_dfi   <= wr_ptr_gray_dfi_m;
    end
  end

  // Read side (DFI domain) — driven by dfi_rddata_en pipeline
  logic [3:0] rddata_en_pipe;
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) rddata_en_pipe <= '0;
    else rddata_en_pipe <= {rddata_en_pipe[2:0], dfi_rddata_en};
  end

  logic fifo_rd_en;
  assign fifo_rd_en = rddata_en_pipe[3]; // delayed to match RL

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      rd_ptr_dfi      <= '0;
      rd_ptr_gray     <= '0;
      dfi_rddata      <= '0;
      dfi_rddata_valid<= 1'b0;
    end else begin
      dfi_rddata_valid <= 1'b0;
      if (fifo_rd_en) begin
        dfi_rddata       <= rd_fifo[rd_ptr_dfi[FIFO_ADDR-1:0]];
        dfi_rddata_valid <= 1'b1;
        rd_ptr_dfi       <= rd_ptr_dfi + 1;
        rd_ptr_gray      <= bin2gray(rd_ptr_dfi + 1);
      end
    end
  end

endmodule : lpddr4_read_path


//==============================================================================
// lpddr4_rw_turnaround
// Controls DQ bus direction switching between write and read bursts
// Enforces tWTR (write-to-read) and tRTW (read-to-write) gaps
//==============================================================================
module lpddr4_rw_turnaround
  import lpddr4_phy_init_pkg::*;
(
  input  logic        clk_dfi,
  input  logic        rst_n,
  input  logic        dfi_wrdata_en,
  input  logic        dfi_rddata_en,
  input  logic [3:0]  cfg_wr2rd,      // write-to-read gap in DFI cycles
  input  logic [3:0]  cfg_rd2wr,      // read-to-write gap in DFI cycles
  input  logic [3:0]  cfg_bl_div2,    // BL/2 in DFI cycles
  output logic        dq_oe,          // 1=PHY drives DQ (write)
  output logic        dqs_oe,         // 1=PHY drives DQS
  output logic        odt_wr,
  output logic        bus_busy,
  output logic        in_write,
  output logic        in_read,
  output logic        in_turnaround
);

  typedef enum logic [2:0] {
    TA_IDLE, TA_WRITE, TA_WR2RD, TA_READ, TA_RD2WR
  } ta_state_t;

  ta_state_t state;
  logic [3:0] burst_cnt;
  logic [3:0] gap_cnt;

  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      state         <= TA_IDLE;
      burst_cnt     <= '0;
      gap_cnt       <= '0;
      dq_oe         <= 1'b0;
      dqs_oe        <= 1'b0;
      odt_wr        <= 1'b0;
      bus_busy      <= 1'b0;
      in_write      <= 1'b0;
      in_read       <= 1'b0;
      in_turnaround <= 1'b0;
    end else begin
      case (state)

        TA_IDLE: begin
          dq_oe  <= 1'b0; dqs_oe <= 1'b0; odt_wr <= 1'b0;
          bus_busy <= 1'b0; in_write <= 1'b0;
          in_read <= 1'b0; in_turnaround <= 1'b0;
          if (dfi_wrdata_en) begin
            burst_cnt <= cfg_bl_div2 - 1;
            dq_oe     <= 1'b1; dqs_oe <= 1'b1; odt_wr <= 1'b1;
            bus_busy  <= 1'b1; in_write <= 1'b1;
            state     <= TA_WRITE;
          end else if (dfi_rddata_en) begin
            burst_cnt <= cfg_bl_div2 - 1;
            dq_oe     <= 1'b0; dqs_oe <= 1'b0;
            bus_busy  <= 1'b1; in_read <= 1'b1;
            state     <= TA_READ;
          end
        end

        TA_WRITE: begin
          if (burst_cnt == 0) begin
            gap_cnt       <= cfg_wr2rd - 1;
            dq_oe         <= 1'b0; dqs_oe <= 1'b0; odt_wr <= 1'b0;
            in_write      <= 1'b0; in_turnaround <= 1'b1;
            state         <= TA_WR2RD;
          end else burst_cnt <= burst_cnt - 1;
        end

        TA_WR2RD: begin
          if (gap_cnt == 0) begin
            in_turnaround <= 1'b0; bus_busy <= 1'b0;
            state         <= dfi_rddata_en ? TA_READ : TA_IDLE;
            if (dfi_rddata_en) begin
              burst_cnt <= cfg_bl_div2 - 1;
              bus_busy  <= 1'b1; in_read <= 1'b1;
            end
          end else gap_cnt <= gap_cnt - 1;
        end

        TA_READ: begin
          if (burst_cnt == 0) begin
            gap_cnt       <= cfg_rd2wr - 1;
            in_read       <= 1'b0; in_turnaround <= 1'b1;
            state         <= TA_RD2WR;
          end else burst_cnt <= burst_cnt - 1;
        end

        TA_RD2WR: begin
          if (gap_cnt == 0) begin
            in_turnaround <= 1'b0; bus_busy <= 1'b0;
            state         <= dfi_wrdata_en ? TA_WRITE : TA_IDLE;
            if (dfi_wrdata_en) begin
              burst_cnt <= cfg_bl_div2 - 1;
              dq_oe  <= 1'b1; dqs_oe <= 1'b1;
              odt_wr <= 1'b1; bus_busy <= 1'b1; in_write <= 1'b1;
            end
          end else gap_cnt <= gap_cnt - 1;
        end

        default: state <= TA_IDLE;
      endcase
    end
  end

endmodule : lpddr4_rw_turnaround


//==============================================================================
// lpddr4_dfi_override_mux
// Safely switches DFI bus ownership between MC and Init controller
// Prevents glitches and spurious DRAM commands during switchover
//==============================================================================
module lpddr4_dfi_override_mux
  import lpddr4_phy_init_pkg::*;
(
  input  logic                  clk_dfi,
  input  logic                  rst_n,
  input  logic                  init_mode,     // 1=init owns, 0=MC owns
  input  logic                  bus_busy,      // from turnaround controller

  // MC side inputs
  input  logic [CA_WIDTH-1:0]  mc_address_p0,
  input  logic [CA_WIDTH-1:0]  mc_address_p1,
  input  logic [1:0]           mc_cs_n,
  input  logic [1:0]           mc_cke,
  input  logic [1:0]           mc_odt,
  input  logic [DFI_DATA_W-1:0] mc_wrdata,
  input  logic [N_LANES-1:0]  mc_wrdata_mask,
  input  logic                 mc_wrdata_en,
  input  logic                 mc_rddata_en,

  // Init controller inputs
  input  logic [CA_WIDTH-1:0]  init_address,
  input  logic                 init_cs_n,
  input  logic                 init_cke,
  input  logic [DFI_DATA_W-1:0] init_wrdata,
  input  logic [N_LANES-1:0]  init_wrdata_mask,
  input  logic                 init_wrdata_en,
  input  logic                 init_rddata_en,

  // PHY-facing outputs
  output logic [CA_WIDTH-1:0]  phy_address_p0,
  output logic [CA_WIDTH-1:0]  phy_address_p1,
  output logic [1:0]           phy_cs_n,
  output logic [1:0]           phy_cke,
  output logic [1:0]           phy_odt,
  output logic [DFI_DATA_W-1:0] phy_wrdata,
  output logic [N_LANES-1:0]  phy_wrdata_mask,
  output logic                 phy_wrdata_en,
  output logic                 phy_rddata_en,

  // Read data (always passes through to MC)
  input  logic [DFI_DATA_W-1:0] phy_rddata,
  input  logic                 phy_rddata_valid,
  output logic [DFI_DATA_W-1:0] mc_rddata,
  output logic                 mc_rddata_valid,

  // Switchover status
  output logic                 mux_sel,        // current owner (1=init, 0=MC)
  output logic                 switchover_done // pulse on each switch
);

  logic pending_switch;
  logic pending_val;

  // Registered MUX select — only switches when bus idle
  always_ff @(posedge clk_dfi or negedge rst_n) begin
    if (!rst_n) begin
      mux_sel         <= 1'b1;   // Init owns on reset
      pending_switch  <= 1'b0;
      pending_val     <= 1'b0;
      switchover_done <= 1'b0;
    end else begin
      switchover_done <= 1'b0;

      if (init_mode != mux_sel) begin
        if (!bus_busy) begin
          mux_sel         <= init_mode;
          switchover_done <= 1'b1;
          pending_switch  <= 1'b0;
        end else begin
          pending_switch <= 1'b1;
          pending_val    <= init_mode;
        end
      end

      if (pending_switch && !bus_busy) begin
        mux_sel         <= pending_val;
        switchover_done <= 1'b1;
        pending_switch  <= 1'b0;
      end
    end
  end

  // Combinational MUX (glitch-free because mux_sel is registered)
  always_comb begin
    // Force CS high during any switchover in-progress cycle
    logic switch_active;
    switch_active = (init_mode != mux_sel);

    if (mux_sel) begin
      // Init controller owns DFI
      phy_address_p0  = init_address;
      phy_address_p1  = init_address;
      phy_cs_n        = switch_active ? 2'b11 : {1'b1, init_cs_n};
      phy_cke         = {1'b1, init_cke};
      phy_odt         = 2'b00;
      phy_wrdata      = init_wrdata;
      phy_wrdata_mask = init_wrdata_mask;
      phy_wrdata_en   = init_wrdata_en;
      phy_rddata_en   = init_rddata_en;
    end else begin
      // MC owns DFI
      phy_address_p0  = mc_address_p0;
      phy_address_p1  = mc_address_p1;
      phy_cs_n        = switch_active ? 2'b11 : mc_cs_n;
      phy_cke         = mc_cke;
      phy_odt         = mc_odt;
      phy_wrdata      = mc_wrdata;
      phy_wrdata_mask = mc_wrdata_mask;
      phy_wrdata_en   = mc_wrdata_en;
      phy_rddata_en   = mc_rddata_en;
    end
  end

  // Read data: always forwarded to MC
  assign mc_rddata       = phy_rddata;
  assign mc_rddata_valid = phy_rddata_valid;

endmodule : lpddr4_dfi_override_mux
