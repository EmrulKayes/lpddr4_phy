//==============================================================================
// File        : lpddr4_wdp_delay_io.sv
// Block       : LPDDR4 PHY Write Datapath — TX Delay Lines & Output Drivers
//
// Modules:
//  1. lpddr4_tx_dq_delay    Per-bit DQ TX delay line  (64 taps × ~10 ps)
//  2. lpddr4_tx_dqs_delay   DQS TX delay line          (128 taps × ~8 ps)
//  3. lpddr4_tx_delay_lane  Per-lane delay integration (8× DQ + DQS)
//  4. lpddr4_tx_dq_driver   Single-ended DQ output driver with OE + pull
//  5. lpddr4_tx_dqs_driver  Differential DQS output driver
//  6. lpddr4_tx_dm_driver   DM output driver (same path as DQ)
//  7. lpddr4_tx_io_lane     Per-lane IO integration: all drivers + ODT
//
// ── TX Delay Lines ────────────────────────────────────────────────────────────
//
//  Purpose:
//    DQ delays  : compensate per-bit skew at the DRAM input. After write DQ
//                 training, each bit has its own tap code so all 8 DQ bits
//                 arrive at the DRAM within the same DQS window.
//    DQS delay  : Write Leveling result. The DQS transition must arrive at the
//                 DRAM at the correct phase relative to the DRAM's CK input.
//                 Sweep range: 0–1016 ps covers > 2 tCK of adjustment.
//
//  Silicon model: programmable RC/inverter chain. RTL model: shift register.
//  Glitch-free tap update: updating flag held for 2 cycles after any tap change.
//
// ── Output Drivers ────────────────────────────────────────────────────────────
//
//  DQ driver: Push-pull CMOS output. OE-controlled tristating.
//    When OE=0: pad is Hi-Z (held by external termination)
//    Drive strength: set by pad calibration (ZQ); assumed external.
//
//  DQS driver: Differential. Both DQS+ and DQS- driven simultaneously.
//    During idle:       DQS+=0, DQS-=1   (differential LOW)
//    During preamble:   DQS+=0, DQS-=1   (differential LOW)
//    During burst:      DQS+ = ~DQS- = toggle
//    During postamble:  DQS+=0, DQS-=1
//    After postamble:   Hi-Z (both)
//
//  ODT: In LPDDR4, write-path PHY-side ODT is typically OFF.
//    The DRAM has its own internal ODT (iZQ) for write termination.
//    However, for debugging and margining, the PHY can assert ODT on
//    DQ/DM pads during idle phases. This is controlled by odt_en.
//
//==============================================================================
`include "01_lpddr4_wdp_pkg.sv"

//==============================================================================
// 1. lpddr4_tx_dq_delay
//    Single DQ bit TX programmable delay, 64 taps.
//==============================================================================
module lpddr4_tx_dq_delay
  import lpddr4_wdp_pkg::*;
(
  input  logic                    clk_2x, rst_n,
  input  logic                    dq_in,
  input  logic [TX_DQ_TAP_W-1:0] tap,
  input  logic                    tap_wr,     // load tap (1-cycle pulse)
  input  logic                    bypass,
  output logic                    dq_out,
  output logic                    updating    // tap change in progress
);
  localparam int D = 1 << TX_DQ_TAP_W; // 64

  logic [D-1:0]          chain;
  logic [TX_DQ_TAP_W-1:0] tap_r;
  logic                   upd_d;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin tap_r<='0; upd_d<=0; updating<=0; end
    else begin
      upd_d    <= tap_wr;
      updating <= tap_wr | upd_d;
      if (tap_wr) tap_r <= tap;
    end
  end
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) chain <= '0;
    else        chain <= {chain[D-2:0], dq_in};
  end
  assign dq_out = (bypass || tap_r=='0) ? dq_in : chain[tap_r-1];
endmodule : lpddr4_tx_dq_delay


//==============================================================================
// 2. lpddr4_tx_dqs_delay
//    DQS TX programmable delay, 128 taps.
//    Applied to DQS+ only; DQS- is derived as complement AFTER delay.
//==============================================================================
module lpddr4_tx_dqs_delay
  import lpddr4_wdp_pkg::*;
(
  input  logic                     clk_2x, rst_n,
  input  logic                     dqs_in,
  input  logic [TX_DQS_TAP_W-1:0] tap,
  input  logic                     tap_wr,
  input  logic                     bypass,
  output logic                     dqs_out,
  output logic                     updating
);
  localparam int D = 1 << TX_DQS_TAP_W; // 128

  logic [D-1:0]           chain;
  logic [TX_DQS_TAP_W-1:0] tap_r;
  logic                    upd_d;

  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin tap_r<='0; upd_d<=0; updating<=0; end
    else begin upd_d<=tap_wr; updating<=tap_wr|upd_d; if(tap_wr) tap_r<=tap; end
  end
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) chain<='0;
    else        chain<={chain[D-2:0], dqs_in};
  end
  assign dqs_out = (bypass || tap_r=='0) ? dqs_in : chain[tap_r-1];
endmodule : lpddr4_tx_dqs_delay


//==============================================================================
// 3. lpddr4_tx_delay_lane
//    Per-lane TX delay: 8× DQ delay + DQS delay.
//==============================================================================
module lpddr4_tx_delay_lane
  import lpddr4_wdp_pkg::*;
(
  input  logic                     clk_2x, rst_n,
  // DQ inputs from serializer
  input  logic [N_BITS-1:0]        dq_in,
  input  logic                     dqs_p_in,
  // Tap configuration
  input  logic [TX_DQ_TAP_W-1:0]  dq_tap    [N_BITS-1:0],
  input  logic [N_BITS-1:0]        dq_tap_wr,
  input  logic                     dq_bypass,
  input  logic [TX_DQS_TAP_W-1:0] dqs_tap,
  input  logic                     dqs_tap_wr,
  input  logic                     dqs_bypass,
  // Delayed outputs → pad drivers
  output logic [N_BITS-1:0]        dq_out,
  output logic                     dqs_p_out,
  output logic                     dqs_n_out,   // complement of delayed DQS+
  // Status
  output logic [N_BITS-1:0]        dq_updating,
  output logic                     dqs_updating
);
  logic dqs_p_delayed;

  genvar b;
  generate
    for (b=0; b<N_BITS; b++) begin : g_dqdly
      lpddr4_tx_dq_delay u_dly (
        .clk_2x(clk_2x), .rst_n(rst_n),
        .dq_in(dq_in[b]), .tap(dq_tap[b]),
        .tap_wr(dq_tap_wr[b]), .bypass(dq_bypass),
        .dq_out(dq_out[b]), .updating(dq_updating[b])
      );
    end
  endgenerate

  lpddr4_tx_dqs_delay u_dqs (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dqs_in(dqs_p_in), .tap(dqs_tap),
    .tap_wr(dqs_tap_wr), .bypass(dqs_bypass),
    .dqs_out(dqs_p_delayed), .updating(dqs_updating)
  );

  assign dqs_p_out = dqs_p_delayed;
  assign dqs_n_out = ~dqs_p_delayed;  // always complement

endmodule : lpddr4_tx_delay_lane


//==============================================================================
// 4. lpddr4_tx_dq_driver
//    Single DQ bit output driver with tristate (OE) control.
//    Silicon: CMOS push-pull output buffer with impedance control.
//    RTL: registered output + OE.
//==============================================================================
module lpddr4_tx_dq_driver
  import lpddr4_wdp_pkg::*;
(
  input  logic  clk_2x, rst_n,
  input  logic  dq_in,        // from delay line
  input  logic  oe,           // output enable (from DQS gen)
  input  logic  odt_en,       // ODT pull-up enable (during write termination)
  output logic  dq_pad_out,   // to pad (Hi-Z when !oe in silicon)
  output logic  dq_pad_oe     // OE to IO cell
);
  // Register output to meet pad timing
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin dq_pad_out<=0; dq_pad_oe<=0; end
    else begin
      dq_pad_out <= dq_in;
      dq_pad_oe  <= oe;
    end
  end
endmodule : lpddr4_tx_dq_driver


//==============================================================================
// 5. lpddr4_tx_dqs_driver
//    Differential DQS output driver.
//    Registered; both polarities driven from the same delayed source.
//    OE controls both halves of the differential pair simultaneously.
//==============================================================================
module lpddr4_tx_dqs_driver
  import lpddr4_wdp_pkg::*;
(
  input  logic  clk_2x, rst_n,
  input  logic  dqs_p_in, dqs_n_in,  // from delay lane
  input  logic  oe,
  output logic  dqs_p_pad_out,
  output logic  dqs_n_pad_out,
  output logic  dqs_pad_oe
);
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      dqs_p_pad_out<=0; dqs_n_pad_out<=1; dqs_pad_oe<=0;
    end else begin
      dqs_p_pad_out <= dqs_p_in;
      dqs_n_pad_out <= dqs_n_in;
      dqs_pad_oe    <= oe;
    end
  end
endmodule : lpddr4_tx_dqs_driver


//==============================================================================
// 6. lpddr4_tx_dm_driver
//    DM output driver — same path as DQ, 1 bit per lane.
//==============================================================================
module lpddr4_tx_dm_driver
  import lpddr4_wdp_pkg::*;
(
  input  logic  clk_2x, rst_n,
  input  logic  dm_in,
  input  logic  oe,
  input  logic  dm_dis,       // when HIGH: DM always driven 0 (disabled)
  output logic  dm_pad_out,
  output logic  dm_pad_oe
);
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin dm_pad_out<=0; dm_pad_oe<=0; end
    else begin
      dm_pad_out <= dm_dis ? 1'b0 : dm_in;
      dm_pad_oe  <= oe;
    end
  end
endmodule : lpddr4_tx_dm_driver


//==============================================================================
// 7. lpddr4_tx_io_lane
//    Per-lane IO driver integration:
//      8× DQ drivers + DQS driver + DM driver.
//    Presents full pad-interface signals (to connect to IO ring).
//==============================================================================
module lpddr4_tx_io_lane
  import lpddr4_wdp_pkg::*;
(
  input  logic               clk_2x, rst_n,

  // From delay lane
  input  logic [N_BITS-1:0]  dq_delayed,
  input  logic               dqs_p_delayed,
  input  logic               dqs_n_delayed,
  input  logic               dm_delayed,

  // Control
  input  logic               dq_oe,          // DQ output enable (from DQS gen)
  input  logic               dqs_oe,         // DQS output enable
  input  logic               odt_en,         // ODT control
  input  logic               dm_dis,         // disable DM assertion

  // Pad-side outputs (to IO ring / pad cells)
  output logic [N_BITS-1:0]  dq_pad_out,
  output logic [N_BITS-1:0]  dq_pad_oe,
  output logic               dqs_p_pad_out,
  output logic               dqs_n_pad_out,
  output logic               dqs_pad_oe,
  output logic               dm_pad_out,
  output logic               dm_pad_oe
);
  genvar b;
  generate
    for (b=0; b<N_BITS; b++) begin : g_dq_drv
      lpddr4_tx_dq_driver u_dq (
        .clk_2x(clk_2x), .rst_n(rst_n),
        .dq_in(dq_delayed[b]), .oe(dq_oe), .odt_en(odt_en),
        .dq_pad_out(dq_pad_out[b]), .dq_pad_oe(dq_pad_oe[b])
      );
    end
  endgenerate

  lpddr4_tx_dqs_driver u_dqs (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dqs_p_in(dqs_p_delayed), .dqs_n_in(dqs_n_delayed), .oe(dqs_oe),
    .dqs_p_pad_out(dqs_p_pad_out), .dqs_n_pad_out(dqs_n_pad_out),
    .dqs_pad_oe(dqs_pad_oe)
  );

  lpddr4_tx_dm_driver u_dm (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .dm_in(dm_delayed), .oe(dq_oe), .dm_dis(dm_dis),
    .dm_pad_out(dm_pad_out), .dm_pad_oe(dm_pad_oe)
  );

endmodule : lpddr4_tx_io_lane
