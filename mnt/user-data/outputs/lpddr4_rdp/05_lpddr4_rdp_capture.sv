//==============================================================================
// File        : lpddr4_rdp_capture.sv
// Block       : LPDDR4 PHY Read Datapath — Capture, Deser, CDC, FIFO
//
// Modules:
//  1. lpddr4_ddr_capture    DDR capture flip-flops (rise + fall edge of DQS)
//  2. lpddr4_deser_2to4     2:4 deserializer (DDR bit stream → 4-phase word)
//  3. lpddr4_cdc_dqs_2x     Clock domain crossing: DQS → clk_2x
//  4. lpddr4_rx_async_fifo  Asynchronous FIFO: clk_2x write → clk_dfi read
//  5. lpddr4_rx_capture_lane Per-lane integration of all capture stages
//
// Signal path:
//
//  dqs_gated (DQS clk) ──────────────────────────────────────────────────────►
//                              ↓(posedge)          ↓(negedge)
//  dq_delayed[7:0] ──►  [rise_ff]            [fall_ff]
//                           │                   │
//                           └──── dq_rise[7:0] ─┘─── dq_fall[7:0]
//                                    │
//                             [2:4 deser, DQS clk]
//                             every 2 DQS cycles → {P3,P2,P1,P0}
//                                    │
//                              [toggle CDC → 2x]
//                                    │ (clk_2x domain)
//                              [async FIFO write]
//                                    ║═══════════════════╗
//                                                  (clk_dfi domain)
//                                               [async FIFO read]
//                                                        │
//                                           lane_rdata[31:0] → DFI mux
//
// DDR capture note:
//   LPDDR4 DQ transitions on BOTH edges of DQS (DDR data).
//   BL=16: 16 bits per pin per burst = 8 rising + 8 falling captures.
//   rise_ff: D0, D2, D4, D6, D8, D10, D12, D14
//   fall_ff: D1, D3, D5, D7, D9, D11, D13, D15
//
// 2:4 deser note:
//   DFI is half-rate: 4 phases per DFI cycle.
//   One DFI word = 2 consecutive DQS cycles (4 bits per pin):
//     DQS cycle N  : P0=rise[N], P1=fall[N]
//     DQS cycle N+1: P2=rise[N+1], P3=fall[N+1]
//   BL=16 produces 4 DFI words (4 DFI cycles of valid data).
//==============================================================================
`include "01_lpddr4_rdp_pkg.sv"

//==============================================================================
// 1. lpddr4_ddr_capture
//    DDR capture flip-flops (one instance per lane, covers all 8 bits).
//    rise_ff: clocked by posedge dqs_gated
//    fall_ff: clocked by negedge dqs_gated
//==============================================================================
module lpddr4_ddr_capture
  import lpddr4_rdp_pkg::*;
(
  input  logic             dqs_gated,  // gated DQS = source-sync clock
  input  logic             rst_n,
  input  logic [N_BITS-1:0] dq_in,    // all 8 DQ bits after delay lines
  output logic [N_BITS-1:0] dq_rise,  // captured at DQS rising edge
  output logic [N_BITS-1:0] dq_fall   // captured at DQS falling edge
);
  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) dq_rise <= '0;
    else        dq_rise <= dq_in;
  end
  always_ff @(negedge dqs_gated or negedge rst_n) begin
    if (!rst_n) dq_fall <= '0;
    else        dq_fall <= dq_in;
  end
endmodule : lpddr4_ddr_capture


//==============================================================================
// 2. lpddr4_deser_2to4
//    2:4 DDR deserializer (DQS clock domain)
//
//    toggle bit alternates every DQS rising edge:
//      even cycle (toggle=0): store P0=rise, P1=fall
//      odd  cycle (toggle=1): output {P0,P1, P2=rise, P3=fall}, pulse valid
//
//    deser_valid: 1-cycle pulse every 2 DQS rising edges = 1 DFI word ready
//    gate_open is used to reset the phase toggle on gate close
//==============================================================================
module lpddr4_deser_2to4
  import lpddr4_rdp_pkg::*;
(
  input  logic               dqs_gated, rst_n,
  input  logic [N_BITS-1:0]  dq_rise, dq_fall,
  input  logic               gate_open,
  output logic [N_BITS-1:0]  p0, p1, p2, p3,
  output logic               deser_valid
);
  logic               cyc_tog;
  logic [N_BITS-1:0]  p0_r, p1_r;

  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) begin
      cyc_tog<=0; p0_r<='0; p1_r<='0;
      p0<='0; p1<='0; p2<='0; p3<='0;
      deser_valid<=0;
    end else begin
      deser_valid <= 1'b0;
      if (!gate_open) begin
        cyc_tog <= 1'b0;  // reset alignment when gate closes
      end else begin
        cyc_tog <= ~cyc_tog;
        if (!cyc_tog) begin         // even cycle
          p0_r <= dq_rise;
          p1_r <= dq_fall;
        end else begin              // odd cycle — emit word
          p0 <= p0_r;   p1 <= p1_r;
          p2 <= dq_rise; p3 <= dq_fall;
          deser_valid <= 1'b1;
        end
      end
    end
  end
endmodule : lpddr4_deser_2to4


//==============================================================================
// 3. lpddr4_cdc_dqs_2x
//    Clock domain crossing: DQS domain → clk_2x
//
//    Method: toggle-on-valid + 2-FF sync + edge-detect → sample pulse.
//    Data is held stable after deser_valid until next valid, so capturing
//    at the synchronized edge is always safe.
//
//    Width: 4 × N_BITS = 32 bits per lane.
//==============================================================================
module lpddr4_cdc_dqs_2x
  import lpddr4_rdp_pkg::*;
(
  input  logic               dqs_gated,
  input  logic [N_BITS-1:0]  p0_dqs, p1_dqs, p2_dqs, p3_dqs,
  input  logic               deser_valid,
  input  logic               clk_2x, rst_n,
  output logic [N_BITS-1:0]  p0_2x, p1_2x, p2_2x, p3_2x,
  output logic               valid_2x
);
  // Toggle in DQS domain on each valid
  logic tog_dqs;
  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) tog_dqs <= 0;
    else if (deser_valid) tog_dqs <= ~tog_dqs;
  end

  // Hold data in DQS domain
  logic [N_BITS-1:0] p0h, p1h, p2h, p3h;
  always_ff @(posedge dqs_gated or negedge rst_n) begin
    if (!rst_n) begin p0h<='0; p1h<='0; p2h<='0; p3h<='0; end
    else if (deser_valid) begin p0h<=p0_dqs; p1h<=p1_dqs; p2h<=p2_dqs; p3h<=p3_dqs; end
  end

  // 2-FF sync in clk_2x
  logic tog_m, tog_s, tog_d;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin tog_m<=0; tog_s<=0; tog_d<=0; end
    else begin tog_m<=tog_dqs; tog_s<=tog_m; tog_d<=tog_s; end
  end
  wire sample = tog_s ^ tog_d;

  // Capture data in clk_2x on sample pulse
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin p0_2x<='0; p1_2x<='0; p2_2x<='0; p3_2x<='0; valid_2x<=0; end
    else begin
      valid_2x <= 1'b0;
      if (sample) begin
        p0_2x<=p0h; p1_2x<=p1h; p2_2x<=p2h; p3_2x<=p3h;
        valid_2x<=1'b1;
      end
    end
  end
endmodule : lpddr4_cdc_dqs_2x


//==============================================================================
// 4. lpddr4_rx_async_fifo
//    Asynchronous elasticity FIFO: clk_2x write → clk_dfi read
//
//    Depth: FIFO_DEPTH = 8 (holds 2 full BL16 bursts)
//    Width: FIFO_DATA_W = 32 bits (4 phases × 8 bits per lane)
//
//    Gray-code pointers eliminate multi-bit transitions across CDC.
//    Full condition  (write side): wptr_gray == {~rptr_gray[W:W-1], rptr_gray[W-2:0]}
//    Empty condition (read  side): rptr_gray == wptr_gray_synced
//==============================================================================
module lpddr4_rx_async_fifo
  import lpddr4_rdp_pkg::*;
(
  // Write side (clk_2x)
  input  logic                   wclk, wrst_n,
  input  logic [FIFO_DATA_W-1:0] wdata,
  input  logic                   wen,
  output logic                   wfull,
  output logic                   woverflow,
  // Read side (clk_dfi)
  input  logic                   rclk, rrst_n,
  output logic [FIFO_DATA_W-1:0] rdata,
  input  logic                   ren,
  output logic                   rempty,
  output logic                   runderflow,
  // Status (read-clock domain)
  output fifo_stat_t              stat
);
  // ── Memory ───────────────────────────────────────────────────────────────
  logic [FIFO_DATA_W-1:0] mem [0:FIFO_DEPTH-1];

  // ── Write side ────────────────────────────────────────────────────────────
  logic [FIFO_PTR_W:0] wptr_bin, wptr_gray;
  logic [FIFO_PTR_W:0] rptr_gray_wclk1, rptr_gray_wclk2;  // synchronized

  always_ff @(posedge wclk or negedge wrst_n) begin
    if (!wrst_n) begin wptr_bin<=0; wptr_gray<=0; woverflow<=0; end
    else begin
      if (wen && !wfull) begin
        mem[wptr_bin[FIFO_PTR_W-1:0]] <= wdata;
        wptr_bin  <= wptr_bin + 1;
        wptr_gray <= bin2gray(wptr_bin + 1);
      end
      if (wen && wfull) woverflow <= 1'b1;
    end
  end

  // Sync rptr_gray into wclk domain
  logic [FIFO_PTR_W:0] rptr_gray_ext;
  always_ff @(posedge wclk or negedge wrst_n) begin
    if (!wrst_n) begin rptr_gray_wclk1<=0; rptr_gray_wclk2<=0; end
    else begin rptr_gray_wclk1<=rptr_gray_ext; rptr_gray_wclk2<=rptr_gray_wclk1; end
  end

  // Full: wptr == gray-encoded {~rptr[MSB:MSB-1], rptr[MSB-2:0]}
  assign wfull = (wptr_gray == {~rptr_gray_wclk2[FIFO_PTR_W:FIFO_PTR_W-1],
                                  rptr_gray_wclk2[FIFO_PTR_W-2:0]});

  // ── Read side ─────────────────────────────────────────────────────────────
  logic [FIFO_PTR_W:0] rptr_bin, rptr_gray;
  logic [FIFO_PTR_W:0] wptr_gray_rclk1, wptr_gray_rclk2;  // synchronized

  always_ff @(posedge rclk or negedge rrst_n) begin
    if (!rrst_n) begin rptr_bin<=0; rptr_gray<=0; rdata<='0; runderflow<=0; end
    else begin
      if (ren && !rempty) begin
        rdata     <= mem[rptr_bin[FIFO_PTR_W-1:0]];
        rptr_bin  <= rptr_bin + 1;
        rptr_gray <= bin2gray(rptr_bin + 1);
      end
      if (ren && rempty) runderflow <= 1'b1;
    end
  end

  // Sync wptr_gray into rclk domain
  always_ff @(posedge rclk or negedge rrst_n) begin
    if (!rrst_n) begin wptr_gray_rclk1<=0; wptr_gray_rclk2<=0; end
    else begin wptr_gray_rclk1<=wptr_gray; wptr_gray_rclk2<=wptr_gray_rclk1; end
  end

  // Export rptr_gray for wclk side (no sync needed — source is rclk)
  assign rptr_gray_ext = rptr_gray;

  assign rempty = (rptr_gray == wptr_gray_rclk2);

  // Fill level (approximate, rclk domain)
  logic [FIFO_PTR_W:0] wbin_approx;
  always_comb begin
    wbin_approx     = gray2bin(wptr_gray_rclk2);
    stat.fill       = wbin_approx - rptr_bin;
    stat.empty      = rempty;
    stat.full       = wfull;
    stat.overflow   = woverflow;
    stat.underflow  = runderflow;
  end

endmodule : lpddr4_rx_async_fifo


//==============================================================================
// 5. lpddr4_rx_capture_lane
//    Per-lane capture integration:
//    DDR FFs → 2:4 deser → DQS/2x CDC → async FIFO write
//    Async FIFO read side is controlled by the DFI timing engine.
//==============================================================================
module lpddr4_rx_capture_lane
  import lpddr4_rdp_pkg::*;
(
  // DQS domain
  input  logic               dqs_gated,  // source-synchronous DQS clock
  // 2x core clock domain
  input  logic               clk_2x, clk_dfi, rst_n,
  // DQ delayed (all 8 bits)
  input  logic [N_BITS-1:0]  dq_delayed,
  // Gate open (for deser alignment reset)
  input  logic               gate_open,
  // FIFO read side (clk_dfi, driven by DFI timing engine)
  input  logic               fifo_ren,
  // DFI output data (clk_dfi)
  output logic [FIFO_DATA_W-1:0] lane_rdata,
  output logic               lane_rempty,
  output fifo_stat_t         lane_stat,
  // Debug visibility
  output logic [N_BITS-1:0]  dbg_dq_rise,
  output logic [N_BITS-1:0]  dbg_dq_fall,
  output logic               dbg_deser_valid
);

  // ── DDR capture FFs ────────────────────────────────────────────────────────
  logic [N_BITS-1:0] dq_rise, dq_fall;
  lpddr4_ddr_capture u_cap (
    .dqs_gated(dqs_gated), .rst_n(rst_n),
    .dq_in(dq_delayed), .dq_rise(dq_rise), .dq_fall(dq_fall)
  );
  assign dbg_dq_rise = dq_rise;
  assign dbg_dq_fall = dq_fall;

  // ── 2:4 deserializer ────────────────────────────────────────────────────────
  logic [N_BITS-1:0] p0d, p1d, p2d, p3d;
  logic deser_valid;
  lpddr4_deser_2to4 u_deser (
    .dqs_gated(dqs_gated), .rst_n(rst_n),
    .dq_rise(dq_rise), .dq_fall(dq_fall), .gate_open(gate_open),
    .p0(p0d), .p1(p1d), .p2(p2d), .p3(p3d),
    .deser_valid(deser_valid)
  );
  assign dbg_deser_valid = deser_valid;

  // ── CDC DQS → clk_2x ────────────────────────────────────────────────────────
  logic [N_BITS-1:0] p0_2x, p1_2x, p2_2x, p3_2x;
  logic valid_2x;
  lpddr4_cdc_dqs_2x u_cdc (
    .dqs_gated(dqs_gated),
    .p0_dqs(p0d), .p1_dqs(p1d), .p2_dqs(p2d), .p3_dqs(p3d),
    .deser_valid(deser_valid),
    .clk_2x(clk_2x), .rst_n(rst_n),
    .p0_2x(p0_2x), .p1_2x(p1_2x), .p2_2x(p2_2x), .p3_2x(p3_2x),
    .valid_2x(valid_2x)
  );

  // ── Async FIFO: clk_2x → clk_dfi ───────────────────────────────────────────
  logic [FIFO_DATA_W-1:0] wdata;
  logic wfull;
  assign wdata = {p3_2x, p2_2x, p1_2x, p0_2x};  // P0 at LSB

  lpddr4_rx_async_fifo u_fifo (
    .wclk(clk_2x),  .wrst_n(rst_n),
    .wdata(wdata),  .wen(valid_2x),
    .wfull(wfull),  .woverflow(lane_stat.overflow),
    .rclk(clk_dfi), .rrst_n(rst_n),
    .rdata(lane_rdata), .ren(fifo_ren),
    .rempty(lane_rempty), .runderflow(lane_stat.underflow),
    .stat(lane_stat)
  );

endmodule : lpddr4_rx_capture_lane
