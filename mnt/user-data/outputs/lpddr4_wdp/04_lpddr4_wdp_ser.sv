//==============================================================================
// File        : lpddr4_wdp_ser.sv
// Block       : LPDDR4 PHY Write Datapath — Serializer & DQS Generator
//
// Modules:
//  1. lpddr4_wdp_async_fifo   Write data elasticity buffer (clk_dfi→clk_2x)
//  2. lpddr4_dqs_gen          DQS preamble/burst/postamble FSM (clk_2x)
//  3. lpddr4_wdp_ser          4:1 DDR serializer: 4 DFI phases → DDR DQ (clk_2x)
//  4. lpddr4_wdp_ser_lane     Per-lane serializer integration
//
// ── Serializer detail ────────────────────────────────────────────────────────
//
//  DFI word (32 bits/lane):
//    [P3:P2:P1:P0] where each Pi = 8 DQ bits
//
//  clk_2x timeline (one DFI word = 2 clk_2x cycles):
//    clk_2x cycle 0:
//      posedge → drive DQ = P0 (DRAM captures on DQS rising edge)
//      negedge → drive DQ = P1 (DRAM captures on DQS falling edge)
//    clk_2x cycle 1:
//      posedge → drive DQ = P2
//      negedge → drive DQ = P3
//
//  BL=16: 4 DFI words → 8 clk_2x cycles → 16 DQS edges ✓
//
// ── DQS generator detail ────────────────────────────────────────────────────
//
//  The PHY generates DQS — it is a source-synchronous clock to the DRAM.
//  DQS is differential; the PHY drives both DQS+ and DQS-.
//
//  States:
//    TX_IDLE      : DQS+=0 DQS-=1 (held LOW), DQ Hi-Z
//    TX_PREAMBLE  : DQS+=0 DQS-=1 (LOW for tWPRE=2tCK=4 half-cycles)
//                   DQ pre-driven (first data phase held)
//    TX_BURST     : DQS+ = ~DQS- = clk_2x  (8 full cycles = BL/2)
//                   DQ driven from serializer
//    TX_POSTAMBLE : DQS+=0 DQS-=1 (LOW for tWPST=1tCK=2 half-cycles)
//    TX_TRISTATE  : DQS=Hi-Z, DQ=Hi-Z, 1 cycle hold then back to IDLE
//
// ── Async FIFO ───────────────────────────────────────────────────────────────
//  Write side: clk_dfi — data written by DFI timing engine (lpddr4_wdp_dfi)
//  Read side : clk_2x  — data read by serializer at 2× speed
//  Depth     : 8 entries (covers full BL=16 burst + margin)
//  Width     : N_BITS × N_PHASES = 32 bits per lane per DFI cycle
//
//  The serializer reads 1 FIFO entry every 2 clk_2x cycles.
//  4 DFI words per burst → serializer reads 4 entries over 8 clk_2x cycles.
//==============================================================================
`include "01_lpddr4_wdp_pkg.sv"

//==============================================================================
// 1. lpddr4_wdp_async_fifo
//    Async FIFO: clk_dfi (write) → clk_2x (read), gray-code pointers.
//    Width: N_BITS × N_PHASES (32 bits) per lane — one instance per lane.
//    Also carries the DM mask alongside the data.
//==============================================================================
module lpddr4_wdp_async_fifo
  import lpddr4_wdp_pkg::*;
#(
  parameter int DWIDTH = N_BITS * N_PHASES,   // 32 data bits
  parameter int MWIDTH = N_PHASES,            // 4 mask bits
  parameter int DEPTH  = 8,
  parameter int PTR_W  = 3                    // log2(DEPTH)
)(
  // Write side (clk_dfi)
  input  logic             wclk, wrst_n,
  input  logic [DWIDTH-1:0] wdata,
  input  logic [MWIDTH-1:0] wmask,
  input  logic             wen,
  output logic             wfull,
  output logic             woverflow,

  // Read side (clk_2x)
  input  logic             rclk, rrst_n,
  output logic [DWIDTH-1:0] rdata,
  output logic [MWIDTH-1:0] rmask,
  input  logic             ren,
  output logic             rempty,
  output logic             runderflow,

  // Fill level (rclk domain, approximate)
  output logic [PTR_W:0]   fill_level
);
  // Gray-code helpers (local)
  function automatic logic [PTR_W:0] b2g(input logic [PTR_W:0] b);
    return b ^ (b >> 1);
  endfunction
  function automatic logic [PTR_W:0] g2b(input logic [PTR_W:0] g);
    logic [PTR_W:0] b;
    b[PTR_W] = g[PTR_W];
    for (int i = PTR_W-1; i >= 0; i--) b[i] = b[i+1] ^ g[i];
    return b;
  endfunction

  // Memory
  logic [DWIDTH-1:0] mem_d [0:DEPTH-1];
  logic [MWIDTH-1:0] mem_m [0:DEPTH-1];

  // Write side
  logic [PTR_W:0] wptr_bin, wptr_gray;
  logic [PTR_W:0] rptr_gray_w1, rptr_gray_w2; // rptr synchronized to wclk

  always_ff @(posedge wclk or negedge wrst_n) begin
    if (!wrst_n) begin
      wptr_bin<=0; wptr_gray<=0; woverflow<=0;
    end else begin
      if (wen && !wfull) begin
        mem_d[wptr_bin[PTR_W-1:0]] <= wdata;
        mem_m[wptr_bin[PTR_W-1:0]] <= wmask;
        wptr_bin  <= wptr_bin + 1;
        wptr_gray <= b2g(wptr_bin + 1);
      end
      if (wen && wfull) woverflow <= 1'b1;
    end
  end

  // Sync rptr_gray into wclk
  logic [PTR_W:0] rptr_gray_src; // driven from read side
  always_ff @(posedge wclk or negedge wrst_n) begin
    if (!wrst_n) begin rptr_gray_w1<=0; rptr_gray_w2<=0; end
    else begin rptr_gray_w1<=rptr_gray_src; rptr_gray_w2<=rptr_gray_w1; end
  end
  assign wfull = (wptr_gray == {~rptr_gray_w2[PTR_W:PTR_W-1],
                                  rptr_gray_w2[PTR_W-2:0]});

  // Read side
  logic [PTR_W:0] rptr_bin, rptr_gray;
  logic [PTR_W:0] wptr_gray_r1, wptr_gray_r2; // wptr synchronized to rclk

  always_ff @(posedge rclk or negedge rrst_n) begin
    if (!rrst_n) begin
      rptr_bin<=0; rptr_gray<=0; rdata<='0; rmask<='0; runderflow<=0;
    end else begin
      if (ren && !rempty) begin
        rdata    <= mem_d[rptr_bin[PTR_W-1:0]];
        rmask    <= mem_m[rptr_bin[PTR_W-1:0]];
        rptr_bin <= rptr_bin + 1;
        rptr_gray<= b2g(rptr_bin + 1);
      end
      if (ren && rempty) runderflow <= 1'b1;
    end
  end

  // Sync wptr_gray into rclk
  always_ff @(posedge rclk or negedge rrst_n) begin
    if (!rrst_n) begin wptr_gray_r1<=0; wptr_gray_r2<=0; end
    else begin wptr_gray_r1<=wptr_gray; wptr_gray_r2<=wptr_gray_r1; end
  end
  assign rempty     = (rptr_gray == wptr_gray_r2);
  assign rptr_gray_src = rptr_gray;
  assign fill_level = g2b(wptr_gray_r2) - rptr_bin;

endmodule : lpddr4_wdp_async_fifo


//==============================================================================
// 2. lpddr4_dqs_gen
//    DQS generator FSM (clk_2x domain)
//
//    Inputs:
//      tx_req_2x  : 1-cycle pulse from DFI engine (after CDC from clk_dfi)
//                   triggers preamble start
//    Outputs:
//      dqs_oe     : enable DQS output drivers
//      dqs_p_out  : DQS+ value (0 during pre/post, toggling during burst)
//      dqs_n_out  : DQS- value (complement)
//      burst_run  : level — serializer should be consuming FIFO
//      ser_load   : 1-cycle pulse — load next FIFO word (every 2 clk_2x)
//      dq_oe      : enable DQ output drivers (pre+burst+post)
//==============================================================================
module lpddr4_dqs_gen
  import lpddr4_wdp_pkg::*;
(
  input  logic       clk_2x,
  input  logic       rst_n,
  input  logic       tx_req_2x,      // 1-cycle pulse: start burst sequence
  input  logic       jtag_force_en,  // debug: force DQS state
  input  logic       jtag_force_dqs, // debug: forced DQS value

  output logic       dqs_oe,         // output enable for DQS pads
  output logic       dqs_p_out,      // DQS+ to pad driver
  output logic       dqs_n_out,      // DQS- to pad driver
  output logic       dq_oe,          // output enable for DQ pads
  output logic       burst_run,      // serializer active
  output logic       ser_load,       // 1-cy pulse: load next FIFO word
  output tx_state_t  tx_state        // FSM state (for APB read-back)
);

  tx_state_t st;
  logic [3:0] pre_cnt;   // preamble half-cycle counter
  logic [4:0] burst_cnt; // burst half-cycle counter (0..BL-1)
  logic [2:0] post_cnt;  // postamble half-cycle counter
  logic       half_clk;  // divide clk_2x by 2 → half-rate toggle for burst DQS

  // Half-rate toggle: produces the burst DQS from clk_2x
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) half_clk <= 1'b0;
    else if (st == TX_BURST) half_clk <= ~half_clk;
    else half_clk <= 1'b0;
  end

  // ser_load: pulse every 2 clk_2x cycles during burst (at start of each pair)
  logic [0:0] ser_half;
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) ser_half <= 1'b0;
    else if (st == TX_BURST) ser_half <= ~ser_half;
    else ser_half <= 1'b0;
  end
  assign ser_load = (st == TX_BURST) && (ser_half == 1'b0);

  // FSM
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      st <= TX_IDLE; pre_cnt<=0; burst_cnt<=0; post_cnt<=0;
      dqs_oe<=0; dqs_p_out<=0; dqs_n_out<=1;
      dq_oe<=0; burst_run<=0;
    end else begin
      // JTAG debug force overrides DQS value (not state)
      if (jtag_force_en) begin
        dqs_p_out <= jtag_force_dqs;
        dqs_n_out <= ~jtag_force_dqs;
      end

      case (st)
        //── IDLE ─────────────────────────────────────────────────────────────
        TX_IDLE: begin
          dqs_oe    <= 1'b0;
          dqs_p_out <= 1'b0;  // differential LOW in idle
          dqs_n_out <= 1'b1;
          dq_oe     <= 1'b0;
          burst_run <= 1'b0;
          if (tx_req_2x) begin
            pre_cnt <= 4'(WPRE_HALF - 1);
            st      <= TX_PREAMBLE;
          end
        end

        //── PREAMBLE — DQS held LOW for tWPRE = 2 tCK = WPRE_HALF half-cycles
        TX_PREAMBLE: begin
          dqs_oe    <= 1'b1;
          dqs_p_out <= jtag_force_en ? jtag_force_dqs : 1'b0; // LOW
          dqs_n_out <= jtag_force_en ? ~jtag_force_dqs : 1'b1;
          dq_oe     <= 1'b1;  // start driving DQ (first data pre-driven)
          burst_run <= 1'b0;
          if (pre_cnt == 0) begin
            burst_cnt <= 5'(BL - 1);  // BL half-cycles to count
            half_clk  <= 1'b0;
            st <= TX_BURST;
          end else pre_cnt <= pre_cnt - 1;
        end

        //── BURST — DQS toggles at full rate; DQ clocked by DQS
        TX_BURST: begin
          dqs_oe    <= 1'b1;
          dqs_p_out <= jtag_force_en ? jtag_force_dqs : half_clk;
          dqs_n_out <= jtag_force_en ? ~jtag_force_dqs : ~half_clk;
          dq_oe     <= 1'b1;
          burst_run <= 1'b1;
          if (burst_cnt == 0) begin
            post_cnt <= 3'(WPOST_HALF - 1);
            st <= TX_POSTAMBLE;
          end else burst_cnt <= burst_cnt - 1;
        end

        //── POSTAMBLE — DQS returns LOW for tWPST = 1 tCK = WPOST_HALF half-cycles
        TX_POSTAMBLE: begin
          dqs_oe    <= 1'b1;
          dqs_p_out <= 1'b0;
          dqs_n_out <= 1'b1;
          dq_oe     <= 1'b1;
          burst_run <= 1'b0;
          if (post_cnt == 0) st <= TX_TRISTATE;
          else post_cnt <= post_cnt - 1;
        end

        //── TRISTATE — release bus; one-cycle hold before idle
        TX_TRISTATE: begin
          dqs_oe <= 1'b0;
          dq_oe  <= 1'b0;
          st <= TX_IDLE;
        end

        default: st <= TX_IDLE;
      endcase
    end
  end

  assign tx_state = st;

endmodule : lpddr4_dqs_gen


//==============================================================================
// 3. lpddr4_wdp_ser
//    4:1 DDR serializer for a single byte lane (8 DQ bits).
//
//  Timing (clk_2x posedge/negedge):
//    cycle 0 posedge: load P0 into output register → DQ = P0
//    cycle 0 negedge: load P1 into output register → DQ = P1
//    cycle 1 posedge: load P2 → DQ = P2
//    cycle 1 negedge: load P3 → DQ = P3
//
//  ser_load (posedge clk_2x): indicates FIFO data is valid; load all 4 phases.
//  The serializer then drives P0 immediately, P1 on negedge, P2 next posedge, P3 next negedge.
//
//  Silicon equivalent: ODDR/IDDRO cell driven by P register bank.
//  RTL model: registered outputs with posedge/negedge always blocks.
//==============================================================================
module lpddr4_wdp_ser
  import lpddr4_wdp_pkg::*;
(
  input  logic                       clk_2x,
  input  logic                       rst_n,

  // FIFO interface
  input  logic [N_BITS*N_PHASES-1:0] fifo_rdata,  // {P3,P2,P1,P0}
  input  logic [N_PHASES-1:0]        fifo_rmask,  // DM per phase
  input  logic                       fifo_rempty,
  output logic                       fifo_ren,    // read FIFO

  // Serializer control
  input  logic  ser_load,    // 1-cy pulse: next FIFO word ready
  input  logic  burst_run,   // level: burst active
  input  logic  dq_oe,       // output enable from DQS gen

  // DBI configuration
  input  logic  dbi_en,

  // Serialized outputs (1 bit per DQ per half-cycle)
  output logic [N_BITS-1:0] dq_out,    // current DQ value → delay line
  output logic              dm_out,    // current DM value → delay line
  output logic              dbi_flag,  // DBI inversion applied this half-cycle
  output logic              oe_out     // output enable to pad drivers
);

  // Registered phase banks
  logic [N_BITS-1:0] p [0:N_PHASES-1];  // p[0]=P0..p[3]=P3
  logic [N_PHASES-1:0] m;               // mask (DM) per phase

  // Phase selector: 0→P0, 1→P1, 2→P2, 3→P3
  // Counts half-cycles during burst
  logic [1:0] phase_sel;

  // Load phases from FIFO word
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      for (int i=0; i<N_PHASES; i++) p[i] <= '0;
      m          <= '0;
      phase_sel  <= 2'd0;
      fifo_ren   <= 1'b0;
    end else begin
      fifo_ren <= 1'b0;
      if (ser_load && !fifo_rempty) begin
        p[0] <= fifo_rdata[0*N_BITS +: N_BITS];
        p[1] <= fifo_rdata[1*N_BITS +: N_BITS];
        p[2] <= fifo_rdata[2*N_BITS +: N_BITS];
        p[3] <= fifo_rdata[3*N_BITS +: N_BITS];
        m    <= fifo_rmask;
        fifo_ren <= 1'b1;
        phase_sel<= 2'd0;
      end
    end
  end

  // Phase counter: increment on every clk_2x cycle during burst
  // (negedge advances phase from P0→P1, P2→P3; posedge from P1→P2)
  // We split into two registers: one posedge, one negedge
  logic [N_BITS-1:0] pos_out, neg_out;
  logic              pos_dm,  neg_dm;
  logic              pos_dbi, neg_dbi;

  // DBI encoding: if >4 bits are HIGH, invert data and set DBI flag
  function automatic logic dbi_check(input logic [N_BITS-1:0] d);
    automatic int cnt = 0;
    for (int b=0; b<N_BITS; b++) if (d[b]) cnt++;
    return (cnt > N_BITS/2) ? 1'b1 : 1'b0;
  endfunction

  function automatic logic [N_BITS-1:0] dbi_apply(
    input logic [N_BITS-1:0] d, input logic inv
  );
    return inv ? ~d : d;
  endfunction

  // Posedge: drive P0 (initially), then P2 on second load cycle
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin pos_out<='0; pos_dm<=0; pos_dbi<=0; end
    else if (burst_run) begin
      // Select even phases (0, 2) — driven on posedge
      automatic logic ph = ser_load ? 1'b0 : 1'b0; // always P0 at load, P2 next
      // Phase assignment: on ser_load → P0; one clk_2x later → P2
      if (ser_load) begin
        logic do_inv;
        do_inv  = dbi_en && dbi_check(p[0]);
        pos_out <= dbi_apply(p[0], do_inv);
        pos_dm  <= m[0] | do_inv;
        pos_dbi <= do_inv;
      end else begin
        logic do_inv;
        do_inv  = dbi_en && dbi_check(p[2]);
        pos_out <= dbi_apply(p[2], do_inv);
        pos_dm  <= m[2] | do_inv;
        pos_dbi <= do_inv;
      end
    end
  end

  // Negedge: drive P1, then P3
  // Track which negedge pair we're on
  logic neg_phase_sel;  // 0=P1, 1=P3
  always_ff @(negedge clk_2x or negedge rst_n) begin
    if (!rst_n) begin
      neg_out<='0; neg_dm<=0; neg_dbi<=0; neg_phase_sel<=0;
    end else if (burst_run) begin
      if (!neg_phase_sel) begin  // P1
        logic do_inv;
        do_inv       = dbi_en && dbi_check(p[1]);
        neg_out      <= dbi_apply(p[1], do_inv);
        neg_dm       <= m[1] | do_inv;
        neg_dbi      <= do_inv;
        neg_phase_sel<= 1'b1;
      end else begin              // P3
        logic do_inv;
        do_inv       = dbi_en && dbi_check(p[3]);
        neg_out      <= dbi_apply(p[3], do_inv);
        neg_dm       <= m[3] | do_inv;
        neg_dbi      <= do_inv;
        neg_phase_sel<= 1'b0;
      end
    end else begin
      neg_phase_sel <= 1'b0;
    end
  end

  // Mux: output toggles between posedge and negedge captures
  // In silicon: ODDR cell selects automatically. In RTL: use clk_2x-domain mux.
  // At any posedge of clk_2x, pos_out is valid.
  // At any negedge of clk_2x, neg_out is valid.
  // The pad sees a continuous stream: pos → neg → pos → neg ...
  // For simulation: we model as registered output alternating each half-cycle
  logic half_sel;  // 0=posedge data, 1=negedge data
  always_ff @(posedge clk_2x or negedge rst_n) begin
    if (!rst_n) half_sel <= 1'b0;
    else if (burst_run) half_sel <= ~half_sel;
    else half_sel <= 1'b0;
  end

  assign dq_out   = half_sel ? neg_out : pos_out;
  assign dm_out   = half_sel ? neg_dm  : pos_dm;
  assign dbi_flag = half_sel ? neg_dbi : pos_dbi;
  assign oe_out   = dq_oe;

endmodule : lpddr4_wdp_ser


//==============================================================================
// 4. lpddr4_wdp_ser_lane
//    Per-lane serializer: FIFO + serializer + DQS gen integration
//==============================================================================
module lpddr4_wdp_ser_lane
  import lpddr4_wdp_pkg::*;
(
  input  logic                       clk_2x,
  input  logic                       clk_dfi,
  input  logic                       rst_n,

  // FIFO write port (clk_dfi)
  input  logic [N_BITS*N_PHASES-1:0] fifo_wdata,
  input  logic [N_PHASES-1:0]        fifo_wmask,
  input  logic                       fifo_wen,

  // DQS generator control
  input  logic                       tx_req_2x,   // 1-cy pulse (clk_2x)
  input  logic                       jtag_force_en,
  input  logic                       jtag_force_dqs,

  // Configuration
  input  logic                       dbi_en,

  // Serialized outputs → delay lines
  output logic [N_BITS-1:0]          dq_ser,
  output logic                       dm_ser,
  output logic                       dbi_flag,
  output logic                       dq_oe,
  output logic                       dqs_p_ser,
  output logic                       dqs_n_ser,
  output logic                       dqs_oe,

  // Status
  output tx_state_t                  tx_state,
  output logic                       fifo_overflow,
  output logic                       fifo_underflow,
  output logic [3:0]                 fifo_fill
);

  // FIFO
  logic [N_BITS*N_PHASES-1:0] fifo_rdata;
  logic [N_PHASES-1:0]        fifo_rmask;
  logic fifo_ren, fifo_rempty, fifo_wfull;
  logic [3:0] fill_l;

  lpddr4_wdp_async_fifo #(
    .DWIDTH(N_BITS*N_PHASES), .MWIDTH(N_PHASES), .DEPTH(8), .PTR_W(3)
  ) u_fifo (
    .wclk(clk_dfi), .wrst_n(rst_n),
    .wdata(fifo_wdata), .wmask(fifo_wmask), .wen(fifo_wen),
    .wfull(fifo_wfull), .woverflow(fifo_overflow),
    .rclk(clk_2x), .rrst_n(rst_n),
    .rdata(fifo_rdata), .rmask(fifo_rmask), .ren(fifo_ren),
    .rempty(fifo_rempty), .runderflow(fifo_underflow),
    .fill_level(fill_l[3:0])
  );
  assign fifo_fill = fill_l;

  // DQS generator
  logic ser_load, burst_run, dq_oe_int;
  lpddr4_dqs_gen u_dqs_gen (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .tx_req_2x(tx_req_2x),
    .jtag_force_en(jtag_force_en), .jtag_force_dqs(jtag_force_dqs),
    .dqs_oe(dqs_oe), .dqs_p_out(dqs_p_ser), .dqs_n_out(dqs_n_ser),
    .dq_oe(dq_oe_int), .burst_run(burst_run), .ser_load(ser_load),
    .tx_state(tx_state)
  );
  assign dq_oe = dq_oe_int;

  // Serializer
  lpddr4_wdp_ser u_ser (
    .clk_2x(clk_2x), .rst_n(rst_n),
    .fifo_rdata(fifo_rdata), .fifo_rmask(fifo_rmask),
    .fifo_rempty(fifo_rempty), .fifo_ren(fifo_ren),
    .ser_load(ser_load), .burst_run(burst_run), .dq_oe(dq_oe_int),
    .dbi_en(dbi_en),
    .dq_out(dq_ser), .dm_out(dm_ser), .dbi_flag(dbi_flag), .oe_out()
  );

endmodule : lpddr4_wdp_ser_lane
