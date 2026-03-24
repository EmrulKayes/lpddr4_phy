//==============================================================================
// File        : lpddr4_phy_apb_fabric.sv
// Block       : LPDDR4 PHY — APB Interconnect Fabric
//
// Single APB3 master port decoded by PADDR[15:12] and routed to four
// downstream zero-wait-state slaves.
//
// Address map:
//   PADDR[15:12] = 4'h0  → S0: PHY Init   (lpddr4_phy_init_top) 4 KB
//   PADDR[15:12] = 4'h1  → S1: Read Chan  (lpddr4_rdp_top)       4 KB
//   PADDR[15:12] = 4'h2  → S2: Write Chan (lpddr4_wdp_top)       4 KB
//   PADDR[15:12] = 4'h3  → S3: PHY Top global registers          4 KB
//   Any other            → PSLVERR=1, PRDATA=0xDEAD_BEEF
//
// Each downstream slave receives an 12-bit PADDR (lower 12 bits).
// All fan-out is combinatorial; PREADY=1 on the upstream port is derived
// from the selected downstream PREADY.  PSLVERR is likewise pass-through
// plus an OR of the unmapped-address case.
//
// Timing: zero pipeline latency, no registered paths — pure combinatorial.
//==============================================================================
module lpddr4_phy_apb_fabric
  import lpddr4_phy_pkg::*;
(
  input  logic         PCLK,
  input  logic         PRESETn,

  // ── Upstream (single APB3 master from SoC / MC) ───────────────────────────
  input  logic [19:0]  PADDR,
  input  logic         PSEL,
  input  logic         PENABLE,
  input  logic         PWRITE,
  input  logic [31:0]  PWDATA,
  output logic [31:0]  PRDATA,
  output logic         PREADY,
  output logic         PSLVERR,

  // ── S0: PHY Init ──────────────────────────────────────────────────────────
  output logic [11:0]  S0_PADDR,
  output logic         S0_PSEL,
  output logic         S0_PENABLE,
  output logic         S0_PWRITE,
  output logic [31:0]  S0_PWDATA,
  input  logic [31:0]  S0_PRDATA,
  input  logic         S0_PREADY,
  input  logic         S0_PSLVERR,

  // ── S1: Read Channel (RDP) ────────────────────────────────────────────────
  output logic [11:0]  S1_PADDR,
  output logic         S1_PSEL,
  output logic         S1_PENABLE,
  output logic         S1_PWRITE,
  output logic [31:0]  S1_PWDATA,
  input  logic [31:0]  S1_PRDATA,
  input  logic         S1_PREADY,
  input  logic         S1_PSLVERR,

  // ── S2: Write Channel (WDP) ───────────────────────────────────────────────
  output logic [11:0]  S2_PADDR,
  output logic         S2_PSEL,
  output logic         S2_PENABLE,
  output logic         S2_PWRITE,
  output logic [31:0]  S2_PWDATA,
  input  logic [31:0]  S2_PRDATA,
  input  logic         S2_PREADY,
  input  logic         S2_PSLVERR,

  // ── S3: PHY Top global regs ───────────────────────────────────────────────
  output logic [11:0]  S3_PADDR,
  output logic         S3_PSEL,
  output logic         S3_PENABLE,
  output logic         S3_PWRITE,
  output logic [31:0]  S3_PWDATA,
  input  logic [31:0]  S3_PRDATA,
  input  logic         S3_PREADY,
  input  logic         S3_PSLVERR
);

  // ── Region decode ─────────────────────────────────────────────────────────
  logic [1:0] region;
  logic       unmapped;

  always_comb begin
    unmapped = 1'b0;
    case (PADDR[15:12])
      APB_RGN_INIT: region = 2'd0;
      APB_RGN_RDP:  region = 2'd1;
      APB_RGN_WDP:  region = 2'd2;
      APB_RGN_TOP:  region = 2'd3;
      default: begin region = 2'd0; unmapped = 1'b1; end
    endcase
  end

  // ── Lower-12-bit address broadcast ────────────────────────────────────────
  logic [11:0] da;
  assign da = PADDR[11:0];

  assign S0_PADDR = da; assign S1_PADDR = da;
  assign S2_PADDR = da; assign S3_PADDR = da;

  // ── Write-data / PWRITE broadcast ─────────────────────────────────────────
  assign S0_PWDATA = PWDATA; assign S1_PWDATA = PWDATA;
  assign S2_PWDATA = PWDATA; assign S3_PWDATA = PWDATA;
  assign S0_PWRITE = PWRITE; assign S1_PWRITE = PWRITE;
  assign S2_PWRITE = PWRITE; assign S3_PWRITE = PWRITE;

  // ── PSEL / PENABLE decode ─────────────────────────────────────────────────
  assign S0_PSEL    = PSEL    & (region == 2'd0) & ~unmapped;
  assign S1_PSEL    = PSEL    & (region == 2'd1) & ~unmapped;
  assign S2_PSEL    = PSEL    & (region == 2'd2) & ~unmapped;
  assign S3_PSEL    = PSEL    & (region == 2'd3) & ~unmapped;

  assign S0_PENABLE = PENABLE & (region == 2'd0) & ~unmapped;
  assign S1_PENABLE = PENABLE & (region == 2'd1) & ~unmapped;
  assign S2_PENABLE = PENABLE & (region == 2'd2) & ~unmapped;
  assign S3_PENABLE = PENABLE & (region == 2'd3) & ~unmapped;

  // ── Return mux ────────────────────────────────────────────────────────────
  always_comb begin
    PREADY  = 1'b1;
    PSLVERR = unmapped;
    PRDATA  = unmapped ? 32'hDEAD_BEEF : 32'h0;

    if (!unmapped) begin
      case (region)
        2'd0: begin
          PRDATA  = S0_PRDATA;
          PREADY  = S0_PREADY;
          PSLVERR = S0_PSLVERR;
        end
        2'd1: begin
          PRDATA  = S1_PRDATA;
          PREADY  = S1_PREADY;
          PSLVERR = S1_PSLVERR;
        end
        2'd2: begin
          PRDATA  = S2_PRDATA;
          PREADY  = S2_PREADY;
          PSLVERR = S2_PSLVERR;
        end
        2'd3: begin
          PRDATA  = S3_PRDATA;
          PREADY  = S3_PREADY;
          PSLVERR = S3_PSLVERR;
        end
        default: begin
          PRDATA  = 32'hDEAD_BEEF;
          PSLVERR = 1'b1;
        end
      endcase
    end
  end

endmodule : lpddr4_phy_apb_fabric
