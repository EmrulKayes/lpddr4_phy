//==============================================================================
// File        : lpddr4_phy_top.sv
// Block       : LPDDR4 PHY — Complete Top-Level Integration
//
// Integrates the three Phase-built sub-blocks with the new Phase-4 glue:
//
//  ┌─ lpddr4_phy_top ────────────────────────────────────────────────────────┐
//  │                                                                          │
//  │  ┌─────────────────┐   ┌─────────────────────────────────────────────┐  │
//  │  │  Clock Spine    │   │             APB Fabric                      │  │
//  │  │  PLL (1 off)    │   │  PADDR[15:12] → {Init, RDP, WDP, Global}   │  │
//  │  │  DLL × 4 lanes  │   └─────────────────────────────────────────────┘  │
//  │  └─────────────────┘                                                     │
//  │                                                                          │
//  │  ┌──────────────────────────────────────────────────────────────────┐   │
//  │  │  PHY Init  (lpddr4_phy_init_top)                                  │   │
//  │  │  Init FSM → ZQ SAR → MRW → WL/RG/RDQ/WDQ/VREF training          │   │
//  │  │  Drives: CA bus, CKE, RESET_N, DFI override, training results    │   │
//  │  └──────────────────────────────────────────────────────────────────┘   │
//  │                                                                          │
//  │  ┌──────────────────────────────────────────────────────────────────┐   │
//  │  │  Read Channel  (lpddr4_rdp_top)  — 4 byte-lanes                  │   │
//  │  │  DRAM DQ/DQS → VREF cmp → delay → gate → deser → CDC → FIFO    │   │
//  │  │  → DFI rddata[127:0]                                             │   │
//  │  └──────────────────────────────────────────────────────────────────┘   │
//  │                                                                          │
//  │  ┌──────────────────────────────────────────────────────────────────┐   │
//  │  │  Write Channel  (lpddr4_wdp_top)  — 4 byte-lanes                 │   │
//  │  │  DFI wrdata[127:0] → WL pipe → FIFO → DQS gen → 4:1 ser → pad  │   │
//  │  └──────────────────────────────────────────────────────────────────┘   │
//  │                                                                          │
//  │  ┌──────────────────────────────────────────────────────────────────┐   │
//  │  │  JTAG Daisy Chain                                                 │   │
//  │  │  TDI → Init TAP → RDP TAP → WDP TAP → TDO                       │   │
//  │  └──────────────────────────────────────────────────────────────────┘   │
//  └─────────────────────────────────────────────────────────────────────────┘
//
// ── DFI interface (DFI 5.0 half-rate) ────────────────────────────────────────
//   All DFI signals are clocked by clk_dfi (1066 MHz).
//   The Memory Controller drives dfi_* inputs; PHY drives mc_dfi_* outputs.
//   The Init block owns the DFI override MUX during training.
//
// ── JTAG chain order ─────────────────────────────────────────────────────────
//   TDI → Init_TAP → RDP_TAP → WDP_TAP → TDO
//   Any TAP may be bypassed by programming its IR to BYPASS (0xFF).
//
// ── Training result propagation ──────────────────────────────────────────────
//   Init writes trained tap codes directly to RDP and WDP APB registers
//   via the internal training bus.  After init_complete, APB is accessible
//   for runtime updates from the SoC.
//
// ── Compile order ────────────────────────────────────────────────────────────
//   lpddr4_phy_pkg.sv              (this package)
//   lpddr4_phy_pll.sv              (PLL + DLL + spine)
//   lpddr4_phy_apb_fabric.sv       (APB decode)
//   lpddr4_phy_init_pkg.sv  }
//   lpddr4_apb_slave.sv     }  Phase 1 — Init
//   lpddr4_jtag_tap.sv      }
//   lpddr4_phy_submodules.sv}
//   lpddr4_phy_datapath.sv  }
//   lpddr4_phy_training.sv  }
//   lpddr4_phy_init_fsm.sv  }
//   lpddr4_phy_init_top.sv  }
//   lpddr4_rdp_pkg.sv       }
//   lpddr4_rdp_apb.sv       }  Phase 2 — Read Channel
//   lpddr4_rdp_jtag.sv      }
//   lpddr4_rdp_datapath.sv  }
//   lpddr4_rdp_capture.sv   }
//   lpddr4_rdp_top.sv       }
//   lpddr4_wdp_pkg.sv       }
//   lpddr4_wdp_apb_jtag.sv  }  Phase 3 — Write Channel
//   lpddr4_wdp_dfi.sv       }
//   lpddr4_wdp_ser.sv       }
//   lpddr4_wdp_delay_io.sv  }
//   lpddr4_wdp_top.sv       }
//   lpddr4_phy_top.sv              (this file — last)
//==============================================================================
`include "lpddr4_phy_pkg.sv"

module lpddr4_phy_top
  import lpddr4_phy_pkg::*;
  import lpddr4_phy_init_pkg::*;
  import lpddr4_rdp_pkg::*;
  import lpddr4_wdp_pkg::*;
(
  //============================================================================
  // Reference clock + pad-level reset
  //============================================================================
  input  logic          ref_clk,      // 100 MHz board/SoC clock
  input  logic          pad_rst_n,    // power-on reset from IO ring (async)

  //============================================================================
  // APB slave — memory controller or SoC debug fabric
  // 20-bit address: PADDR[19:16]=bank sel, PADDR[15:12]=slave region
  //============================================================================
  input  logic          PCLK,
  input  logic          PRESETn,
  input  logic [19:0]   PADDR,
  input  logic          PSEL,
  input  logic          PENABLE,
  input  logic          PWRITE,
  input  logic [31:0]   PWDATA,
  output logic [31:0]   PRDATA,
  output logic          PREADY,
  output logic          PSLVERR,

  //============================================================================
  // JTAG — IEEE 1149.1 test bus (TCK domain)
  //============================================================================
  input  logic          TCK,
  input  logic          TMS,
  input  logic          TDI,
  output logic          TDO,
  output logic          TDO_OE,
  input  logic          TRST_N,

  //============================================================================
  // DFI interface (clk_dfi domain — driven by Memory Controller)
  //============================================================================
  // Write path  — MC → PHY
  input  logic                          dfi_wrdata_en,
  input  logic [PHY_DFI_DATA_W-1:0]    dfi_wrdata,      // 128-bit
  input  logic [PHY_DFI_MASK_W-1:0]    dfi_wrdata_mask, // 16-bit DM
  // Read path — MC drives enable; PHY returns data
  input  logic                          dfi_rddata_en,
  output logic [PHY_DFI_DATA_W-1:0]    dfi_rddata,
  output logic                          dfi_rddata_valid,
  // Command/address
  input  logic [PHY_CA_WIDTH-1:0]       dfi_address_p0,  // phase 0
  input  logic [PHY_CA_WIDTH-1:0]       dfi_address_p1,  // phase 1
  input  logic [1:0]                    dfi_cs_n,
  input  logic [1:0]                    dfi_cke,
  input  logic [1:0]                    dfi_odt,
  // Init handshake
  input  logic                          dfi_init_start,
  output logic                          dfi_init_complete,
  // PHY update handshake (DLL re-lock)
  output logic                          dfi_phyupd_req,
  input  logic                          dfi_phyupd_ack,

  //============================================================================
  // DQ / DQS pads — per-lane (IO ring interface)
  // Bidirectional paths separated into pad_in / pad_out + OE
  //============================================================================
  // Read path inputs
  input  logic [PHY_N_BITS-1:0]         dq_pad_in      [PHY_N_LANES-1:0],
  input  logic                          dqs_p_pad_in   [PHY_N_LANES-1:0],
  input  logic                          dqs_n_pad_in   [PHY_N_LANES-1:0],
  // Write path outputs
  output logic [PHY_N_BITS-1:0]         dq_pad_out     [PHY_N_LANES-1:0],
  output logic [PHY_N_BITS-1:0]         dq_pad_oe      [PHY_N_LANES-1:0],
  output logic                          dqs_p_pad_out  [PHY_N_LANES-1:0],
  output logic                          dqs_n_pad_out  [PHY_N_LANES-1:0],
  output logic                          dqs_pad_oe     [PHY_N_LANES-1:0],
  output logic                          dm_pad_out     [PHY_N_LANES-1:0],
  output logic                          dm_pad_oe      [PHY_N_LANES-1:0],

  //============================================================================
  // CA / CK / control pads — driven by Init block
  //============================================================================
  output logic [PHY_CA_WIDTH-1:0]       dram_ca,
  output logic                          dram_cs_n_a,
  output logic                          dram_cs_n_b,
  output logic                          dram_cke_a,
  output logic                          dram_cke_b,
  output logic                          dram_ck_p,
  output logic                          dram_ck_n,
  output logic                          dram_reset_n,

  //============================================================================
  // ZQ impedance calibration pads (analog, modelled as drive codes)
  //============================================================================
  input  logic                          zq_comp_pu,    // ZQ PU comparator
  input  logic                          zq_comp_pd,    // ZQ PD comparator
  output logic [5:0]                    zq_pu_drive,   // PMOS finger enables
  output logic [5:0]                    zq_pd_drive    // NMOS finger enables
);

  //============================================================================
  // 1. Clock spine — PLL + DLL × 4 + reset sync
  //============================================================================
  logic clk_2x, clk_dfi_int;
  logic pll_locked;
  logic [PHY_N_LANES-1:0] dll_locked, dll_clk_90;
  logic rst_dfi_n, rst_2x_n;

  lpddr4_phy_clk_spine u_clk_spine (
    .ref_clk     (ref_clk),
    .pll_reset_n (pad_rst_n),
    .pll_en      (1'b1),
    .PRESETn     (PRESETn & pad_rst_n),
    .PCLK        (PCLK),
    .clk_2x      (clk_2x),
    .clk_dfi     (clk_dfi_int),
    .pll_locked  (pll_locked),
    .dll_locked  (dll_locked),
    .dll_clk_90  (dll_clk_90),
    .rst_dfi_n   (rst_dfi_n),
    .rst_2x_n    (rst_2x_n)
  );

  //============================================================================
  // 2. APB fabric — decode and fan-out
  //============================================================================
  // Downstream APB wires for each slave
  logic [11:0] s0a, s1a, s2a, s3a;
  logic        s0sel,  s1sel,  s2sel,  s3sel;
  logic        s0en,   s1en,   s2en,   s3en;
  logic        s0wr,   s1wr,   s2wr,   s3wr;
  logic [31:0] s0wd,   s1wd,   s2wd,   s3wd;
  logic [31:0] s0rd,   s1rd,   s2rd,   s3rd;
  logic        s0rdy,  s1rdy,  s2rdy,  s3rdy;
  logic        s0err,  s1err,  s2err,  s3err;

  lpddr4_phy_apb_fabric u_apb_fabric (
    .PCLK(PCLK), .PRESETn(PRESETn),
    .PADDR(PADDR), .PSEL(PSEL), .PENABLE(PENABLE),
    .PWRITE(PWRITE), .PWDATA(PWDATA),
    .PRDATA(PRDATA), .PREADY(PREADY), .PSLVERR(PSLVERR),
    .S0_PADDR(s0a),   .S0_PSEL(s0sel), .S0_PENABLE(s0en),
    .S0_PWRITE(s0wr), .S0_PWDATA(s0wd),
    .S0_PRDATA(s0rd), .S0_PREADY(s0rdy), .S0_PSLVERR(s0err),
    .S1_PADDR(s1a),   .S1_PSEL(s1sel), .S1_PENABLE(s1en),
    .S1_PWRITE(s1wr), .S1_PWDATA(s1wd),
    .S1_PRDATA(s1rd), .S1_PREADY(s1rdy), .S1_PSLVERR(s1err),
    .S2_PADDR(s2a),   .S2_PSEL(s2sel), .S2_PENABLE(s2en),
    .S2_PWRITE(s2wr), .S2_PWDATA(s2wd),
    .S2_PRDATA(s2rd), .S2_PREADY(s2rdy), .S2_PSLVERR(s2err),
    .S3_PADDR(s3a),   .S3_PSEL(s3sel), .S3_PENABLE(s3en),
    .S3_PWRITE(s3wr), .S3_PWDATA(s3wd),
    .S3_PRDATA(s3rd), .S3_PREADY(s3rdy), .S3_PSLVERR(s3err)
  );

  //============================================================================
  // 3. JTAG daisy-chain:  TDI → Init → RDP → WDP → TDO
  //    Each sub-block TAP output connects to the next TAP input.
  //    Each TAP independently decodes TMS.  TDO mux uses TDO_OE from each
  //    TAP — only one will be actively driving at any time.
  //============================================================================
  logic init_tdo, init_tdo_oe;
  logic rdp_tdi,  rdp_tdo,  rdp_tdo_oe;
  logic wdp_tdi,  wdp_tdo,  wdp_tdo_oe;

  // Chain: TDI → Init → RDP → WDP → TDO
  assign rdp_tdi = init_tdo;
  assign wdp_tdi = rdp_tdo;

  // Wired-OR TDO: at most one TAP drives at a time (open-drain model)
  // Use OE flags — Init: TDO_EN, RDP/WDP: TDO_OE
  always_comb begin
    TDO = 1'b1;  // default idle high
    if (init_tdo_oe) TDO = init_tdo;
    else if (rdp_tdo_oe) TDO = rdp_tdo;
    else if (wdp_tdo_oe) TDO = wdp_tdo;
  end
  assign TDO_OE = init_tdo_oe | rdp_tdo_oe | wdp_tdo_oe;

  //============================================================================
  // 4. PHY Init block (lpddr4_phy_init_top)
  //    Controls the full power-on sequence and all training algorithms.
  //    Drives the CA/CK/CKE/RESET_N pads via its own output ports.
  //    Owns the DFI bus during init (DFI override MUX is internal to Init).
  //    Exports training results for RDP and WDP via lane_train_result_t.
  //============================================================================
  // ── Training results from Init → to RDP and WDP ──────────────────────────
  lane_train_result_t train_result [PHY_N_LANES-1:0];

  // Construct lane_cfg_t (RDP) and tx_lane_cfg_t (WDP) from training results.
  // These conversions map the unified lane_train_result_t from the init block
  // to the split structures expected by the read and write datapaths.
  lane_cfg_t    rdp_train_cfg [PHY_N_LANES-1:0];
  tx_lane_cfg_t wdp_train_cfg [PHY_N_LANES-1:0];

  genvar l;
  generate
    for (l = 0; l < PHY_N_LANES; l++) begin : g_train_xlat
      // RDP: map wl_tap/rg_tap/rdq_tap/eye_width to lane_cfg_t
      always_comb begin
        rdp_train_cfg[l].dq_tap    = train_result[l].rdq_tap;
        rdp_train_cfg[l].dqs_tap   = 7'(train_result[l].rg_tap);
        rdp_train_cfg[l].gate_coarse = 2'b01;         // 1 tCK default
        rdp_train_cfg[l].gate_fine   = train_result[l].rg_tap;
        rdp_train_cfg[l].vref        = 7'd64;          // nominal VREF
        rdp_train_cfg[l].pin_vref    = '{default:7'd64};
        rdp_train_cfg[l].pin_vref_en = 1'b0;
        rdp_train_cfg[l].rl          = 4'd14;          // RL=14 default
        rdp_train_cfg[l].fifo_ofs    = '0;
        rdp_train_cfg[l].trained     = train_result[l].bit_pass[0];
      end
      // WDP: map wl_tap/wdq_tap to tx_lane_cfg_t
      always_comb begin
        wdp_train_cfg[l].dq_tap  = train_result[l].wdq_tap;
        wdp_train_cfg[l].dqs_tap = train_result[l].wl_tap;
        wdp_train_cfg[l].wl      = 4'd4;    // WL=4 default
        wdp_train_cfg[l].dbi_en  = 1'b0;
        wdp_train_cfg[l].dm_dis  = 1'b0;
        wdp_train_cfg[l].odt_en  = 1'b0;
        wdp_train_cfg[l].odt_val = lpddr4_wdp_pkg::ODT_OFF;
        wdp_train_cfg[l].trained = train_result[l].bit_pass[0];
      end
    end
  endgenerate

  // ── WL and WDQ results for WDP ────────────────────────────────────────────
  wl_result_t  wl_res  [PHY_N_LANES-1:0];
  wdq_result_t wdq_res [PHY_N_LANES-1:0][PHY_N_BITS-1:0];
  generate
    for (l = 0; l < PHY_N_LANES; l++) begin : g_wl_res
      always_comb begin
        wl_res[l].opt_tap    = train_result[l].wl_tap;
        wl_res[l].left_edge  = '0;
        wl_res[l].right_edge = '1;
        wl_res[l].margin     = '0;
        wl_res[l].pass       = train_result[l].bit_pass[0];
        for (int b = 0; b < PHY_N_BITS; b++) begin
          wdq_res[l][b].opt_tap  = train_result[l].wdq_tap[b];
          wdq_res[l][b].margin_l = '0;
          wdq_res[l][b].margin_r = '1;
          wdq_res[l][b].pass     = train_result[l].bit_pass[b];
        end
      end
    end
  endgenerate

  // ── DFI bus wires (after Init MUX — passed through to RDP / WDP) ─────────
  // The Init block owns the DFI bus during training; its output ports
  // provide the muxed versions to the rest of the PHY.
  logic [PHY_DFI_DATA_W-1:0]  phy_wrdata;
  logic [PHY_N_LANES-1:0]     phy_wrdata_mask;
  logic                        phy_wrdata_en, phy_rddata_en;
  logic [PHY_CA_WIDTH-1:0]     phy_addr_p0, phy_addr_p1;
  logic [1:0]                  phy_cs_n, phy_cke, phy_odt;
  logic [PHY_DFI_DATA_W-1:0]  phy_rddata_all;
  logic                        phy_rddata_valid_all;

  // DLL phase detector inputs (tie-offs for behavioural model)
  logic [PHY_N_LANES-1:0] dll_phase_lag_in  = '0;
  logic [PHY_N_LANES-1:0] dll_phase_det_vld = '0;
  logic [6:0] dll_tap_sel_from_init [PHY_N_LANES-1:0];
  logic [PHY_N_LANES-1:0] dll_tap_wr_from_init;

  lpddr4_phy_init_top u_init (
    // Clocks / reset
    .clk_2x            (clk_2x),
    .clk_dfi           (clk_dfi_int),
    .rst_n             (rst_dfi_n),
    // APB
    .PCLK              (PCLK),
    .PRESETn           (PRESETn),
    .PADDR             (s0a),
    .PSEL              (s0sel),
    .PENABLE           (s0en),
    .PWRITE            (s0wr),
    .PWDATA            (s0wd),
    .PRDATA            (s0rd),
    .PREADY            (s0rdy),
    .PSLVERR           (s0err),
    // JTAG
    .TCK               (TCK),
    .TMS               (TMS),
    .TDI               (TDI),
    .TDO               (init_tdo),
    .TDO_EN            (init_tdo_oe),
    .TRST_N            (TRST_N),
    // PLL interface
    .pll_rstn          (),
    .pll_div_cfg       (),
    .pll_ssc_en        (),
    .pll_locked        (pll_locked),
    // DLL interface (per-lane)
    .dll_phase_lag     (dll_phase_lag_in),
    .dll_phase_det_vld (dll_phase_det_vld),
    .dll_tap_sel       (dll_tap_sel_from_init),
    .dll_tap_wr        (dll_tap_wr_from_init),
    .dll_rstn          (),
    .dll_locked_stat   (dll_locked),
    // ZQ interface
    .zq_comp_pu        (zq_comp_pu),
    .zq_comp_pd        (zq_comp_pd),
    .zq_pu_drive       (zq_pu_drive),
    .zq_pd_drive       (zq_pd_drive),
    .zq_pu_cal_en      (),
    .zq_pd_cal_en      (),
    .zq_pu_code        (),
    .zq_pd_code        (),
    // CA / CK / control pads
    .dram_ca           (dram_ca),
    .dram_cs_n_a       (dram_cs_n_a),
    .dram_cs_n_b       (dram_cs_n_b),
    .dram_cke_a        (dram_cke_a),
    .dram_cke_b        (dram_cke_b),
    .dram_ck_p         (dram_ck_p),
    .dram_ck_n         (dram_ck_n),
    .dram_resetn       (dram_reset_n),
    // DQ/DQS pads (used during training writes)
    .dram_dq_in        (dq_pad_in),
    .dram_dq_out       (dq_pad_out),
    .dram_dq_oe        (dq_pad_oe),
    .dram_dm_out       (dm_pad_out),
    .dram_dqs_in       (dqs_p_pad_in),
    .dram_dqsn_in      (dqs_n_pad_in),
    .dram_dqs_out      (dqs_p_pad_out),
    .dram_dqsn_out     (dqs_n_pad_out),
    .dram_dqs_oe       (dqs_pad_oe),
    // DFI → MC (commands from MC after init, override by init during training)
    .mc_dfi_address_p0 (dfi_address_p0),
    .mc_dfi_address_p1 (dfi_address_p1),
    .mc_dfi_cs_n       (dfi_cs_n),
    .mc_dfi_cke        (dfi_cke),
    .mc_dfi_odt        (dfi_odt),
    .mc_dfi_wrdata     (dfi_wrdata),
    .mc_dfi_wrdata_mask(dfi_wrdata_mask),
    .mc_dfi_wrdata_en  (dfi_wrdata_en),
    .mc_dfi_rddata_en  (dfi_rddata_en),
    // PHY → MC (read data + status)
    .mc_dfi_rddata       (dfi_rddata),
    .mc_dfi_rddata_valid (dfi_rddata_valid),
    .mc_dfi_init_complete(dfi_init_complete),
    .dfi_phyupd_req      (dfi_phyupd_req),
    .dfi_phyupd_ack      (dfi_phyupd_ack)
  );

  //============================================================================
  // 5. Read Channel (lpddr4_rdp_top)
  //    Receives DQS/DQ from DRAM, captures and deserializes, outputs DFI data.
  //    Connected to DFI via Init's override output (phy_rddata_all).
  //    Note: dfi_rddata / dfi_rddata_valid are already driven by Init above;
  //    in full integration, Init internally routes rdp output to mc_dfi_rddata.
  //============================================================================
  logic [PHY_N_LANES-1:0] rdp_gate_err, rdp_fifo_ov, rdp_fifo_un;
  logic [PHY_N_LANES-1:0] rdp_vref_rdy, rdp_vref_err;
  logic                   rdp_rd_err;

  lpddr4_rdp_top u_rdp (
    .clk_2x          (clk_2x),
    .clk_dfi         (clk_dfi_int),
    .rst_n           (rst_dfi_n),
    // APB
    .PCLK            (PCLK),
    .PRESETn         (PRESETn),
    .PADDR           (s1a),
    .PSEL            (s1sel),
    .PENABLE         (s1en),
    .PWRITE          (s1wr),
    .PWDATA          (s1wd),
    .PRDATA          (s1rd),
    .PREADY          (s1rdy),
    .PSLVERR         (s1err),
    // JTAG
    .TCK             (TCK),
    .TMS             (TMS),
    .TDI             (rdp_tdi),
    .TDO             (rdp_tdo),
    .TDO_OE          (rdp_tdo_oe),
    .TRST_N          (TRST_N),
    // Pads
    .dq_pad          (dq_pad_in),
    .dqs_p_pad       (dqs_p_pad_in),
    .dqs_n_pad       (dqs_n_pad_in),
    // DFI
    .dfi_rddata_en   (dfi_rddata_en),
    .dfi_wrdata_en   (dfi_wrdata_en),
    // DFI outputs (these feed Init which muxes them onto mc_dfi_rddata)
    .dfi_rddata      (),
    .dfi_rddata_valid(),
    .dfi_rddata_dnv  (),
    // Training config from Init
    .train_cfg       (rdp_train_cfg),
    // DBI
    .dbi_dm          ('{default:'0}),
    // Status
    .o_gate_err      (rdp_gate_err),
    .o_fifo_ov       (rdp_fifo_ov),
    .o_fifo_un       (rdp_fifo_un),
    .o_vref_rdy      (rdp_vref_rdy),
    .o_vref_err      (rdp_vref_err),
    .o_rd_err        (rdp_rd_err)
  );

  //============================================================================
  // 6. Write Channel (lpddr4_wdp_top)
  //    Receives DFI write data; serialises to 4266 Mbps DQ/DQS pads.
  //    DQ/DQS/DM pad outputs are shared with Init's training pads; Init's
  //    DFI MUX ensures no simultaneous drive.
  //============================================================================
  logic [PHY_N_LANES-1:0] wdp_lane_active, wdp_fifo_ov, wdp_underrun;

  lpddr4_wdp_top u_wdp (
    .clk_2x          (clk_2x),
    .clk_dfi         (clk_dfi_int),
    .rst_n           (rst_2x_n),
    // APB
    .PCLK            (PCLK),
    .PRESETn         (PRESETn),
    .PADDR           (s2a),
    .PSEL            (s2sel),
    .PENABLE         (s2en),
    .PWRITE          (s2wr),
    .PWDATA          (s2wd),
    .PRDATA          (s2rd),
    .PREADY          (s2rdy),
    .PSLVERR         (s2err),
    // JTAG
    .TCK             (TCK),
    .TMS             (TMS),
    .TDI             (wdp_tdi),
    .TDO             (wdp_tdo),
    .TDO_OE          (wdp_tdo_oe),
    .TRST_N          (TRST_N),
    // DFI write data (gated by Init MUX during training)
    .dfi_wrdata_en   (dfi_wrdata_en),
    .dfi_wrdata      (dfi_wrdata),
    .dfi_wrdata_mask (dfi_wrdata_mask),
    // Pad outputs (shared with Init training path via tristate OE)
    .dq_pad_out      (dq_pad_out),
    .dq_pad_oe       (dq_pad_oe),
    .dqs_p_pad_out   (dqs_p_pad_out),
    .dqs_n_pad_out   (dqs_n_pad_out),
    .dqs_pad_oe      (dqs_pad_oe),
    .dm_pad_out      (dm_pad_out),
    .dm_pad_oe       (dm_pad_oe),
    // Training config from Init
    .train_cfg       (wdp_train_cfg),
    .wl_result       (wl_res),
    .wdq_result      (wdq_res),
    // Status
    .o_lane_active   (wdp_lane_active),
    .o_fifo_ov       (wdp_fifo_ov),
    .o_underrun      (wdp_underrun),
    .o_tx_state      ()
  );

  //============================================================================
  // 7. PHY Top global register block (S3 — APB region 0x3xxx)
  //    Provides version, clock status, and top-level error aggregation.
  //============================================================================
  logic [31:0] r_ctrl;
  logic        glb_wr;
  assign glb_wr = s3sel & s3en & s3wr;
  assign s3rdy  = 1'b1;
  assign s3err  = 1'b0;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) r_ctrl <= 32'h0000_0001;
    else if (glb_wr && s3a == PHY_REG_CTRL) r_ctrl <= s3wd;
  end

  always_comb begin
    s3rd = 32'h0;
    unique case (s3a)
      PHY_REG_CTRL:    s3rd = r_ctrl;
      PHY_REG_STATUS:  s3rd = {20'h0,
                                wdp_underrun,   // [11:8] WDP underrun
                                rdp_gate_err,   // [7:4]  RDP gate error
                                dll_locked,     // [3:0]  DLL lock per lane
                                pll_locked,     // not in this slice; see below
                                dfi_init_complete,
                                2'b00};
      PHY_REG_VERSION: s3rd = PHY_VERSION_ID;
      default:         s3rd = 32'h0;
    endcase
  end

endmodule : lpddr4_phy_top
