//==============================================================================
// LPDDR4 PHY Initialization Controller
// Complete RTL Implementation in SystemVerilog
//==============================================================================
//
// FILE LIST (compile in order):
//
//   1. lpddr4_phy_init_pkg.sv         Package: types, parameters, structs
//   2. lpddr4_apb_slave.sv            APB slave register block
//   3. lpddr4_jtag_tap.sv             JTAG TAP controller (IEEE 1149.1)
//   4. lpddr4_phy_submodules.sv       Timer, ZQ SAR Cal, DLL SAR Controller
//   5. lpddr4_phy_training.sv         MRW engine, sequencer, eye analyzer,
//                                     sweep controller, training FSM
//   6. lpddr4_phy_datapath.sv         CA path, write path, read path,
//                                     RW turnaround, DFI override MUX
//   7. lpddr4_phy_init_fsm.sv         Main initialization FSM
//   8. lpddr4_phy_init_top.sv         Top-level integration
//
//==============================================================================
//
// ARCHITECTURE OVERVIEW:
//
//   ┌──────────────────────────────────────────────────────────────────────┐
//   │                    lpddr4_phy_init_top                               │
//   │                                                                      │
//   │  ┌─────────────┐  ┌─────────────┐                                   │
//   │  │ lpddr4_apb_ │  │ lpddr4_jtag │  ← Config/debug interfaces        │
//   │  │    slave    │  │    _tap     │                                    │
//   │  └──────┬──────┘  └──────┬──────┘                                   │
//   │         │ cfg_*          │ jtag_*                                    │
//   │         └────────┬───────┘                                           │
//   │                  ▼                                                   │
//   │  ┌───────────────────────────────────────────────────────────────┐   │
//   │  │               lpddr4_phy_init_fsm                             │   │
//   │  │  S_RESET→S_PLL_START→S_PLL_WAIT→S_CLK_DIST→S_DLL_WAIT→      │   │
//   │  │  S_ZQ_CAL→S_DRAM_RESET→S_DRAM_CKE→S_WAIT_INIT3→            │   │
//   │  │  S_MR_PROG→S_TRAINING→S_HANDOFF→S_DONE                      │   │
//   │  └─────────────────────────┬─────────────────────────────────────┘   │
//   │                            │ controls:                               │
//   │   ┌──────────┐  ┌─────────▼──────┐  ┌──────────────────────────┐   │
//   │   │ lpddr4_  │  │  lpddr4_init_  │  │    lpddr4_zq_cal         │   │
//   │   │ dll_ctrl │  │    timer       │  │  (ZQ SAR calibration)     │   │
//   │   │ ×N_LANES │  │  (countdown)   │  │                           │   │
//   │   └──────────┘  └────────────────┘  └──────────────────────────┘   │
//   │                                                                      │
//   │   ┌──────────────────────────────────────────────────────────────┐   │
//   │   │           lpddr4_training_top                                │   │
//   │   │  WL→RG→RDQ→WDQ→VREF training sequence                      │   │
//   │   │   ↓                                                          │   │
//   │   │  lpddr4_sweep_ctrl → lpddr4_eye_analyzer ×N_LANES           │   │
//   │   └───────────────────────────┬──────────────────────────────────┘   │
//   │                               │ delay tap codes                      │
//   │   ┌───────────────────────────▼──────────────────────────────────┐   │
//   │   │     lpddr4_mrw_sequencer + lpddr4_mrw_engine                 │   │
//   │   │     (programs MR1,MR2,MR3,MR11,MR12,MR13,MR14,MR22)        │   │
//   │   └───────────────────────────┬──────────────────────────────────┘   │
//   │                               │ CA bus (during init)                 │
//   │   ┌───────────────────────────▼──────────────────────────────────┐   │
//   │   │           lpddr4_dfi_override_mux                            │   │
//   │   │  Switches DFI ownership: Init Controller ↔ Memory Controller │   │
//   │   └──────────┬────────────────────────────────────────────────────┘   │
//   │              │ phy_*                                                  │
//   │   ┌──────────▼──────┐  ┌─────────────────────────────────────────┐   │
//   │   │ lpddr4_ca_path  │  │  lpddr4_write_path + lpddr4_read_path   │   │
//   │   │ (CA/CK/CKE/CS)  │  │        × N_LANES (4 byte lanes)         │   │
//   │   └──────────────────┘  └─────────────────────────────────────────┘   │
//   │                               ↕ DRAM I/O pins                        │
//   └──────────────────────────────────────────────────────────────────────┘
//
//==============================================================================
//
// INTERFACE SUMMARY:
//
//   APB Interface:
//     PCLK, PRESETn, PADDR[11:0], PSEL, PENABLE, PWRITE
//     PWDATA[31:0], PRDATA[31:0], PREADY, PSLVERR
//
//   JTAG Interface:
//     TCK, TMS, TDI, TDO, TDO_EN, TRST_N
//     Supported instructions: IDCODE, BYPASS, PHY_CTRL, PHY_STAT,
//                             MR_PROG, TRAIN_CTRL, TAP_RDBACK
//
//   PLL Interface:
//     pll_rstn (out), pll_div_cfg[5:0] (out), pll_ssc_en (out)
//     pll_locked (in)
//
//   DLL Interface (per lane × 4):
//     dll_phase_lag[3:0] (in), dll_phase_det_vld[3:0] (in)
//     dll_tap_sel[3:0][6:0] (out), dll_tap_wr[3:0] (out)
//     dll_rstn (out)
//
//   ZQ Interface:
//     zq_comp_pu/pd (in), zq_pu/pd_drive[5:0] (out)
//     zq_pu/pd_cal_en (out), zq_pu/pd_code[5:0] (out)
//
//   DRAM CA Channel:
//     dram_ca[5:0], dram_cs_n_a/b, dram_cke_a/b
//     dram_ck_p/n, dram_resetn
//
//   DRAM Data Channel (× 4 lanes):
//     dram_dq_in/out[7:0], dram_dq_oe[7:0]
//     dram_dqs_in/out, dram_dqsn_in/out, dram_dqs_oe
//     dram_dm_out
//
//   DFI Interface (to MC):
//     mc_dfi_address_p0/p1[5:0], mc_dfi_cs_n[1:0]
//     mc_dfi_cke[1:0], mc_dfi_odt[1:0]
//     mc_dfi_wrdata[127:0], mc_dfi_wrdata_mask[3:0]
//     mc_dfi_wrdata_en, mc_dfi_rddata_en
//     mc_dfi_rddata[127:0], mc_dfi_rddata_valid
//     mc_dfi_init_complete
//     dfi_phyupd_req/ack
//
//==============================================================================
//
// APB REGISTER MAP:
//
//   0x000  INIT_CTRL      [0]:start(SC) [1]:reset [2]:force_mr_prog
//   0x004  INIT_STATUS    [0]:init_done [1]:init_error [11:7]:step_done
//   0x008  INIT_ERR       [3:0]:state [7:4]:error_code
//   0x00C  TIMING_CFG0    [19:0]:t_INIT0 (DFI cycles)
//   0x010  TIMING_CFG1    [19:0]:t_INIT1 (DFI cycles)
//   0x014  TIMING_CFG2    [11:0]:t_INIT3 [17:12]:t_MRW [23:20]:BL/2
//                         [27:24]:RL [31:28]:WL
//   0x018  TIMING_CFG3    [3:0]:rd2wr [7:4]:wr2rd
//   0x020  PLL_CFG        [5:0]:pll_div [6]:ssc_en
//   0x024  PLL_STATUS     [0]:pll_locked
//   0x028  DLL_STATUS     [3:0]:dll_locked per lane
//   0x030  ZQ_CFG         [0]:zq_en
//   0x034  ZQ_STATUS      [5:0]:pu_code [11:6]:pd_code
//   0x040  MR1_VAL        [7:0]:MR1 data
//   0x044  MR2_VAL        [7:0]:MR2 data (RL/WL)
//   0x048  MR3_VAL        [7:0]:MR3 data
//   0x04C  MR11_VAL       [7:0]:MR11 data (ODT)
//   0x050  MR12_VAL       [7:0]:MR12 data (CA VREF)
//   0x054  MR13_VAL       [7:0]:MR13 data
//   0x058  MR14_VAL       [7:0]:MR14 data (DQ VREF)
//   0x05C  MR22_VAL       [7:0]:MR22 data
//   0x060  TRAIN_CTRL     [7:0]:step_en [9:8]:pattern
//   0x064  TRAIN_STATUS   [4:0]:step_done [9:5]:step_pass
//   0x100  L0_WL_TAP      [6:0]:lane0 WL tap (RO)
//   0x104  L0_RG_TAP      [6:0]:lane0 RG tap (RO)
//   0x108  L0_RDQ_TAP0    [23:0]:{tap_b3,tap_b2,tap_b1,tap_b0} (RO)
//   0x10C  L0_RDQ_TAP1    [23:0]:{tap_b7,tap_b6,tap_b5,tap_b4} (RO)
//   0x110  L0_WDQ_TAP0    [23:0]: TX taps bits 0-3 (RO)
//   0x114  L0_WDQ_TAP1    [23:0]: TX taps bits 4-7 (RO)
//   0x118  L0_EYE_WIDTH0  [23:0]: eye width bits 0-3 (RO)
//   0x11C  L0_EYE_WIDTH1  [23:0]: eye width bits 4-7 (RO)
//   (stride 0x20 per lane: L1=0x120, L2=0x140, L3=0x160)
//
//==============================================================================
//
// JTAG INSTRUCTION REGISTER (4-bit):
//
//   0x1  IDCODE      32-bit: 0x1A4D_4003
//   0x2  PHY_CTRL    32-bit write: [0]:init_start [1]:init_reset
//   0x3  PHY_STAT    32-bit read:  {error_code, state, dll_locked,
//                                   pll_locked, init_error, init_done,
//                                   step_done}
//   0x4  MR_PROG     24-bit write: [7:0]:data [15:8]:addr [23:16]:cmd
//   0x5  TRAIN_CTRL  8-bit write:  [4:0]:step_sel [7:5]:reserved
//   0x6  TAP_RDBACK  32-bit read:  {wl_tap, rg_tap, rdq_tap_b0}
//   0xF  BYPASS      1-bit
//
//==============================================================================
//
// INITIALIZATION SEQUENCE TIMING (LPDDR4-4266, DFI clk = 1066MHz):
//
//   Phase              Duration    DFI Cycles
//   ─────────────────  ──────────  ──────────
//   PLL lock           ~5µs        ~5,330
//   DLL lock (×4)      ~1µs        ~1,066
//   ZQ long cal        ~1µs        ~1,066
//   DRAM reset         100µs min   106,600
//   DRAM CKE ramp      200µs min   213,200
//   tINIT3 wait        2µs min     2,132
//   MR programming     ~1µs        ~8 MRW × 11 cycles
//   Write Leveling     ~20µs       ~21,320
//   Read Gate          ~20µs       ~21,320
//   Read DQ Training   ~50µs       ~53,300
//   Write DQ Training  ~50µs       ~53,300
//   VREF Training      ~100µs      ~106,600
//   ─────────────────  ──────────  ──────────
//   TOTAL              ~550µs      ~585,000 cycles
//
//==============================================================================

// Compile with:
//   vlog -sv lpddr4_phy_init_pkg.sv lpddr4_apb_slave.sv lpddr4_jtag_tap.sv \
//            lpddr4_phy_submodules.sv lpddr4_phy_training.sv               \
//            lpddr4_phy_datapath.sv lpddr4_phy_init_fsm.sv                 \
//            lpddr4_phy_init_top.sv
