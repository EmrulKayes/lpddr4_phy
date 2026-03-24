// LPDDR4 PHY — Full Integration Compile Order
// Use: vlog -f FILELIST.f  (ModelSim/Questa)
//      sv2v or verilator --sv ...  (open-source)

// ── Phase 4: Integration glue (compile first) ─────────────────────────────
lpddr4_phy_pkg.sv
lpddr4_phy_pll.sv
lpddr4_phy_apb_fabric.sv

// ── Phase 1: Init controller ──────────────────────────────────────────────
lpddr4_phy_init_pkg.sv
lpddr4_apb_slave.sv
lpddr4_jtag_tap.sv
lpddr4_phy_submodules.sv
lpddr4_phy_datapath.sv
lpddr4_phy_training.sv
lpddr4_phy_init_fsm.sv
lpddr4_phy_init_top.sv

// ── Phase 2: Read channel ─────────────────────────────────────────────────
01_lpddr4_rdp_pkg.sv
02_lpddr4_rdp_apb.sv
03_lpddr4_rdp_jtag.sv
04_lpddr4_rdp_datapath.sv
05_lpddr4_rdp_capture.sv
06_lpddr4_rdp_top.sv

// ── Phase 3: Write channel ────────────────────────────────────────────────
01_lpddr4_wdp_pkg.sv
02_lpddr4_wdp_apb_jtag.sv
03_lpddr4_wdp_dfi.sv
04_lpddr4_wdp_ser.sv
05_lpddr4_wdp_delay_io.sv
06_lpddr4_wdp_top.sv

// ── Phase 4: Top + Testbench (compile last) ────────────────────────────────
lpddr4_phy_top.sv
lpddr4_phy_tb.sv
