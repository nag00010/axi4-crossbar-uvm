// axi_tb_pkg.sv
// The testbench package: every class of the testbench is `include-d here, in DEPENDENCY ORDER
// (a class must come after everything it uses). Files are found through
// +incdir+tb on the compile line (see run.csh).
package axi_tb_pkg;
    import uvm_pkg::*;
    `include "uvm_macros.svh"

    // ---- transaction ----
    `include "seq/axi_seq_item.sv"

    // ---- agent ----
    `include "agent/axi_agent_cfg.sv"
    `include "agent/axi_mgr_driver.sv"
    `include "agent/axi_sub_driver.sv"
    `include "agent/axi_monitor.sv"
    `include "agent/axi_agent.sv"

    // ---- environment ----
    `include "env/axi_scoreboard.sv"     // before axi_env: the env declares an axi_scoreboard
    `include "env/axi_coverage.sv"       // functional coverage (covergroups), also used by axi_env
    `include "env/axi_env.sv"

    // ---- sequences ----
    `include "seq/axi_smoke_seq.sv"
    `include "seq/axi_rand_seq.sv"
    `include "seq/axi_single_seq.sv"

    // ---- tests ----
    `include "test/axi_base_test.sv"
    `include "test/axi_smoke_test.sv"
    `include "test/axi_routing_test.sv"
    `include "test/axi_decerr_test.sv"
    `include "test/axi_boundary_test.sv"
    `include "test/axi_cov_test.sv"
    `include "test/axi_unmapped_test.sv"
    `include "test/axi_concurrency_test.sv"
endpackage : axi_tb_pkg
