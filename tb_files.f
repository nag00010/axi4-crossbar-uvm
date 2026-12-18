// tb_files.f - testbench files for run.csh, in COMPILE ORDER.
// Rule: a file must come after everything it uses.
//   1. interfaces          (tb/if/...)       - used by the classes through virtual interfaces
//   2. the testbench package (tb/axi_tb_pkg.sv) - includes all classes in dependency order
//   3. assertion modules  (tb/sva/...)      - bound into the interfaces from top.sv
//   4. the top module      (tb/top.sv)       - instantiates the DUT, the interfaces, starts UVM
tb/if/axi_if.sv
tb/axi_tb_pkg.sv
tb/sva/axi_sva.sv
tb/sva/axi_sub_sva.sv
tb/top.sv
