// tb_reg_type_param.v - top-level M_*_REG_TYPE parameters are not passed to the sub-modules.
// Run from axi_xbar_project/:
//   iverilog -g2012 -o sim_f4 findings/tb_reg_type_param.v $(cat dut_files.f) && vvp sim_f4
//   (or VCS: vcs -full64 -sverilog -f dut_files.f findings/tb_reg_type_param.v -o simv_f4 && ./simv_f4)
// Expected on the original RTL: the top asks for bypass (0) but axi_crossbar_wr still uses 1 (AW) and 2 (W).
`timescale 1ns/1ps
// Check: set the TOP-level M_AW_REG_TYPE / M_W_REG_TYPE to non-default values and print what
// the write-path sub-module actually received.
module tb_reg_type_param;
  localparam S=2, M=2;
  axi_crossbar #(.S_COUNT(S), .M_COUNT(M), .S_ID_WIDTH(4),
                 .M_BASE_ADDR({32'h0002_0000,32'h0000_0000}), .M_ADDR_WIDTH({32'd16,32'd16}),
                 .M_AW_REG_TYPE({M{2'd0}}),   // top default is 2'd1 (simple register): ask for bypass
                 .M_W_REG_TYPE ({M{2'd0}}),   // top default is 2'd2 (skid buffer):     ask for bypass
                 .S_B_REG_TYPE ({S{2'd0}}))   // an S-side parameter, for comparison (top default 2'd1)
    dut (.clk(1'b0), .rst(1'b1));
  initial begin
    #1;
    $display("top  M_AW_REG_TYPE = %b   wr_inst M_AW_REG_TYPE = %b", dut.M_AW_REG_TYPE, dut.axi_crossbar_wr_inst.M_AW_REG_TYPE);
    $display("top  M_W_REG_TYPE  = %b   wr_inst M_W_REG_TYPE  = %b", dut.M_W_REG_TYPE,  dut.axi_crossbar_wr_inst.M_W_REG_TYPE);
    $display("top  S_B_REG_TYPE  = %b   wr_inst S_B_REG_TYPE  = %b", dut.S_B_REG_TYPE,  dut.axi_crossbar_wr_inst.S_B_REG_TYPE);
    $display("slice actually built on m_ifaces[0]: AW_REG_TYPE = %0d, W_REG_TYPE = %0d",
             dut.axi_crossbar_wr_inst.m_ifaces[0].reg_inst.AW_REG_TYPE, dut.axi_crossbar_wr_inst.m_ifaces[0].reg_inst.W_REG_TYPE);
    $finish;
  end
endmodule
