// Standalone check (plain Verilog, not part of the UVM testbench) that reproduces the
// decode-error counter bug in axi_crossbar_addr.v.
// Run from axi_xbar_project/:
//   iverilog -g2012 -o sim findings/tb_decerr_deadlock.v $(cat dut_files.f) && vvp sim
// or with VCS + DVE waveform:
//   vcs -full64 -sverilog -timescale=1ns/1ps -debug_access+all -f dut_files.f findings/tb_decerr_deadlock.v -o simv_bug -l bug_compile.log
//   ./simv_bug +dump          (writes vcdplus.vpd)
//   dve -vpd vcdplus.vpd &
// Expected (buggy RTL): after the DECERR write the counter reads 31 and the next writes get no AWREADY.
// With the fixed RTL (rtl_fixed/, dut_files_fixed.f) the DECERR B comes after WLAST and the counter returns to 0.
// LIMITATION: the tiny subordinate model below is only good enough for the decode-error write; it does not
// complete normal writes (also not with the original RTL), so steps 2) and 3) only show that AWREADY is given
// again with the fix. Normal traffic after a decode error is checked properly in the UVM testbench
// (axi_decerr_test and axi_unmapped_test run on rtl_fixed/).

`timescale 1ns/1ps
module tb;
  reg clk=0, rst=1; always #5 clk=~clk;
  initial if ($test$plusargs("dump")) $vcdpluson;   // VCS only: waveform for DVE (remove for iverilog)
  localparam S=2, M=2, IDW=4, MIDW=5;
  // manager-side
  reg  [S*IDW-1:0] awid=0; reg [S*32-1:0] awaddr=0; reg [S*8-1:0] awlen=0; reg [S*3-1:0] awsize={S{3'd2}};
  reg  [S*2-1:0] awburst={S{2'b01}}; reg [S-1:0] awvalid=0; wire [S-1:0] awready;
  reg  [S*32-1:0] wdata=0; reg [S*4-1:0] wstrb={S{4'hF}}; reg [S-1:0] wlast=0, wvalid=0; wire [S-1:0] wready;
  wire [S*IDW-1:0] bid; wire [S*2-1:0] bresp; wire [S-1:0] bvalid; reg [S-1:0] bready={S{1'b1}};
  // subordinate-side
  wire [M*MIDW-1:0] m_awid; wire [M*32-1:0] m_awaddr; wire [M-1:0] m_awvalid, m_wvalid, m_wlast, m_bready;
  reg [M-1:0] m_bvalid=0; reg [M*MIDW-1:0] m_bid=0;
  axi_crossbar #(.S_COUNT(S),.M_COUNT(M),.S_ID_WIDTH(IDW),
     .M_BASE_ADDR({32'h0002_0000,32'h0000_0000}),.M_ADDR_WIDTH({32'd16,32'd16})) dut (
    .clk(clk),.rst(rst),
    .s_axi_awid(awid),.s_axi_awaddr(awaddr),.s_axi_awlen(awlen),.s_axi_awsize(awsize),.s_axi_awburst(awburst),
    .s_axi_awlock({S{1'b0}}),.s_axi_awcache({S{4'd0}}),.s_axi_awprot({S{3'd0}}),.s_axi_awqos({S{4'd0}}),.s_axi_awuser({S{1'b0}}),
    .s_axi_awvalid(awvalid),.s_axi_awready(awready),
    .s_axi_wdata(wdata),.s_axi_wstrb(wstrb),.s_axi_wlast(wlast),.s_axi_wuser({S{1'b0}}),.s_axi_wvalid(wvalid),.s_axi_wready(wready),
    .s_axi_bid(bid),.s_axi_bresp(bresp),.s_axi_buser(),.s_axi_bvalid(bvalid),.s_axi_bready(bready),
    .s_axi_arid({S*IDW{1'b0}}),.s_axi_araddr({S*32{1'b0}}),.s_axi_arlen({S*8{1'b0}}),.s_axi_arsize({S*3{1'b0}}),.s_axi_arburst({S*2{1'b0}}),
    .s_axi_arlock({S{1'b0}}),.s_axi_arcache({S*4{1'b0}}),.s_axi_arprot({S*3{1'b0}}),.s_axi_arqos({S*4{1'b0}}),.s_axi_aruser({S{1'b0}}),
    .s_axi_arvalid({S{1'b0}}),.s_axi_arready(),.s_axi_rid(),.s_axi_rdata(),.s_axi_rresp(),.s_axi_rlast(),.s_axi_ruser(),.s_axi_rvalid(),.s_axi_rready({S{1'b1}}),
    .m_axi_awid(m_awid),.m_axi_awaddr(m_awaddr),.m_axi_awlen(),.m_axi_awsize(),.m_axi_awburst(),.m_axi_awlock(),.m_axi_awcache(),.m_axi_awprot(),
    .m_axi_awqos(),.m_axi_awregion(),.m_axi_awuser(),.m_axi_awvalid(m_awvalid),.m_axi_awready({M{1'b1}}),
    .m_axi_wdata(),.m_axi_wstrb(),.m_axi_wlast(m_wlast),.m_axi_wuser(),.m_axi_wvalid(m_wvalid),.m_axi_wready({M{1'b1}}),
    .m_axi_bid(m_bid),.m_axi_bresp({M*2{1'b0}}),.m_axi_buser({M{1'b0}}),.m_axi_bvalid(m_bvalid),.m_axi_bready(m_bready),
    .m_axi_arid(),.m_axi_araddr(),.m_axi_arlen(),.m_axi_arsize(),.m_axi_arburst(),.m_axi_arlock(),.m_axi_arcache(),.m_axi_arprot(),
    .m_axi_arqos(),.m_axi_arregion(),.m_axi_aruser(),.m_axi_arvalid(),.m_axi_arready({M{1'b1}}),
    .m_axi_rid({M*MIDW{1'b0}}),.m_axi_rdata({M*32{1'b0}}),.m_axi_rresp({M*2{1'b0}}),.m_axi_rlast({M{1'b0}}),.m_axi_ruser({M{1'b0}}),.m_axi_rvalid({M{1'b0}}),.m_axi_rready());
  // simple subordinate: remember AWID, answer B one cycle after WLAST
  genvar g;
  generate for (g=0; g<M; g=g+1) begin: sub
    reg [MIDW-1:0] id_q;
    always @(posedge clk) begin
      if (m_awvalid[g]) id_q <= m_awid[g*MIDW +: MIDW];
      if (m_bvalid[g] && m_bready[g]) m_bvalid[g] <= 0;
      if (m_wvalid[g] && m_wlast[g]) begin m_bvalid[g] <= 1; m_bid[g*MIDW +: MIDW] <= m_awvalid[g] ? m_awid[g*MIDW +: MIDW] : id_q; end
    end
  end endgenerate
  wire [4:0] wr_cnt = dut.axi_crossbar_wr_inst.s_ifaces[0].addr_inst.trans_count_reg;
  task write0(input [31:0] a, input [3:0] id, output ok);
    integer t; begin
      ok = 0;
      @(negedge clk); awaddr[31:0]=a; awid[3:0]=id; awvalid[0]=1; wvalid[0]=1; wlast[0]=1; wdata[31:0]=32'hA5A5_0000|a[15:0];
      fork
        // handshake = VALID and READY both high AT a rising edge: read READY right at the edge (before
        // the DUT's registers update), keep VALID until that edge, then drop it at the next falling edge
        begin: aw t=0; do begin @(posedge clk); t=t+1; end while (awready[0] !== 1'b1 && t <= 60); @(negedge clk); awvalid[0]=0; end
        begin: w  t=0; do begin @(posedge clk); t=t+1; end while (wready[0]  !== 1'b1 && t <= 60); @(negedge clk); wvalid[0]=0; end
      join
      t=0; while (!(bvalid[0]) && t<60) begin @(posedge clk); #1; t=t+1; end
      if (bvalid[0]) begin ok=1; $display("  t=%0t  B received: bid=%0h bresp=%0d   (write counter now %0d)", $time, bid[3:0], bresp[1:0], wr_cnt); end
      else $display("  t=%0t  NO B response / stuck: awvalid=%b awready=%b  write counter=%0d", $time, awvalid[0], awready[0], wr_cnt);
      @(negedge clk); awvalid[0]=0; wvalid[0]=0;
    end
  endtask
  reg ok;
  initial begin
    repeat(4) @(posedge clk); rst=0; repeat(2) @(posedge clk);
    $display("1) write to UNMAPPED address 0x0005_0000 (expect DECERR):"); write0(32'h0005_0000, 4'h3, ok);
    repeat(3) @(posedge clk); $display("   counter after DECERR completes: %0d (S_ACCEPT limit = 16)", wr_cnt);
    $display("2) normal write to subordinate 0 (0x0000_0010):"); write0(32'h0000_0010, 4'h1, ok);
    $display("3) another normal write:"); write0(32'h0000_0020, 4'h2, ok);
    $finish;
  end
endmodule
