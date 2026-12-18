// axi_sva.sv
// Protocol assertions for ONE AXI port. Bound to every axi_if instance in top.sv:
//     bind axi_if axi_sva u_sva (.*);
// so all four ports are checked (.* connects each port below to the interface signal of the same
// name). On the manager side the CROSSBAR drives AWREADY/WREADY/B/ARREADY/R (DUT checked); on the
// subordinate side the crossbar drives AW/W/AR and BREADY/RREADY, the responder drives the rest.
//
// Assertions:
//   A1  a_*_stable      : once VALID is high it stays high, with the payload unchanged, until READY
//                         (one assertion per channel: AW, W, B, AR, R)          AXI spec A3.2.1
//   A2  a_*_known       : while VALID is high, no payload bit is X or Z            (per channel)
//   A3  a_reset_valid_low: while reset is held, no VALID is driven high
//   A7  a_aw_legal / a_ar_legal : every burst request obeys the AXI burst rules (size <= bus width,
//                         FIXED <= 16 beats, WRAP 2/4/8/16 beats + aligned, INCR inside one 4 KB page)
//   A10 a_b_after_wlast : BVALID only after the LAST write-data beat of that write was accepted
//   A11 a_b_after_aw    : BVALID only after the write ADDRESS was accepted         AXI spec A3.3.1
// (A4, A5, A6, A9 need to know WHICH subordinate port they watch: they are in axi_sub_sva.sv.)
//
// A10/A11 method: count completed AW handshakes, completed bursts (WLAST handshakes) and B
// handshakes. Every B that is being offered must belong to a write that already finished, so
// while BVALID is high there must be MORE finished bursts than B responses already given.
// The counters update with nonblocking assignments and the assertions sample them in the
// Preponed region, so a WLAST accepted in the SAME cycle does not count yet - BVALID in that
// cycle is still too early, exactly as the spec says.
//
// Every failure is reported with `uvm_error, so the UVM test result shows FAILED.
// Why 'interface' and not 'module': the checker is bound INTO axi_if, and SystemVerilog does not
// allow a module instance inside an interface (VCS Error-[IIM]); an interface instance is allowed.

interface axi_sva (
    input logic        clk,
    input logic        rst,
    // write address
    input logic [4:0]  awid,
    input logic [31:0] awaddr,
    input logic [7:0]  awlen,
    input logic [2:0]  awsize,
    input logic [1:0]  awburst,
    input logic        awlock,
    input logic [3:0]  awcache,
    input logic [2:0]  awprot,
    input logic [3:0]  awqos,
    input logic        awvalid, awready,
    // write data
    input logic [31:0] wdata,
    input logic [3:0]  wstrb,
    input logic        wlast,
    input logic        wvalid,  wready,
    // write response
    input logic [4:0]  bid,
    input logic [1:0]  bresp,
    input logic        bvalid,  bready,
    // read address
    input logic [4:0]  arid,
    input logic [31:0] araddr,
    input logic [7:0]  arlen,
    input logic [2:0]  arsize,
    input logic [1:0]  arburst,
    input logic        arlock,
    input logic [3:0]  arcache,
    input logic [2:0]  arprot,
    input logic [3:0]  arqos,
    input logic        arvalid, arready,
    // read data
    input logic [4:0]  rid,
    input logic [31:0] rdata,
    input logic [1:0]  rresp,
    input logic        rlast,
    input logic        rvalid,  rready
);
    import uvm_pkg::*;
    `include "uvm_macros.svh"

    // payload of each channel, as one vector (for $stable and $isunknown)
    wire [61:0] aw_pl = {awid, awaddr, awlen, awsize, awburst, awlock, awcache, awprot, awqos};
    wire [36:0] w_pl  = {wdata, wstrb, wlast};
    wire [6:0]  b_pl  = {bid, bresp};
    wire [61:0] ar_pl = {arid, araddr, arlen, arsize, arburst, arlock, arcache, arprot, arqos};
    wire [39:0] r_pl  = {rid, rdata, rresp, rlast};

    // ---------------- A1: VALID stays high and the payload stays stable until READY ----------------
    a_aw_stable: assert property (@(posedge clk) disable iff (rst)
        awvalid && !awready |=> awvalid && $stable(aw_pl))
    else `uvm_error("SVA", $sformatf("%m: AW changed or dropped before AWREADY"))
    a_w_stable: assert property (@(posedge clk) disable iff (rst)
        wvalid && !wready |=> wvalid && $stable(w_pl))
    else `uvm_error("SVA", $sformatf("%m: W changed or dropped before WREADY"))
    a_b_stable: assert property (@(posedge clk) disable iff (rst)
        bvalid && !bready |=> bvalid && $stable(b_pl))
    else `uvm_error("SVA", $sformatf("%m: B changed or dropped before BREADY"))
    a_ar_stable: assert property (@(posedge clk) disable iff (rst)
        arvalid && !arready |=> arvalid && $stable(ar_pl))
    else `uvm_error("SVA", $sformatf("%m: AR changed or dropped before ARREADY"))
    a_r_stable: assert property (@(posedge clk) disable iff (rst)
        rvalid && !rready |=> rvalid && $stable(r_pl))
    else `uvm_error("SVA", $sformatf("%m: R changed or dropped before RREADY"))

    // ---------------- A2: no X/Z in the payload while VALID ----------------
    a_aw_known: assert property (@(posedge clk) disable iff (rst) awvalid |-> !$isunknown(aw_pl))
    else `uvm_error("SVA", $sformatf("%m: X/Z on AW payload"))
    a_w_known:  assert property (@(posedge clk) disable iff (rst) wvalid  |-> !$isunknown(w_pl))
    else `uvm_error("SVA", $sformatf("%m: X/Z on W payload"))
    a_b_known:  assert property (@(posedge clk) disable iff (rst) bvalid  |-> !$isunknown(b_pl))
    else `uvm_error("SVA", $sformatf("%m: X/Z on B payload"))
    a_ar_known: assert property (@(posedge clk) disable iff (rst) arvalid |-> !$isunknown(ar_pl))
    else `uvm_error("SVA", $sformatf("%m: X/Z on AR payload"))
    a_r_known:  assert property (@(posedge clk) disable iff (rst) rvalid  |-> !$isunknown(r_pl))
    else `uvm_error("SVA", $sformatf("%m: X/Z on R payload"))

    // ---------------- A3: no VALID while reset is held ----------------
    // Not disabled by reset (that is what it checks). From the 2nd reset cycle on, so the DUT's
    // synchronous reset has had one clock edge to clear its registers. '!== 1' so that a signal
    // that is still X during reset counts as "not high".
    a_reset_valid_low: assert property (@(posedge clk)
        rst && $past(rst) |-> (awvalid !== 1'b1) && (wvalid !== 1'b1) && (bvalid !== 1'b1) &&
                              (arvalid !== 1'b1) && (rvalid !== 1'b1))
    else `uvm_error("SVA", $sformatf("%m: a VALID is high during reset"))

    // ---------------- A7: legal burst requests ----------------
    function automatic bit legal_burst(bit [31:0] addr, bit [7:0] len, bit [2:0] size, bit [1:0] burst);
        if (size > 3'd2) return 0;                                   // wider than the 32-bit bus
        case (burst)
            2'd0:    return len <= 8'd15;                            // FIXED: at most 16 beats
            2'd1:    return (32'(addr[11:0]) + ((32'(len) + 1) << size)) <= 32'd4096;  // INCR: 4 KB
            2'd2:    return (len inside {8'd1, 8'd3, 8'd7, 8'd15}) &&                   // WRAP
                            ((addr & ((32'd1 << size) - 1)) == 0);
            default: return 0;                                       // 2'b11 is reserved
        endcase
    endfunction

    a_aw_legal: assert property (@(posedge clk) disable iff (rst)
        awvalid |-> legal_burst(awaddr, awlen, awsize, awburst))
    else `uvm_error("SVA", $sformatf("%m: illegal AW burst addr=%08h len=%0d size=%0d burst=%0d", awaddr, awlen, awsize, awburst))
    a_ar_legal: assert property (@(posedge clk) disable iff (rst)
        arvalid |-> legal_burst(araddr, arlen, arsize, arburst))
    else `uvm_error("SVA", $sformatf("%m: illegal AR burst addr=%08h len=%0d size=%0d burst=%0d", araddr, arlen, arsize, arburst))

    // ---------------- A10 / A11: write response ordering ----------------
    int unsigned n_aw, n_wlast, n_b;    // completed AW handshakes, write bursts, B responses

    always @(posedge clk) begin
        if (rst) begin
            n_aw <= 0; n_wlast <= 0; n_b <= 0;
        end else begin
            if (awvalid && awready)         n_aw    <= n_aw    + 1;
            if (wvalid && wready && wlast)  n_wlast <= n_wlast + 1;
            if (bvalid && bready)           n_b     <= n_b     + 1;
        end
    end

    // A10
    a_b_after_wlast: assert property (@(posedge clk) disable iff (rst)
        bvalid |-> (n_wlast > n_b))
    else `uvm_error("SVA", $sformatf("%m: BVALID before WLAST - only %0d write burst(s) finished, %0d B response(s) already given",
                                     n_wlast, n_b))

    // A11
    a_b_after_aw: assert property (@(posedge clk) disable iff (rst)
        bvalid |-> (n_aw > n_b))
    else `uvm_error("SVA", $sformatf("%m: BVALID before the write address was accepted (%0d AW, %0d B)", n_aw, n_b))

endinterface : axi_sva
