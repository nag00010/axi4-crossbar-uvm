// axi_sub_sva.sv
// Assertions that need to know WHICH subordinate port they watch. One instance per subordinate
// port, created in top.sv inside the g_sub_sva generate loop (connected to sub_if[j]).
//   A4/A5 a_aw_route / a_ar_route : this subordinate port only ever receives addresses inside its
//         own 64 KB region (addr[31:16] == REGION_HI): sub 0 -> 16'h0000, sub 1 -> 16'h0002.
//         Together for both ports this also proves that unmapped requests are never forwarded.
//   A6    a_aw_region / a_ar_region : the region output is always 0 (one region per subordinate)
//   A9    a_wr_issue_limit / a_rd_issue_limit : never more than M_ISSUE (4) writes / reads in
//         flight to this subordinate. Writes: +1 per AW handshake, -1 per B handshake.
//         Reads: +1 per AR handshake, -1 per LAST R beat.
// Failures are reported with `uvm_error, so the UVM test result shows FAILED.
// (A module is fine here: it is instantiated in the top module, not inside an interface.)

module axi_sub_sva #(
    parameter int        PORT      = 0,
    parameter bit [15:0] REGION_HI = 16'h0000,
    parameter int        M_ISSUE   = 4
) (
    input logic        clk,
    input logic        rst,
    input logic [31:0] awaddr,
    input logic [3:0]  awregion,
    input logic        awvalid, awready,
    input logic        bvalid,  bready,
    input logic [31:0] araddr,
    input logic [3:0]  arregion,
    input logic        arvalid, arready,
    input logic        rvalid,  rready, rlast
);
    import uvm_pkg::*;
    `include "uvm_macros.svh"

    // ---------------- A4 / A5: routing ----------------
    a_aw_route: assert property (@(posedge clk) disable iff (rst) awvalid |-> awaddr[31:16] == REGION_HI)
    else `uvm_error("SVA", $sformatf("sub%0d: AW address %08h is outside this subordinate's region", PORT, awaddr))
    a_ar_route: assert property (@(posedge clk) disable iff (rst) arvalid |-> araddr[31:16] == REGION_HI)
    else `uvm_error("SVA", $sformatf("sub%0d: AR address %08h is outside this subordinate's region", PORT, araddr))

    // ---------------- A6: region output ----------------
    a_aw_region: assert property (@(posedge clk) disable iff (rst) awvalid |-> awregion == 4'h0)
    else `uvm_error("SVA", $sformatf("sub%0d: AWREGION = %0d, expected 0", PORT, awregion))
    a_ar_region: assert property (@(posedge clk) disable iff (rst) arvalid |-> arregion == 4'h0)
    else `uvm_error("SVA", $sformatf("sub%0d: ARREGION = %0d, expected 0", PORT, arregion))

    // ---------------- A9: issue limit ----------------
    int n_wr, n_rd;     // transactions in flight to this subordinate
    always @(posedge clk) begin
        if (rst) begin
            n_wr <= 0; n_rd <= 0;
        end else begin
            n_wr <= n_wr + (awvalid && awready) - (bvalid && bready);
            n_rd <= n_rd + (arvalid && arready) - (rvalid && rready && rlast);
        end
    end
    a_wr_issue_limit: assert property (@(posedge clk) disable iff (rst) n_wr <= M_ISSUE)
    else `uvm_error("SVA", $sformatf("sub%0d: %0d writes in flight, M_ISSUE = %0d", PORT, n_wr, M_ISSUE))
    a_rd_issue_limit: assert property (@(posedge clk) disable iff (rst) n_rd <= M_ISSUE)
    else `uvm_error("SVA", $sformatf("sub%0d: %0d reads in flight, M_ISSUE = %0d", PORT, n_rd, M_ISSUE))

endmodule : axi_sub_sva
