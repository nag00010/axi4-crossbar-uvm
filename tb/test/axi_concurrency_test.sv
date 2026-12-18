// axi_concurrency_test.sv
// Concurrency test: the crossbar is NONBLOCKING - two managers that use DIFFERENT
// subordinates must not slow each other down.
//
// Method: measure how long a 64-beat (256-byte) INCR write and a 64-beat read take, from start to
// completion as seen by the manager, first ALONE, then with the other manager running at the
// same time:
//   phase A  reference : manager 0 -> sub 0 alone (write, then read)
//   phase B  parallel  : manager 0 -> sub 0  together with  manager 1 -> sub 1
//   phase C  crossing  : manager 0 -> sub 1  together with  manager 1 -> sub 0
//   phase D  contention: manager 0 -> sub 0  together with  manager 1 -> sub 0   (for contrast)
// Pass criterion for B and C: every transfer takes at most TOL_NS longer than the reference.
// Phase D is not a pass/fail check: both managers share one subordinate, so one of them must wait
// (round-robin arbitration) - its extra time is printed to show the contrast.
// All READY and response delays are 0 (agent defaults), so the timing is deterministic.
// The scoreboard still checks every transaction as usual.

class axi_concurrency_test extends axi_base_test;
    `uvm_component_utils(axi_concurrency_test)

    localparam bit [7:0] LEN    = 8'd63;     // 64 beats x 4 bytes
    localparam time      TOL_NS = 20ns;      // 2 clock cycles

    time t_ref_w, t_ref_r;

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    // one write or read on manager m, returns its duration
    task timed(int m, axi_seq_item::dir_e dir, bit [31:0] addr, bit [3:0] id, output time dur);
        axi_seq_item t;
        time t0 = $time;
        send(m, dir, addr, LEN, id, t);
        dur = $time - t0;
    endtask

    // run (m0 -> a0) and (m1 -> a1) at the same time, for a write and then a read
    task pair(string name, bit [31:0] a0, bit [31:0] a1, bit check);
        time w0, w1, r0, r1;
        fork
            timed(0, axi_seq_item::WRITE, a0, 4'h1, w0);
            timed(1, axi_seq_item::WRITE, a1, 4'h2, w1);
        join
        fork
            timed(0, axi_seq_item::READ, a0, 4'h3, r0);
            timed(1, axi_seq_item::READ, a1, 4'h4, r1);
        join
        `uvm_info("CONC", $sformatf("%-28s write: mgr0 %0t  mgr1 %0t   read: mgr0 %0t  mgr1 %0t   (alone: write %0t, read %0t)",
                                    name, w0, w1, r0, r1, t_ref_w, t_ref_r), UVM_NONE)
        if (check) begin
            if (w0 > t_ref_w + TOL_NS || w1 > t_ref_w + TOL_NS || r0 > t_ref_r + TOL_NS || r1 > t_ref_r + TOL_NS)
                `uvm_error("CONC", $sformatf("%s: a transfer was slowed down by the other manager - the paths are not independent", name))
            else
                `uvm_info("CONC", $sformatf("%s: both managers ran at full speed in parallel (nonblocking)", name), UVM_NONE)
        end else begin
            `uvm_info("CONC", $sformatf("%s: shared subordinate, extra wait of the later manager: write %0t, read %0t",
                                        name, ((w0 > w1) ? w0 : w1) - t_ref_w, ((r0 > r1) ? r0 : r1) - t_ref_r), UVM_NONE)
        end
    endtask

    task run_stimulus();
        `uvm_info("CONC", "==== phase A: reference, manager 0 -> sub 0 alone ====", UVM_NONE)
        timed(0, axi_seq_item::WRITE, 32'h0000_1000, 4'h1, t_ref_w);
        timed(0, axi_seq_item::READ,  32'h0000_1000, 4'h1, t_ref_r);
        `uvm_info("CONC", $sformatf("alone: 64-beat write %0t, 64-beat read %0t", t_ref_w, t_ref_r), UVM_NONE)

        `uvm_info("CONC", "==== phase B: M0->S0 with M1->S1 ====", UVM_NONE)
        pair("B  M0->S0 || M1->S1", 32'h0000_2000, 32'h0002_2000, 1);
        `uvm_info("CONC", "==== phase C: M0->S1 with M1->S0 (crossing) ====", UVM_NONE)
        pair("C  M0->S1 || M1->S0", 32'h0002_3000, 32'h0000_3000, 1);
        `uvm_info("CONC", "==== phase D: M0->S0 with M1->S0 (contention, for contrast) ====", UVM_NONE)
        pair("D  M0->S0 || M1->S0", 32'h0000_4000, 32'h0000_5000, 0);
    endtask

endclass : axi_concurrency_test
