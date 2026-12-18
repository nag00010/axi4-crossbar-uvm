// axi_decerr_test.sv
// Decode-error test: all directed, on manager 0.
//
//   Phase 1        unmapped WRITE, 4 beats, to 0x0001_0000 (the hole between the regions):
//                  every W beat accepted, B = DECERR with the original ID, nothing at a subordinate
//   Phase 2        unmapped READ, 4 beats, from 0x0003_0000 (above the map):
//                  4 R beats, each DECERR, RLAST on the 4th, original ID, data 0
//   Phase 3        manager 1 still works: write + read to each subordinate
//   Phase 4        manager 0 sends a NORMAL write to 0x0000_0100.
//                  The spec says it must complete. Because of the decode-error counter bug
//                  (lock-up: the counter of open transactions wraps 0 -> 31 >= S_ACCEPT),
//                  AWREADY never rises: the watchdog stops the test with UVM_FATAL TIMEOUT.
//                  => EXPECTED RESULT ON THIS RTL: TEST FAILS WITH TIMEOUT (bug documented).
//
// The scoreboard checks phases 1-3 automatically (DECERR responses, nothing reached a
// subordinate, mgr1 routing). The monitor checks the read beat count and RLAST.
//
// Run:  ./run.csh run axi_decerr_test 5985497              (all 4 phases: ends in TIMEOUT)
//       add +NO_HANG to stop after phase 3 (then the test should PASS)
//       add +dump for the waveform (vcdplus.vpd)

class axi_decerr_test extends axi_base_test;
    `uvm_component_utils(axi_decerr_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
        timeout_ns = 5_000;            // short: the hang in phase 4 should end the test quickly
    endfunction

    task run_stimulus();
        axi_seq_item t;

        `uvm_info("DECERR", "==== Phase 1: manager 0, WRITE to unmapped 0x0001_0000, 4 beats ====", UVM_NONE)
        send(0, axi_seq_item::WRITE, 32'h0001_0000, 8'd3, 4'h6, t);
        `uvm_info("DECERR", $sformatf("phase 1 done: BRESP=%0d (3 = DECERR), BID=%0h", t.resp[0], t.id), UVM_NONE)

        `uvm_info("DECERR", "==== Phase 2: manager 0, READ from unmapped 0x0003_0000, 4 beats ====", UVM_NONE)
        send(0, axi_seq_item::READ, 32'h0003_0000, 8'd3, 4'h9, t);
        `uvm_info("DECERR", $sformatf("phase 2 done: %0d beats, RRESP = %p, RID=%0h", t.resp.size(), t.resp, t.id), UVM_NONE)

        `uvm_info("DECERR", "==== Phase 3: manager 1 still works (write + read to each subordinate) ====", UVM_NONE)
        send(1, axi_seq_item::WRITE, 32'h0000_0200, 8'd1, 4'h2, t);
        send(1, axi_seq_item::READ,  32'h0000_0200, 8'd1, 4'h2, t);
        send(1, axi_seq_item::WRITE, 32'h0002_0200, 8'd1, 4'h3, t);
        send(1, axi_seq_item::READ,  32'h0002_0200, 8'd1, 4'h3, t);
        `uvm_info("DECERR", "phase 3 done: manager 1 unaffected", UVM_NONE)

        if ($test$plusargs("NO_HANG")) begin
            `uvm_info("DECERR", "+NO_HANG given: skipping phase 4", UVM_NONE)
            return;
        end

        `uvm_info("DECERR", {"==== Phase 4: manager 0, NORMAL write to 0x0000_0100 after the decode errors. ",
                             "Expected by the AXI spec: completes. Expected on this RTL: hangs -> TIMEOUT ===="}, UVM_NONE)
        send(0, axi_seq_item::WRITE, 32'h0000_0100, 8'd0, 4'h1, t);
        `uvm_info("DECERR", "phase 4 done: the write completed (the lock-up bug did NOT occur)", UVM_NONE)
    endtask

endclass : axi_decerr_test
