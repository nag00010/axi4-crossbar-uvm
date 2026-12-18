// axi_unmapped_test.sv
// Random traffic from both managers that INCLUDES unmapped addresses (allow_unmapped = 1: about
// 5% to the gap 0x0001_xxxx and 5% above 0x0003_0000), so decode errors are mixed freely with
// normal reads and writes of every burst type and length.
//
// Purpose: show that the RTL fixes work (rtl_fixed/), and look for bugs that the lock-up was hiding.
//   - on the ORIGINAL RTL this test is expected to FAIL: the first decode error of a manager
//     locks that port (UVM_FATAL TIMEOUT), and multi-beat unmapped writes trip
//     assertion A10 (early DECERR write response);
//   - on the FIXED RTL every transaction must complete, the scoreboard must see a DECERR for every
//     unmapped address and the correct routing for all others, and no assertion may fire.
// Run (fixed RTL):  setenv FIXED 1 ; ./run.csh compile ; ./run.csh regress axi_unmapped_test 10

class axi_unmapped_test extends axi_base_test;
    `uvm_component_utils(axi_unmapped_test)

    int unsigned n_items = 100;     // per manager

    function new(string name, uvm_component parent);
        super.new(name, parent);
        timeout_ns = 1_000_000;
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        void'($value$plusargs("N_ITEMS=%d", n_items));
    endfunction

    task run_stimulus();
        fork
            run_mgr(0);
            run_mgr(1);
        join
    endtask

    task run_mgr(int m);
        axi_rand_seq seq = axi_rand_seq::type_id::create($sformatf("unmapped_m%0d", m));
        seq.n_items        = n_items;
        seq.allow_unmapped = 1;      // the only difference from axi_routing_test
        seq.vary_aw_w      = 1;      // also present write data before / after the address
        seq.start(env.mgr_agent[m].sequencer);
    endtask

endclass : axi_unmapped_test
