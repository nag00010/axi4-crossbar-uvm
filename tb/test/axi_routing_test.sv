// axi_routing_test.sv
// Routing test: address decode and routing, ID widening.
// BOTH managers run axi_rand_seq AT THE SAME TIME, with random mapped addresses, so:
//   - every manager -> subordinate path is used, by reads and writes, all burst types and sizes
//   - both managers often hit the same subordinate at once (arbitration)
// The scoreboard checks each transaction: right subordinate, widened ID, all fields unchanged.
// Run: ./run.csh run axi_routing_test <seed>      (+N_ITEMS=<n> to change the count per manager)

class axi_routing_test extends axi_base_test;
    `uvm_component_utils(axi_routing_test)

    int unsigned n_items = 100;     // per manager

    function new(string name, uvm_component parent);
        super.new(name, parent);
        timeout_ns = 1_000_000;     // 1 ms: long bursts (up to 256 beats) need more than the default
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        void'($value$plusargs("N_ITEMS=%d", n_items));
    endfunction

    task run_stimulus();
        fork                         // both managers in parallel
            run_mgr(0);
            run_mgr(1);
        join                         // wait for BOTH to finish
    endtask

    task run_mgr(int m);
        axi_rand_seq seq = axi_rand_seq::type_id::create($sformatf("rand_m%0d", m));
        seq.n_items = n_items;
        seq.start(env.mgr_agent[m].sequencer);
    endtask

endclass : axi_routing_test
