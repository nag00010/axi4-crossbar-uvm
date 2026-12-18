// axi_smoke_test.sv
// Smoke test: for each manager and each subordinate, in turn, write short INCR bursts and
// read them back (axi_smoke_seq). Covers the four manager -> subordinate paths one at a time.
// Run: ./run.csh run axi_smoke_test <seed>

class axi_smoke_test extends axi_base_test;
    `uvm_component_utils(axi_smoke_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task run_stimulus();
        for (int m = 0; m < 2; m++)
            for (int s = 0; s < 2; s++) begin
                axi_smoke_seq seq = axi_smoke_seq::type_id::create($sformatf("smoke_m%0d_s%0d", m, s));
                seq.target_sub = s;
                seq.n_pairs    = 4;
                `uvm_info("SMOKE", $sformatf("---- path manager %0d -> subordinate %0d ----", m, s), UVM_LOW)
                seq.start(env.mgr_agent[m].sequencer);
            end
    endtask

endclass : axi_smoke_test
