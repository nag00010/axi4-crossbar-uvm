// axi_cov_test.sv
// Coverage-closure random test. Same structure as axi_routing_test (both managers run
// axi_rand_seq in parallel), with extra constraints and settings aimed at the coverage bins that
// the default random mix rarely or never hits:
//   - long_bias : len dist gives exactly-16-beat and exactly-256-beat bursts 15% / 25% weight
//                 (cg_burst.cp_len b16 / b256, x_burst_len)
//   - vary_aw_w : first W beat -3..+3 cycles from the AW (cg_wtiming: before / same / after)
//   - SLVERR    : the subordinates answer 10% of transactions with SLVERR; the crossbar must pass
//                 it back unchanged (scoreboard compares resp[]) - cg_resp slverr bins
//   - delays    : random READY delays on both sides and gaps between W beats, so handshakes are
//                 not always back to back
//   - ready_after_valid (+STALL): READY is raised only after VALID, so every transfer on every
//                 channel waits >= 1 cycle with VALID high - exercises assertion A1 on all ports
//                 (without it, READY is usually already high when VALID arrives and A1 is vacuous)
// Run: ./run.csh run axi_cov_test <seed>     (+N_ITEMS=<n>, default 100 per manager)

class axi_cov_test extends axi_base_test;
    `uvm_component_utils(axi_cov_test)

    int unsigned n_items = 100;

    function new(string name, uvm_component parent);
        super.new(name, parent);
        timeout_ns = 2_000_000;     // long bursts + random delays: allow 2 ms
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        void'($value$plusargs("N_ITEMS=%d", n_items));
    endfunction

    // Agent settings for this test (the base test calls this before building the env).
    function void configure_agents();
        bit stall = $test$plusargs("STALL");
        foreach (mgr_cfg[i]) begin
            mgr_cfg[i].ready_after_valid = stall;
            mgr_cfg[i].bready_delay_max = 3;
            mgr_cfg[i].rready_delay_max = 3;
            mgr_cfg[i].wvalid_gap_max   = 2;
        end
        foreach (sub_cfg[j]) begin
            sub_cfg[j].awready_delay_max = 3;
            sub_cfg[j].wready_delay_max  = 3;
            sub_cfg[j].arready_delay_max = 3;
            sub_cfg[j].resp_delay_max    = 5;
            sub_cfg[j].slverr_pct        = 10;
            sub_cfg[j].ready_after_valid = stall;
        end
    endfunction

    task run_stimulus();
        fork
            run_mgr(0);
            run_mgr(1);
        join
    endtask

    task run_mgr(int m);
        axi_rand_seq seq = axi_rand_seq::type_id::create($sformatf("cov_m%0d", m));
        seq.n_items   = n_items;
        seq.vary_aw_w = 1;
        seq.long_bias = 1;
        seq.start(env.mgr_agent[m].sequencer);
    endtask

endclass : axi_cov_test
