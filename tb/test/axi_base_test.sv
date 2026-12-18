// axi_base_test.sv
// Base class of every test. It
//   - builds the four agent configurations (virtual interfaces from top.sv) and the environment,
//   - calls configure_agents() so a derived test can change delays / error injection without
//     touching any other code,
//   - runs the stimulus (run_stimulus(), written by each derived test) under an objection,
//   - runs a WATCHDOG: if the test has not finished after timeout_ns, it stops with UVM_FATAL
//     (a hang must never look like a pass - e.g. the decode-error lock-up),
//   - prints a clear TEST PASSED / TEST FAILED line at the end.
// Override the time limit from the command line with +TIMEOUT_NS=<value>.

class axi_base_test extends uvm_test;
    `uvm_component_utils(axi_base_test)

    axi_env       env;
    axi_agent_cfg mgr_cfg[2];
    axi_agent_cfg sub_cfg[2];
    int unsigned  timeout_ns = 100_000;    // 100 us default

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        void'($value$plusargs("TIMEOUT_NS=%d", timeout_ns));

        for (int i = 0; i < 2; i++) begin
            mgr_cfg[i] = axi_agent_cfg::type_id::create($sformatf("mgr_cfg_%0d", i));
            mgr_cfg[i].role = axi_agent_cfg::MANAGER;
            mgr_cfg[i].port = i;
            if (!uvm_config_db #(virtual axi_if)::get(this, "", $sformatf("mgr_vif_%0d", i), mgr_cfg[i].vif))
                `uvm_fatal("NOVIF", $sformatf("mgr_vif_%0d not found (set in top.sv)", i))

            sub_cfg[i] = axi_agent_cfg::type_id::create($sformatf("sub_cfg_%0d", i));
            sub_cfg[i].role = axi_agent_cfg::SUBORDINATE;
            sub_cfg[i].port = i;
            if (!uvm_config_db #(virtual axi_if)::get(this, "", $sformatf("sub_vif_%0d", i), sub_cfg[i].vif))
                `uvm_fatal("NOVIF", $sformatf("sub_vif_%0d not found (set in top.sv)", i))
        end

        configure_agents();     // hook for derived tests

        for (int i = 0; i < 2; i++) begin
            uvm_config_db #(axi_agent_cfg)::set(this, "env", $sformatf("mgr_cfg_%0d", i), mgr_cfg[i]);
            uvm_config_db #(axi_agent_cfg)::set(this, "env", $sformatf("sub_cfg_%0d", i), sub_cfg[i]);
        end
        env = axi_env::type_id::create("env", this);
    endfunction

    // Derived tests override this to change the agent settings (delays, SLVERR rate, ...).
    virtual function void configure_agents();
    endfunction

    // Derived tests override this with their stimulus.
    virtual task run_stimulus();
        `uvm_warning("NOSTIM", "axi_base_test has no stimulus - use a derived test")
    endtask

    // Directed helper for derived tests: send ONE transaction on manager m and wait until it is
    // complete. Fields not given here (data, strobes, attributes) are randomized as usual.
    // The finished item (responses, read data) is returned in t.
    task send(int m, axi_seq_item::dir_e dir, bit [31:0] addr, bit [7:0] len, bit [3:0] id,
              output axi_seq_item t, input bit [2:0] size = 3'd2);
        axi_single_seq s = axi_single_seq::type_id::create($sformatf("single_m%0d", m));
        s.dir = dir; s.addr = addr; s.len = len; s.id = id; s.size = size;
        s.start(env.mgr_agent[m].sequencer);
        t = s.item;
    endtask

    function void end_of_elaboration_phase(uvm_phase phase);
        uvm_top.print_topology();
    endfunction

    task run_phase(uvm_phase phase);
        phase.raise_objection(this);
        fork
            begin                                   // watchdog
                #(timeout_ns * 1ns);
                `uvm_fatal("TIMEOUT", $sformatf("test did not finish within %0d ns - something is stuck (for example the decode-error lock-up); see the last transactions above", timeout_ns))
            end
        join_none
        run_stimulus();
        #200ns;                                     // let the last responses and monitors settle
        phase.drop_objection(this);
    endtask

    function void report_phase(uvm_phase phase);
        uvm_report_server rs = uvm_report_server::get_server();
        int n_bad = rs.get_severity_count(UVM_ERROR) + rs.get_severity_count(UVM_FATAL);
        if (n_bad == 0) `uvm_info("RESULT", "*** TEST PASSED ***", UVM_NONE)
        else            `uvm_info("RESULT", $sformatf("*** TEST FAILED: %0d error(s) ***", n_bad), UVM_NONE)
    endfunction

endclass : axi_base_test
