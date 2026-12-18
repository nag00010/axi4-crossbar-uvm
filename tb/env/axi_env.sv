// axi_env.sv
// The environment: four agents (two managers, two subordinates) around the crossbar.
// The test creates the four agent configurations and puts them in the config DB under
// "mgr_cfg_0/1" and "sub_cfg_0/1" for this env; the env hands each one to its agent.
// The scoreboard listens to all four agents: the manager agents' 'ap' go to sb.mgr_imp,
// the subordinate agents' 'ap' go to sb.sub_imp (several ports may feed one imp).
// The coverage collector (axi_coverage) listens to the two MANAGER agents only: coverage is
// measured on what the managers sent and got back.

class axi_env extends uvm_env;
    `uvm_component_utils(axi_env)

    localparam int N_MGR = 2;
    localparam int N_SUB = 2;

    axi_agent     mgr_agent [N_MGR];
    axi_agent     sub_agent [N_SUB];
    axi_agent_cfg mgr_cfg   [N_MGR];
    axi_agent_cfg sub_cfg   [N_SUB];
    axi_scoreboard sb;
    axi_coverage   cov;

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        for (int i = 0; i < N_MGR; i++) begin
            string n = $sformatf("mgr_agent_%0d", i);
            if (!uvm_config_db #(axi_agent_cfg)::get(this, "", $sformatf("mgr_cfg_%0d", i), mgr_cfg[i]))
                `uvm_fatal("NOCFG", $sformatf("axi_env: mgr_cfg_%0d not set by the test", i))
            uvm_config_db #(axi_agent_cfg)::set(this, n, "cfg", mgr_cfg[i]);   // only for this agent
            mgr_agent[i] = axi_agent::type_id::create(n, this);
        end
        for (int j = 0; j < N_SUB; j++) begin
            string n = $sformatf("sub_agent_%0d", j);
            if (!uvm_config_db #(axi_agent_cfg)::get(this, "", $sformatf("sub_cfg_%0d", j), sub_cfg[j]))
                `uvm_fatal("NOCFG", $sformatf("axi_env: sub_cfg_%0d not set by the test", j))
            uvm_config_db #(axi_agent_cfg)::set(this, n, "cfg", sub_cfg[j]);
            sub_agent[j] = axi_agent::type_id::create(n, this);
        end
        sb  = axi_scoreboard::type_id::create("sb", this);
        cov = axi_coverage::type_id::create("cov", this);
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        foreach (mgr_agent[i]) mgr_agent[i].ap.connect(sb.mgr_imp);   // manager side  -> write_mgr()
        foreach (mgr_agent[i]) mgr_agent[i].ap.connect(cov.analysis_export);  // manager side -> coverage
        foreach (sub_agent[j]) sub_agent[j].ap.connect(sb.sub_imp);   // subordinate side -> write_sub()
    endfunction

endclass : axi_env
