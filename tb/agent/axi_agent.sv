// axi_agent.sv
// One AXI agent. The SAME class is used four times; its cfg decides what it contains:
//
//   role = MANAGER    : sequencer + axi_mgr_driver (starts transactions) + axi_monitor
//   role = SUBORDINATE: axi_sub_driver (memory responder, no sequencer)  + axi_monitor
//   is_active = UVM_PASSIVE: monitor only (observes, never drives)
//
// The monitor's analysis port is passed up to the agent's own 'ap' (a port-to-port connection,
// child -> parent), so the environment only needs to know agent.ap.

typedef uvm_sequencer #(axi_seq_item) axi_sequencer;

class axi_agent extends uvm_agent;
    `uvm_component_utils(axi_agent)

    axi_agent_cfg  cfg;
    axi_sequencer  sequencer;    // managers only
    axi_mgr_driver mgr_driver;   // managers only
    axi_sub_driver sub_driver;   // subordinates only
    axi_monitor    monitor;      // always

    uvm_analysis_port #(axi_seq_item) ap;   // = monitor.ap, seen from outside the agent

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(axi_agent_cfg)::get(this, "", "cfg", cfg))
            `uvm_fatal("NOCFG", {"axi_agent ", get_full_name(), ": no axi_agent_cfg named \"cfg\""})
        is_active = cfg.is_active;

        // hand the same cfg to everything inside this agent
        uvm_config_db #(axi_agent_cfg)::set(this, "*", "cfg", cfg);

        monitor = axi_monitor::type_id::create("monitor", this);
        ap      = new("ap", this);
        if (is_active == UVM_ACTIVE) begin
            if (cfg.role == axi_agent_cfg::MANAGER) begin
                sequencer  = axi_sequencer ::type_id::create("sequencer",  this);
                mgr_driver = axi_mgr_driver::type_id::create("mgr_driver", this);
            end else begin
                sub_driver = axi_sub_driver::type_id::create("sub_driver", this);
            end
        end
    endfunction

    function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        monitor.ap.connect(ap);                                  // child port -> parent port
        if (mgr_driver != null)
            mgr_driver.seq_item_port.connect(sequencer.seq_item_export);
    endfunction

endclass : axi_agent
