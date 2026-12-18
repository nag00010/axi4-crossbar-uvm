// axi_agent_cfg.sv
// Configuration object for ONE axi_agent.
//
// The testbench uses a single agent class four times (two managers, two subordinates). Everything
// that differs between those four copies lives here, so the agent, driver and monitor contain no
// hard-coded role, port number or timing. The environment creates one cfg per agent, fills it in,
// and passes it down through the UVM configuration database under the name "cfg".

class axi_agent_cfg extends uvm_object;

    // ---------------- identity ----------------
    typedef enum {MANAGER, SUBORDINATE} role_e;

    role_e                  role      = MANAGER;     // MANAGER: starts transactions (drives AW/W/AR)
                                                     // SUBORDINATE: answers them (memory model, drives B/R)
    int                     port      = 0;           // port number on that side of the crossbar (0 or 1)
    uvm_active_passive_enum is_active = UVM_ACTIVE;  // ACTIVE: build a driver (+ sequencer for managers)
                                                     // PASSIVE: monitor only (observe, never drive)
    virtual axi_if          vif;                     // the interface of this port (set by the env)

    // ---------------- manager-side timing ----------------
    // The manager driver is the RECEIVER on B and R, so it decides when it is ready to accept them.
    int unsigned bready_delay_max = 0;   // random 0..max cycles before raising BREADY (0 = always ready)
    int unsigned rready_delay_max = 0;   // random 0..max cycles before raising RREADY for each R beat
    int unsigned wvalid_gap_max   = 0;   // random 0..max idle cycles inserted between W beats

    // ---------------- subordinate-side timing and behaviour ----------------
    // The subordinate responder is the RECEIVER on AW, W and AR, and the SENDER on B and R.
    int unsigned awready_delay_max = 0;  // random 0..max cycles before accepting an address
    int unsigned wready_delay_max  = 0;  // random 0..max cycles before accepting each data beat
    int unsigned arready_delay_max = 0;
    int unsigned resp_delay_min    = 0;  // cycles from "request complete" to the first B / R beat
    int unsigned resp_delay_max    = 2;
    int unsigned slverr_pct        = 0;  // % of responses returned as SLVERR

    // ---------------- both sides ----------------
    // 0 (default): a receiver waits its random delay and then raises READY *before* the next VALID
    //              arrives, so with sparse traffic VALID almost never has to wait.
    // 1          : a receiver keeps READY low, waits for VALID, THEN waits 0..max cycles and raises
    //              READY - every transfer is stalled for at least one cycle with VALID high and READY
    //              low, which is exactly the situation assertion A1 (VALID/payload stable) checks.
    //              Applies to the delays above: AW/W/AR (subordinate side), B/R (manager side).
    bit          ready_after_valid = 0;

    `uvm_object_utils_begin(axi_agent_cfg)
        `uvm_field_enum(role_e, role, UVM_ALL_ON)
        `uvm_field_int (port,              UVM_ALL_ON | UVM_DEC)
        `uvm_field_enum(uvm_active_passive_enum, is_active, UVM_ALL_ON)
        `uvm_field_int (bready_delay_max,  UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (rready_delay_max,  UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (wvalid_gap_max,    UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (awready_delay_max, UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (wready_delay_max,  UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (arready_delay_max, UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (resp_delay_min,    UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (resp_delay_max,    UVM_ALL_ON | UVM_DEC)
        `uvm_field_int (ready_after_valid, UVM_ALL_ON | UVM_BIN)
        `uvm_field_int (slverr_pct,        UVM_ALL_ON | UVM_DEC)
    `uvm_object_utils_end

    function new(string name = "axi_agent_cfg");
        super.new(name);
    endfunction

    // Short name used in log messages, e.g. "mgr0" or "sub1".
    function string tag();
        return $sformatf("%s%0d", (role == MANAGER) ? "mgr" : "sub", port);
    endfunction

    // Random delay helper used by the drivers: a value between lo and hi (inclusive).
    function int unsigned rand_delay(int unsigned lo, int unsigned hi);
        return (hi <= lo) ? lo : $urandom_range(hi, lo);
    endfunction

endclass : axi_agent_cfg
