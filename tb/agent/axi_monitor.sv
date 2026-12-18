// axi_monitor.sv
// PASSIVE monitor for one AXI port (manager side or subordinate side). It never drives a signal.
// It turns the handshakes it sees into COMPLETE transactions (axi_seq_item) and broadcasts each
// finished one on its analysis port 'ap' (to the scoreboard and the coverage collector).
//
// How a transaction is assembled from the five independent channels:
//   WRITE: AW handshake   -> new item, waiting for its data
//          W beats        -> collected until WLAST; the burst belongs to the OLDEST AW still waiting
//                            for data (W order = AW order in AXI4; data may even arrive first)
//          B handshake    -> completes the OLDEST pending write with that ID -> published
//   READ : AR handshake   -> new item
//          R beat         -> added to the OLDEST pending read with that RID; RLAST -> published
//
// Everything is sampled through the clocking block, once per rising edge, in a fixed order
// (AW, W, B, AR, R) inside ONE loop, so handshakes on the same edge are handled without races.
// A NEW item is created for every transaction (reusing one object would let later updates
// overwrite items that are still waiting in a scoreboard queue).
//
// Fields filled in: the request fields, data[] / strb[] (writes), data[] (reads), resp[],
// and the bookkeeping fields:
//   manager-side monitor    : src_mgr = port, t_addr = address handshake, t_resp = response done
//   subordinate-side monitor: dst_sub = port, t_sub  = address handshake

class axi_monitor extends uvm_monitor;
    `uvm_component_utils(axi_monitor)

    axi_agent_cfg  cfg;
    virtual axi_if vif;

    uvm_analysis_port #(axi_seq_item) ap;   // finished transactions go out here

    // transactions in progress
    axi_seq_item wr_need_data[$];     // AW seen, W burst not yet complete (in AW order)
    axi_seq_item wr_need_resp[$];     // AW + W complete, waiting for B
    axi_seq_item rd_pending[$];       // AR seen, waiting for R beats
    bit [31:0]   w_data_q[$];         // beats of the W burst currently being received
    bit [3:0]    w_strb_q[$];
    axi_seq_item w_early[$];          // complete W bursts that arrived BEFORE their AW
    // When did the sender first PRESENT (raise VALID for) the current AW request / W burst?
    // Used for cg_wtiming (does the manager present its write data before its address?).
    // Measured on VALID, not on the handshake: the crossbar never accepts W before its AW, so the
    // handshakes alone could never show "W first".
    time         aw_valid_t;  bit aw_valid_seen;
    time         w_valid_t;   bit w_valid_seen;

    int unsigned n_wr, n_rd;          // finished transactions (printed at the end)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(axi_agent_cfg)::get(this, "", "cfg", cfg))
            `uvm_fatal("NOCFG", "axi_monitor: no axi_agent_cfg found under the name \"cfg\"")
        vif = cfg.vif;
        ap  = new("ap", this);
    endfunction

    task run_phase(uvm_phase phase);
        forever begin
            @(vif.cb);
            if (vif.cb.rst) begin clear(); continue; end   // reset: forget partial transactions
            note_valids();
            check_aw();
            check_w();
            check_b();
            check_ar();
            check_r();
        end
    endtask

    function void clear();
        wr_need_data.delete(); wr_need_resp.delete(); rd_pending.delete();
        w_data_q.delete();     w_strb_q.delete();     w_early.delete();
        aw_valid_seen = 0;     w_valid_seen = 0;
    endfunction

    // Remember the first cycle in which AWVALID / WVALID (first beat of a burst) is high.
    function void note_valids();
        if (vif.cb.awvalid && !aw_valid_seen) begin aw_valid_t = $time; aw_valid_seen = 1; end
        if (vif.cb.wvalid && w_data_q.size() == 0 && !w_valid_seen) begin w_valid_t = $time; w_valid_seen = 1; end
    endfunction

    // Copy side-specific bookkeeping into a new item.
    function void stamp_addr(axi_seq_item t);
        if (cfg.role == axi_agent_cfg::MANAGER) begin t.src_mgr = cfg.port; t.t_addr = $time; end
        else                                    begin t.dst_sub = cfg.port; t.t_sub  = $time; end
    endfunction

    // A write has its address and its data: move it to "waiting for B".
    function void join_write(axi_seq_item aw, axi_seq_item w);
        aw.data     = w.data;
        aw.strb     = w.strb;
        aw.t_wfirst = w.t_wfirst;                 // for the W-vs-AW timing coverage (cg_wtiming)
        if (aw.data.size() != aw.len + 1)
            `uvm_error(cfg.tag(), $sformatf("W burst has %0d beats but AWLEN says %0d: %s",
                                            aw.data.size(), aw.len + 1, aw.convert2string()))
        wr_need_resp.push_back(aw);
    endfunction

    // ---------------- AW ----------------
    function void check_aw();
        axi_seq_item t;
        if (!(vif.cb.awvalid && vif.cb.awready)) return;
        t = axi_seq_item::type_id::create("mon_wr");
        t.dir   = axi_seq_item::WRITE;
        t.id    = vif.cb.awid;
        t.addr  = vif.cb.awaddr;
        t.len   = vif.cb.awlen;
        t.size  = vif.cb.awsize;
        t.burst = axi_seq_item::burst_e'(vif.cb.awburst);
        t.lock  = vif.cb.awlock;
        t.cache = vif.cb.awcache;
        t.prot  = vif.cb.awprot;
        t.qos   = vif.cb.awqos;
        t.t_awvalid   = aw_valid_t;          // when this request was first presented
        aw_valid_seen = 0;                   // the next AWVALID belongs to the next request
        stamp_addr(t);
        if (w_early.size() > 0) join_write(t, w_early.pop_front());   // its data already came
        else                    wr_need_data.push_back(t);
    endfunction

    // ---------------- W ----------------
    function void check_w();
        axi_seq_item w;
        if (!(vif.cb.wvalid && vif.cb.wready)) return;
        if (w_data_q.size() == 0) w_valid_seen = 0;   // first beat accepted: re-arm for the next burst
        w_data_q.push_back(vif.cb.wdata);
        w_strb_q.push_back(vif.cb.wstrb);
        if (!vif.cb.wlast) return;
        w = axi_seq_item::type_id::create("mon_wdata");             // burst complete
        w.data     = w_data_q;
        w.strb     = w_strb_q;
        w.t_wfirst = w_valid_t;                      // when this burst was first presented
        w_data_q.delete();
        w_strb_q.delete();
        if (wr_need_data.size() > 0) join_write(wr_need_data.pop_front(), w);
        else                         w_early.push_back(w);            // data before its address
    endfunction

    // ---------------- B ----------------
    function void check_b();
        if (!(vif.cb.bvalid && vif.cb.bready)) return;
        foreach (wr_need_resp[i]) begin
            if (wr_need_resp[i].id == vif.cb.bid) begin
                axi_seq_item t = wr_need_resp[i];
                wr_need_resp.delete(i);
                t.resp    = new[1];
                t.resp[0] = vif.cb.bresp;
                if (cfg.role == axi_agent_cfg::MANAGER) t.t_resp = $time;
                n_wr++;
                `uvm_info(cfg.tag(), {"WRITE done: ", t.convert2string()}, UVM_MEDIUM)
                ap.write(t);
                return;
            end
        end
        `uvm_error(cfg.tag(), $sformatf("B response with ID %0h but no write with that ID is waiting",
                                        vif.cb.bid))
    endfunction

    // ---------------- AR ----------------
    function void check_ar();
        axi_seq_item t;
        if (!(vif.cb.arvalid && vif.cb.arready)) return;
        t = axi_seq_item::type_id::create("mon_rd");
        t.dir   = axi_seq_item::READ;
        t.id    = vif.cb.arid;
        t.addr  = vif.cb.araddr;
        t.len   = vif.cb.arlen;
        t.size  = vif.cb.arsize;
        t.burst = axi_seq_item::burst_e'(vif.cb.arburst);
        t.lock  = vif.cb.arlock;
        t.cache = vif.cb.arcache;
        t.prot  = vif.cb.arprot;
        t.qos   = vif.cb.arqos;
        stamp_addr(t);
        rd_pending.push_back(t);
    endfunction

    // ---------------- R ----------------
    function void check_r();
        if (!(vif.cb.rvalid && vif.cb.rready)) return;
        foreach (rd_pending[i]) begin
            if (rd_pending[i].id == vif.cb.rid) begin
                axi_seq_item t = rd_pending[i];
                t.data = new[t.data.size() + 1](t.data);   // append this beat
                t.resp = new[t.resp.size() + 1](t.resp);
                t.data[t.data.size() - 1] = vif.cb.rdata;
                t.resp[t.resp.size() - 1] = vif.cb.rresp;
                if (vif.cb.rlast) begin
                    rd_pending.delete(i);
                    if (t.data.size() != t.len + 1)
                        `uvm_error(cfg.tag(), $sformatf("RLAST after %0d beats, ARLEN says %0d: %s",
                                                        t.data.size(), t.len + 1, t.convert2string()))
                    if (cfg.role == axi_agent_cfg::MANAGER) t.t_resp = $time;
                    n_rd++;
                    `uvm_info(cfg.tag(), {"READ done:  ", t.convert2string()}, UVM_MEDIUM)
                    ap.write(t);
                end
                return;
            end
        end
        `uvm_error(cfg.tag(), $sformatf("R beat with ID %0h but no read with that ID is waiting",
                                        vif.cb.rid))
    endfunction

    // ---------------- end of test ----------------
    // Anything still pending at the end means a transaction never finished (e.g. a hang).
    function void check_phase(uvm_phase phase);
        int open = wr_need_data.size() + wr_need_resp.size() + rd_pending.size() + w_early.size();
        if (open > 0)
            `uvm_error(cfg.tag(), $sformatf("%0d transaction(s) never finished (writes without data: %0d, without B: %0d, reads: %0d, early W bursts: %0d)",
                       open, wr_need_data.size(), wr_need_resp.size(), rd_pending.size(), w_early.size()))
    endfunction

    function void report_phase(uvm_phase phase);
        `uvm_info(cfg.tag(), $sformatf("monitor saw %0d writes and %0d reads", n_wr, n_rd), UVM_LOW)
    endfunction

endclass : axi_monitor
