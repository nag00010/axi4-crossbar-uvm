// axi_mgr_driver.sv
// MANAGER driver: turns each axi_seq_item from the sequencer into AXI handshakes on one
// manager-side port (mgr_if[cfg.port]).
//
//   WRITE: AW handshake and W beats (in parallel, offset by item.aw_w_offset), then wait for B
//   READ : AR handshake, then collect len+1 R beats
//
// Version 1: ONE transaction at a time (the next item is taken only after B / the last R beat).
// Several outstanding transactions per manager are not supported (one transaction at a time).
//
// Timing rules used everywhere (see axi_if.sv):
//   - every action starts right after a rising edge: @(vif.cb)
//   - signals are driven with nonblocking assignments: vif.x <= value
//   - signals are read only through the clocking block: vif.cb.x (value just before the edge)
//   - a handshake happens at the rising edge where the sampled VALID and READY are both 1
//
// The read data and responses are copied back into the item, so a sequence that keeps the item
// handle can look at them after the transaction (used by the read-back check).

class axi_mgr_driver extends uvm_driver #(axi_seq_item);
    `uvm_component_utils(axi_mgr_driver)

    axi_agent_cfg  cfg;   // settings of this agent (role, port, delays)
    virtual axi_if vif;   // shortcut to cfg.vif

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(axi_agent_cfg)::get(this, "", "cfg", cfg))
            `uvm_fatal("NOCFG", "axi_mgr_driver: no axi_agent_cfg found under the name \"cfg\"")
        vif = cfg.vif;
    endfunction

    // ---------------- main loop ----------------
    task run_phase(uvm_phase phase);
        idle_signals();
        do @(vif.cb); while (vif.cb.rst);          // wait until reset is released
        forever begin
            seq_item_port.get_next_item(req);
            @(vif.cb);                              // start every transaction right after an edge
            `uvm_info(cfg.tag(), {"start ", req.convert2string()}, UVM_HIGH)
            if (req.dir == axi_seq_item::WRITE) do_write(req);
            else                                do_read(req);
            `uvm_info(cfg.tag(), {"done  ", req.convert2string()}, UVM_HIGH)
            seq_item_port.item_done();
        end
    endtask

    // All manager-driven signals to their idle values (VALIDs and READYs low, payload 0).
    task idle_signals();
        vif.awvalid <= 1'b0;  vif.wvalid <= 1'b0;  vif.arvalid <= 1'b0;
        vif.bready  <= 1'b0;  vif.rready <= 1'b0;
        vif.awid <= '0; vif.awaddr <= '0; vif.awlen <= '0; vif.awsize <= '0; vif.awburst <= '0;
        vif.awlock <= '0; vif.awcache <= '0; vif.awprot <= '0; vif.awqos <= '0;
        vif.wdata <= '0; vif.wstrb <= '0; vif.wlast <= 1'b0;
        vif.arid <= '0; vif.araddr <= '0; vif.arlen <= '0; vif.arsize <= '0; vif.arburst <= '0;
        vif.arlock <= '0; vif.arcache <= '0; vif.arprot <= '0; vif.arqos <= '0;
    endtask

    // ---------------- write ----------------
    // AW and W run in parallel. aw_w_offset decides who starts first:
    //   < 0 : the first W beat is presented |offset| cycles BEFORE the address
    //   = 0 : address and first data beat start in the same cycle
    //   > 0 : the first W beat is presented offset cycles AFTER the address (AWVALID)
    // The W thread never waits for AWREADY: AXI A3.3.1 says a manager must not wait for AWREADY
    // before asserting WVALID. (An earlier version waited for the AW handshake when offset > 0;
    // that is a protocol violation and deadlocked with a crossbar that waits for the write data
    // before accepting the address.)
    task do_write(axi_seq_item t);
        fork
            begin                                   // ---- AW channel ----
                if (t.aw_w_offset < 0) repeat (-t.aw_w_offset) @(vif.cb);
                drive_aw(t);
            end
            begin                                   // ---- W channel ----
                if (t.aw_w_offset > 0) repeat (t.aw_w_offset) @(vif.cb);
                drive_w(t);
            end
        join
        wait_b(t);
    endtask

    task drive_aw(axi_seq_item t);
        vif.awid    <= t.id;     vif.awaddr  <= t.addr;  vif.awlen   <= t.len;
        vif.awsize  <= t.size;   vif.awburst <= t.burst; vif.awlock  <= t.lock;
        vif.awcache <= t.cache;  vif.awprot  <= t.prot;  vif.awqos   <= t.qos;
        vif.awvalid <= 1'b1;
        do @(vif.cb); while (!vif.cb.awready);      // AW handshake at this edge
        vif.awvalid <= 1'b0;
    endtask

    // W beats back to back, unless cfg.wvalid_gap_max asks for idle cycles between them.
    task drive_w(axi_seq_item t);
        for (int i = 0; i <= t.len; i++) begin
            int unsigned gap = cfg.rand_delay(0, cfg.wvalid_gap_max);
            if (gap > 0) begin
                vif.wvalid <= 1'b0;
                repeat (gap) @(vif.cb);
            end
            vif.wdata  <= t.data[i];
            vif.wstrb  <= t.strb[i];
            vif.wlast  <= (i == t.len);
            vif.wvalid <= 1'b1;
            do @(vif.cb); while (!vif.cb.wready);   // W handshake for beat i
        end
        vif.wvalid <= 1'b0;
        vif.wlast  <= 1'b0;
    endtask

    // Raise BREADY (after an optional random delay), wait for BVALID, store the response.
    task wait_b(axi_seq_item t);
        int unsigned d = cfg.rand_delay(0, cfg.bready_delay_max);
        if (cfg.ready_after_valid) begin                // stall mode: BREADY only after BVALID
            do @(vif.cb); while (!vif.cb.bvalid);
        end
        repeat (d) @(vif.cb);
        vif.bready <= 1'b1;
        do @(vif.cb); while (!vif.cb.bvalid);       // B handshake at this edge
        vif.bready <= 1'b0;
        t.resp    = new[1];
        t.resp[0] = vif.cb.bresp;
        if (vif.cb.bid != t.id)
            `uvm_error(cfg.tag(), $sformatf("B response with ID %0h, expected %0h: %s",
                                            vif.cb.bid, t.id, t.convert2string()))
    endtask

    // ---------------- read ----------------
    task do_read(axi_seq_item t);
        // AR handshake
        vif.arid    <= t.id;     vif.araddr  <= t.addr;  vif.arlen   <= t.len;
        vif.arsize  <= t.size;   vif.arburst <= t.burst; vif.arlock  <= t.lock;
        vif.arcache <= t.cache;  vif.arprot  <= t.prot;  vif.arqos   <= t.qos;
        vif.arvalid <= 1'b1;
        do @(vif.cb); while (!vif.cb.arready);
        vif.arvalid <= 1'b0;
        // R beats: RREADY may be withheld for a random number of cycles before each beat
        t.data = new[t.len + 1];
        t.resp = new[t.len + 1];
        for (int i = 0; i <= t.len; i++) begin
            int unsigned d = cfg.rand_delay(0, cfg.rready_delay_max);
            if (cfg.ready_after_valid) begin            // stall mode: RREADY only after RVALID
                vif.rready <= 1'b0;
                do @(vif.cb); while (!vif.cb.rvalid);
                repeat (d) @(vif.cb);
            end else if (d > 0) begin
                vif.rready <= 1'b0;
                repeat (d) @(vif.cb);
            end
            vif.rready <= 1'b1;
            do @(vif.cb); while (!vif.cb.rvalid);   // R handshake for beat i
            t.data[i] = vif.cb.rdata;
            t.resp[i] = vif.cb.rresp;
            if (vif.cb.rid != t.id)
                `uvm_error(cfg.tag(), $sformatf("R beat %0d with ID %0h, expected %0h: %s",
                                                i, vif.cb.rid, t.id, t.convert2string()))
            if (vif.cb.rlast != (i == t.len))
                `uvm_error(cfg.tag(), $sformatf("RLAST=%0b on beat %0d of %0d: %s",
                                                vif.cb.rlast, i, t.len + 1, t.convert2string()))
        end
        vif.rready <= 1'b0;
    endtask

endclass : axi_mgr_driver
