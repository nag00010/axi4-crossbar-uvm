// axi_sub_driver.sv
// SUBORDINATE responder: plays the memory behind one subordinate-side port (sub_if[cfg.port]).
// It needs no sequencer: it reacts to whatever the crossbar sends, using the settings in cfg.
//
// Five threads run in parallel, connected by mailboxes (blocking FIFOs between threads):
//
//   AW thread --aw_mb--+
//                      +--> write matcher --> memory write --b_mb--> B thread  (BID = AWID)
//   W thread  --w_mb---+    pairs the n-th AW with the n-th W burst (AXI4 W order = AW order)
//   AR thread --ar_mb-----> R thread: reads memory, sends len+1 beats         (RID = ARID)
//
// Why threads: the AXI channels are independent; the crossbar may send several addresses before
// any data (M_ISSUE = 4), and W beats may even arrive before their address.
//
// Memory model: byte-addressed associative array mem[address] = byte. A write updates only the
// bytes whose strobe is 1; other bytes keep their old value. A byte never written reads back as a
// fixed pattern derived from its address (default_byte), so stale data is easy to recognise.
// Address rules (beat address, byte lanes) are reused from axi_seq_item, so stimulus and memory
// follow exactly the same AXI rules.
//
// Responses are returned in the order requests arrived (no reordering yet). With probability
// cfg.slverr_pct a response is SLVERR instead of OKAY.

class axi_sub_driver extends uvm_component;
    `uvm_component_utils(axi_sub_driver)

    axi_agent_cfg  cfg;
    virtual axi_if vif;

    bit [7:0] mem [bit [31:0]];                 // the memory: one entry per written byte

    mailbox #(axi_seq_item) aw_mb = new();      // accepted write addresses
    mailbox #(axi_seq_item) w_mb  = new();      // complete W bursts (data + strobes)
    mailbox #(axi_seq_item) b_mb  = new();      // finished writes waiting for their B response
    mailbox #(axi_seq_item) ar_mb = new();      // accepted read addresses

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(axi_agent_cfg)::get(this, "", "cfg", cfg))
            `uvm_fatal("NOCFG", "axi_sub_driver: no axi_agent_cfg found under the name \"cfg\"")
        vif = cfg.vif;
    endfunction

    task run_phase(uvm_phase phase);
        idle_signals();
        do @(vif.cb); while (vif.cb.rst);       // wait until reset is released
        fork
            aw_thread();
            w_thread();
            write_matcher();
            b_thread();
            ar_thread();
            r_thread();
        join
    endtask

    // All subordinate-driven signals to their idle values.
    task idle_signals();
        vif.awready <= 1'b0;  vif.wready <= 1'b0;  vif.arready <= 1'b0;
        vif.bvalid  <= 1'b0;  vif.bid    <= '0;    vif.bresp   <= '0;
        vif.rvalid  <= 1'b0;  vif.rid    <= '0;    vif.rdata   <= '0;
        vif.rresp   <= '0;    vif.rlast  <= 1'b0;
    endtask

    // ---------------- memory helpers ----------------
    function bit [7:0] default_byte(bit [31:0] a);
        return a[7:0] ^ 8'hA5;                  // recognisable "never written" pattern
    endfunction

    function bit [7:0] read_byte(bit [31:0] a);
        return mem.exists(a) ? mem[a] : default_byte(a);
    endfunction

    // Response code for one burst: SLVERR with probability cfg.slverr_pct, otherwise OKAY.
    function bit [1:0] pick_resp();
        return ($urandom_range(99) < cfg.slverr_pct) ? 2'b10 : 2'b00;
    endfunction

    // ---------------- AW: accept addresses ----------------
    task aw_thread();
        forever begin
            axi_seq_item t;
            int unsigned d = cfg.rand_delay(0, cfg.awready_delay_max);
            if (cfg.ready_after_valid) begin            // stall mode: READY only after VALID
                vif.awready <= 1'b0;
                do @(vif.cb); while (!vif.cb.awvalid);
                repeat (d) @(vif.cb);
            end else if (d > 0) begin
                vif.awready <= 1'b0;
                repeat (d) @(vif.cb);
            end
            vif.awready <= 1'b1;
            do @(vif.cb); while (!vif.cb.awvalid);   // AW handshake at this edge
            t = axi_seq_item::type_id::create("aw");
            t.dir   = axi_seq_item::WRITE;
            t.id    = vif.cb.awid;                   // full widened ID {manager, original ID}
            t.addr  = vif.cb.awaddr;
            t.len   = vif.cb.awlen;
            t.size  = vif.cb.awsize;
            t.burst = axi_seq_item::burst_e'(vif.cb.awburst);
            aw_mb.put(t);
        end
    endtask

    // ---------------- W: collect bursts (beats up to WLAST) ----------------
    task w_thread();
        bit [31:0] data_q[$];
        bit [3:0]  strb_q[$];
        forever begin
            int unsigned d = cfg.rand_delay(0, cfg.wready_delay_max);
            if (cfg.ready_after_valid) begin            // stall mode: READY only after VALID
                vif.wready <= 1'b0;
                do @(vif.cb); while (!vif.cb.wvalid);
                repeat (d) @(vif.cb);
            end else if (d > 0) begin
                vif.wready <= 1'b0;
                repeat (d) @(vif.cb);
            end
            vif.wready <= 1'b1;
            do @(vif.cb); while (!vif.cb.wvalid);    // W handshake for one beat
            data_q.push_back(vif.cb.wdata);
            strb_q.push_back(vif.cb.wstrb);
            if (vif.cb.wlast) begin                  // burst complete: hand it to the matcher
                axi_seq_item w = axi_seq_item::type_id::create("w");
                w.data = data_q;
                w.strb = strb_q;
                w_mb.put(w);
                data_q.delete();
                strb_q.delete();
            end
        end
    endtask

    // ---------------- write matcher: pair AW with its W burst, update memory ----------------
    task write_matcher();
        forever begin
            axi_seq_item aw, w;
            aw_mb.get(aw);                           // n-th address ...
            w_mb.get(w);                             // ... belongs to the n-th data burst
            if (w.data.size() != aw.len + 1)
                `uvm_error(cfg.tag(), $sformatf("W burst has %0d beats, AWLEN says %0d: %s",
                                                w.data.size(), aw.len + 1, aw.convert2string()))
            foreach (w.data[i]) begin
                bit [31:0] base = aw.beat_addr(i) & ~32'h3;   // address of byte lane 0 of this beat
                for (int k = 0; k < 4; k++)
                    if (w.strb[i][k]) mem[base + k] = w.data[i][8*k +: 8];
            end
            `uvm_info(cfg.tag(), {"write stored: ", aw.convert2string()}, UVM_HIGH)
            b_mb.put(aw);                            // now (and only now) the B response may go
        end
    endtask

    // ---------------- B: send write responses ----------------
    task b_thread();
        forever begin
            axi_seq_item aw;
            b_mb.get(aw);
            repeat (cfg.rand_delay(cfg.resp_delay_min, cfg.resp_delay_max)) @(vif.cb);
            vif.bid    <= aw.id;                     // echo the widened ID exactly
            vif.bresp  <= pick_resp();
            vif.bvalid <= 1'b1;
            do @(vif.cb); while (!vif.cb.bready);    // B handshake at this edge
            vif.bvalid <= 1'b0;
        end
    endtask

    // ---------------- AR: accept read addresses ----------------
    task ar_thread();
        forever begin
            axi_seq_item t;
            int unsigned d = cfg.rand_delay(0, cfg.arready_delay_max);
            if (cfg.ready_after_valid) begin            // stall mode: READY only after VALID
                vif.arready <= 1'b0;
                do @(vif.cb); while (!vif.cb.arvalid);
                repeat (d) @(vif.cb);
            end else if (d > 0) begin
                vif.arready <= 1'b0;
                repeat (d) @(vif.cb);
            end
            vif.arready <= 1'b1;
            do @(vif.cb); while (!vif.cb.arvalid);   // AR handshake at this edge
            t = axi_seq_item::type_id::create("ar");
            t.dir   = axi_seq_item::READ;
            t.id    = vif.cb.arid;
            t.addr  = vif.cb.araddr;
            t.len   = vif.cb.arlen;
            t.size  = vif.cb.arsize;
            t.burst = axi_seq_item::burst_e'(vif.cb.arburst);
            ar_mb.put(t);
        end
    endtask

    // ---------------- R: return read data from memory ----------------
    task r_thread();
        forever begin
            axi_seq_item ar;
            bit [1:0]    resp;
            ar_mb.get(ar);
            resp = pick_resp();                      // one response code for the whole burst
            repeat (cfg.rand_delay(cfg.resp_delay_min, cfg.resp_delay_max)) @(vif.cb);
            for (int i = 0; i <= ar.len; i++) begin
                bit [31:0] base  = ar.beat_addr(i) & ~32'h3;
                bit [3:0]  lanes = ar.lane_mask(i);
                bit [31:0] word  = '0;
                for (int k = 0; k < 4; k++)
                    if (lanes[k]) word[8*k +: 8] = read_byte(base + k);   // unused lanes stay 0
                vif.rid    <= ar.id;                 // echo the widened ID exactly
                vif.rdata  <= word;
                vif.rresp  <= resp;
                vif.rlast  <= (i == ar.len);
                vif.rvalid <= 1'b1;
                do @(vif.cb); while (!vif.cb.rready); // R handshake for beat i
            end
            vif.rvalid <= 1'b0;
            vif.rlast  <= 1'b0;
        end
    endtask

endclass : axi_sub_driver
