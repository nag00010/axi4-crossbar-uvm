// axi_scoreboard.sv
// Routing-aware, pass-through scoreboard for the 2x2 crossbar.
//
// The crossbar stores no data - it only routes it. So the check is: what a MANAGER saw must match,
// field for field, what the SUBORDINATE it was routed to saw.
//
// Inputs (analysis ports of the monitors):
//   write_mgr(): finished transactions seen on a manager-side port   (src_mgr = 0/1)
//   write_sub(): finished transactions seen on a subordinate-side port (dst_sub = 0/1)
// A subordinate-side transaction always finishes BEFORE the manager-side one (B and R travel back
// through the crossbar after the subordinate sends them), so when a manager item arrives its
// partner is already stored here.
//
// For every manager-side transaction:
//   1. predict the destination from the address (axi_seq_item::expected_sub(): 0, 1, or -1)
//   2. -1 (unmapped): every response must be DECERR (read data 0), and no subordinate copy exists
//   3. 0/1: take the OLDEST stored subordinate copy at that port with the same direction and the
//      WIDENED ID {src_mgr, id[3:0]}; it must exist (else: missing, or misrouted to the other port),
//      and all other fields must be identical (address, burst fields, lock/cache/prot/qos, write
//      data + strobes, read data, responses).
// End of test: no subordinate copy may be left unmatched, and at least one transaction must have
// been checked.

`uvm_analysis_imp_decl(_mgr)
`uvm_analysis_imp_decl(_sub)

class axi_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(axi_scoreboard)

    uvm_analysis_imp_mgr #(axi_seq_item, axi_scoreboard) mgr_imp;
    uvm_analysis_imp_sub #(axi_seq_item, axi_scoreboard) sub_imp;

    // Subordinate-side transactions waiting for their manager-side partner.
    // Key = "<sub port>/<W|R>/<widened id>", value = queue (oldest first).
    axi_seq_item pending [string][$];

    // statistics: [manager][subordinate or 2 = decode error][0 = write, 1 = read]
    int unsigned n_ok [2][3][2];
    int unsigned n_err;

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        mgr_imp = new("mgr_imp", this);
        sub_imp = new("sub_imp", this);
    endfunction

    function string key(int sub, axi_seq_item t, bit [4:0] id);
        return $sformatf("%0d/%s/%02h", sub, (t.dir == axi_seq_item::WRITE) ? "W" : "R", id);
    endfunction

    // ---------------- subordinate side: store ----------------
    function void write_sub(axi_seq_item t);
        pending[key(t.dst_sub, t, t.id)].push_back(t);
    endfunction

    // ---------------- manager side: predict and compare ----------------
    function void write_mgr(axi_seq_item t);
        int          exp_sub = t.expected_sub();
        int          d       = (t.dir == axi_seq_item::WRITE) ? 0 : 1;
        bit [4:0]    wid     = {t.src_mgr[0], t.id[3:0]};      // ID expected at the subordinate
        string       k;
        axi_seq_item s, s_norm;

        // ---- unmapped address: the crossbar must answer DECERR itself ----
        if (exp_sub < 0) begin
            bit bad = 0;
            foreach (t.resp[i]) if (t.resp[i] != 2'b11) bad = 1;
            if (t.dir == axi_seq_item::READ) foreach (t.data[i]) if (t.data[i] != '0) bad = 1;
            if (bad) error(t, "unmapped address, but the response is not DECERR (or read data is not 0)");
            else     n_ok[t.src_mgr][2][d]++;
            for (int j = 0; j < 2; j++)                          // must not reach any subordinate
                if (pending.exists(key(j, t, wid)) && pending[key(j, t, wid)].size() > 0)
                    error(t, $sformatf("unmapped address, but a transaction with this ID reached subordinate %0d", j));
            return;
        end

        // ---- mapped address: find the copy at the predicted subordinate ----
        k = key(exp_sub, t, wid);
        if (!pending.exists(k) || pending[k].size() == 0) begin
            k = key(1 - exp_sub, t, wid);
            if (pending.exists(k) && pending[k].size() > 0) begin
                error(t, $sformatf("MISROUTED: expected at subordinate %0d, seen at subordinate %0d", exp_sub, 1 - exp_sub));
                void'(pending[k].pop_front());   // consume it: one bug = one error (not again in check_phase)
            end
            else
                error(t, $sformatf("never seen at subordinate %0d (expected widened ID %02h)", exp_sub, wid));
            return;
        end
        s = pending[k].pop_front();

        // compare everything except the bookkeeping fields (UVM_NOCOMPARE) and the extra ID bit
        $cast(s_norm, s.clone());
        s_norm.id[4] = 1'b0;
        if (!t.compare(s_norm)) begin
            error(t, "fields differ between the manager side and the subordinate side");
            `uvm_info("SB", {"manager side:\n", t.sprint(), "subordinate side:\n", s.sprint()}, UVM_NONE)
            return;
        end
        n_ok[t.src_mgr][exp_sub][d]++;
        `uvm_info("SB", $sformatf("OK  mgr%0d -> sub%0d  %s", t.src_mgr, exp_sub, t.convert2string()), UVM_HIGH)
    endfunction

    function void error(axi_seq_item t, string msg);
        n_err++;
        `uvm_error("SB", {msg, ": ", t.convert2string()})
    endfunction

    // ---------------- end of test ----------------
    function void check_phase(uvm_phase phase);
        int total = 0;
        foreach (pending[k]) foreach (pending[k][i]) begin
            n_err++;
            `uvm_error("SB", {"subordinate-side transaction with no manager-side partner (", k, "): ",
                              pending[k][i].convert2string()})
        end
        foreach (n_ok[m, s, d]) total += n_ok[m][s][d];
        if (total == 0) `uvm_error("SB", "no transaction was checked - the test did not exercise the DUT")
    endfunction

    function void report_phase(uvm_phase phase);
        string tbl = "\n                        writes  reads\n";
        for (int m = 0; m < 2; m++) begin
            for (int s = 0; s < 2; s++)
                tbl = {tbl, $sformatf("  manager %0d -> sub %0d   %6d %6d\n", m, s, n_ok[m][s][0], n_ok[m][s][1])};
            tbl = {tbl, $sformatf("  manager %0d -> DECERR  %6d %6d\n", m, n_ok[m][2][0], n_ok[m][2][1])};
        end
        tbl = {tbl, $sformatf("  scoreboard errors: %0d", n_err)};
        `uvm_info("SB", {"checked transactions:", tbl}, UVM_NONE)
    endfunction

endclass : axi_scoreboard
