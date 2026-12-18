// axi_coverage.sv
// Functional coverage collector.
// A uvm_subscriber: its analysis_export is connected to the two MANAGER-side agents' 'ap', so it
// receives every finished transaction as the managers saw it (src_mgr = 0/1, original 4-bit ID,
// responses as returned to the manager). write() samples the covergroups.
//
// Covergroups implemented here (all sampled from monitor transactions):
//   cg_addr    - direction, manager, target region, the 8 region-boundary addresses, and the cross
//                manager x target x direction
//   cg_burst   - burst type, length bins, WRAP lengths, size, alignment, burst x length
//   cg_wdata   - per WRITE BEAT: strobe pattern and beat position
//   cg_resp    - response code (last R beat / B) x direction
//   cg_wtiming - the manager presents its first W beat before / in the same cycle as / after its
//                AW (first WVALID vs first AWVALID).
//                Note: measured on VALID, not on the handshakes - the crossbar never ACCEPTS a W
//                beat before it has accepted the AW, so handshake timing could never show "W first".
// Further covergroups that would need several transactions in flight per manager (cg_order,
// cg_limits, cg_arb, cg_concurrency, cg_ready_delay) are not implemented: they depend on the
// outstanding-transaction driver (future work).
//
// Results are written to simv.vdb with the code coverage; read them with urg (groups.txt).

class axi_coverage extends uvm_subscriber #(axi_seq_item);
    `uvm_component_utils(axi_coverage)

    axi_seq_item item;       // the transaction being sampled (covergroups read its fields)
    int          beat;       // cg_wdata: beat number, and number of beats in the burst
    int          nbeats;
    bit [3:0]    strb;       // cg_wdata: strobe of this beat
    bit [1:0]    last_resp;  // cg_resp : B response, or the response of the LAST R beat
    int          wtiming;    // cg_wtiming: -1 W first, 0 same cycle, +1 AW first

    // ---------------- address decode / routing ----------------
    covergroup cg_addr;
        option.per_instance = 1;
        cp_dir : coverpoint item.dir { bins read = {axi_seq_item::READ}; bins write = {axi_seq_item::WRITE}; }
        cp_mgr : coverpoint item.src_mgr { bins m0 = {0}; bins m1 = {1}; }
        cp_target : coverpoint item.addr {
            bins sub0  = {[32'h0000_0000 : 32'h0000_FFFF]};
            bins gap   = {[32'h0001_0000 : 32'h0001_FFFF]};   // unmapped hole between the regions
            bins sub1  = {[32'h0002_0000 : 32'h0002_FFFF]};
            bins upper = {[32'h0003_0000 : 32'hFFFF_FFFF]};   // unmapped, above subordinate 1
        }
        cp_boundary : coverpoint item.addr {                     // first/last word of each range
            bins s0_first  = {32'h0000_0000};  bins s0_last  = {32'h0000_FFFC};
            bins gap_first = {32'h0001_0000};  bins gap_last = {32'h0001_FFFC};
            bins s1_first  = {32'h0002_0000};  bins s1_last  = {32'h0002_FFFC};
            bins up_first  = {32'h0003_0000};  bins up_last  = {32'hFFFF_FFFC};
        }
        x_mgr_target_dir : cross cp_mgr, cp_target, cp_dir;   // 2 x 4 x 2 = 16 bins
    endgroup

    // ---------------- burst types and transfer fields ----------------
    covergroup cg_burst;
        option.per_instance = 1;
        cp_burst : coverpoint item.burst { bins fixed = {axi_seq_item::FIXED};
                                        bins incr  = {axi_seq_item::INCR};
                                        bins wrap  = {axi_seq_item::WRAP}; }
        cp_len : coverpoint item.len {                           // AxLEN = beats - 1
            bins one      = {0};
            bins b2_15    = {[1:14]};
            bins b16      = {15};
            bins b17_255  = {[16:254]};
            bins b256     = {255};
        }
        cp_wrap_len : coverpoint item.len iff (item.burst == axi_seq_item::WRAP) {
            bins w2 = {1}; bins w4 = {3}; bins w8 = {7}; bins w16 = {15};
        }
        cp_size : coverpoint item.size { bins byte1 = {0}; bins byte2 = {1}; bins byte4 = {2}; }
        cp_align : coverpoint ((item.addr & ((32'd1 << item.size) - 1)) == 0) iff (item.burst != axi_seq_item::WRAP) {
            bins aligned = {1}; bins unaligned = {0};
        }
        // INCR x all 5 lengths, FIXED x {1, 2-15, 16}; WRAP lengths are covered by cp_wrap_len
        x_burst_len : cross cp_burst, cp_len {
            ignore_bins wrap_any   = binsof(cp_burst.wrap);
            ignore_bins fixed_long = binsof(cp_burst.fixed) && (binsof(cp_len.b17_255) || binsof(cp_len.b256));
        }
    endgroup

    // ---------------- write data beats ----------------
    covergroup cg_wdata;
        option.per_instance = 1;
        cp_strb : coverpoint strb {
            bins all   = {4'hF};
            bins one   = {4'h1, 4'h2, 4'h4, 4'h8};
            bins two   = {4'h3, 4'h5, 4'h6, 4'h9, 4'hA, 4'hC};
            bins other = {4'h7, 4'hB, 4'hD, 4'hE};             // three bytes: sparse pattern
            bins none  = {4'h0};
        }
        cp_beat : coverpoint ((nbeats == 1) ? 3 : (beat == 0) ? 0 : (beat == nbeats - 1) ? 2 : 1) {
            bins first = {0}; bins middle = {1}; bins last = {2}; bins only = {3};
        }
    endgroup

    // ---------------- responses ----------------
    covergroup cg_resp;
        option.per_instance = 1;
        cp_resp : coverpoint last_resp { bins okay = {2'b00}; bins slverr = {2'b10}; bins decerr = {2'b11}; }
        cp_dir  : coverpoint item.dir { bins read = {axi_seq_item::READ}; bins write = {axi_seq_item::WRITE}; }
        x_resp_dir : cross cp_resp, cp_dir;                   // 6 bins
    endgroup

    // ---------------- W timing relative to AW ----------------
    covergroup cg_wtiming;   // -1 / 0 / +1 from write(): WVALID first, same cycle, AWVALID first
        option.per_instance = 1;
        cp_w_vs_aw : coverpoint wtiming { bins w_before = {-1}; bins same_cycle = {0}; bins w_after = {1}; }
    endgroup

    function new(string name, uvm_component parent);
        super.new(name, parent);
        cg_addr    = new();
        cg_burst   = new();
        cg_wdata   = new();
        cg_resp    = new();
        cg_wtiming = new();
    endfunction

    // Called for every finished manager-side transaction. The argument must be called 't', like
    // in uvm_subscriber::write(T t) - an override should keep the base class argument names.
    function void write(axi_seq_item t);
        item = t;
        cg_addr.sample();
        cg_burst.sample();

        last_resp = item.resp[item.resp.size() - 1];
        cg_resp.sample();

        if (item.dir == axi_seq_item::WRITE) begin
            nbeats = item.strb.size();
            foreach (item.strb[i]) begin
                beat = i;
                strb = item.strb[i];
                cg_wdata.sample();
            end
            // compare when the manager FIRST PRESENTED the data and the address (VALID rise)
            wtiming = (item.t_wfirst < item.t_awvalid) ? -1 : (item.t_wfirst == item.t_awvalid) ? 0 : 1;
            cg_wtiming.sample();
        end
    endfunction

    function void report_phase(uvm_phase phase);
        `uvm_info("COV", $sformatf({"functional coverage of this run: cg_addr %0.1f%%  cg_burst %0.1f%%  ",
                                    "cg_wdata %0.1f%%  cg_resp %0.1f%%  cg_wtiming %0.1f%%"},
                                   cg_addr.get_inst_coverage(), cg_burst.get_inst_coverage(),
                                   cg_wdata.get_inst_coverage(), cg_resp.get_inst_coverage(),
                                   cg_wtiming.get_inst_coverage()), UVM_NONE)
    endfunction

endclass : axi_coverage
