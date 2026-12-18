// axi_boundary_test.sv
// Boundary test: the edges of every address range must decode correctly.
// The decoder compares addr >> 16 with base >> 16 (M_ADDR_WIDTH = 16). Random addresses almost
// never land on an edge, so a wrong region width or base would go unnoticed there.
//
// Phase 1 - mapped edges. BOTH managers (each has its own write AND read decoder: 4 decoders),
// write then read at:
//     first word, last word, last byte, and a 4-beat burst ending exactly at the last byte
//     of subordinate 0 (0x0000_xxxx) and subordinate 1 (0x0002_xxxx)
//     -> 8 addresses x write/read x 2 managers = 32 transactions, all must route correctly
// Phase 2 - unmapped edges. Because of the decode-error lock-up (see the README) every decoder can take
// only ONE decode error, so each of the 4 decoders gets exactly one of the 4 unmapped edges:
//     mgr0 write 0x0001_0000 (gap, first)    mgr0 read 0x0001_FFFC (gap, last)
//     mgr1 write 0x0003_0000 (above S1)      mgr1 read 0xFFFF_FFFC (top of the address space)
//     -> each must return DECERR and reach no subordinate. No access follows on those decoders,
//        so the lock-up does not stop the test.
//
// Checking is automatic: the scoreboard predicts the destination of every transaction from its
// address (expected_sub) and reports misrouting / wrong DECERR. Expected scoreboard table:
//     manager m -> sub 0: 4 W 4 R,  -> sub 1: 4 W 4 R,  -> DECERR: 1 W 1 R   (for m = 0 and 1)
// Expected side effect: the two unmapped WRITES may also trip assertion A10 (BVALID before WLAST,
// early DECERR response, see the README) - that is a known DUT bug, not a routing failure.
// Run: ./run.csh run axi_boundary_test <seed>

class axi_boundary_test extends axi_base_test;
    `uvm_component_utils(axi_boundary_test)

    typedef struct { bit [31:0] addr; bit [7:0] len; bit [2:0] size; string what; } edge_t;

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task run_stimulus();
        axi_seq_item t;
        edge_t mapped[$] = '{
            '{32'h0000_0000, 8'd0, 3'd2, "S0 first word"},
            '{32'h0000_FFFC, 8'd0, 3'd2, "S0 last word"},
            '{32'h0000_FFFF, 8'd0, 3'd0, "S0 last byte"},
            '{32'h0000_FFF0, 8'd3, 3'd2, "S0 4-beat burst ending at 0x0000_FFFF"},
            '{32'h0002_0000, 8'd0, 3'd2, "S1 first word"},
            '{32'h0002_FFFC, 8'd0, 3'd2, "S1 last word"},
            '{32'h0002_FFFF, 8'd0, 3'd0, "S1 last byte"},
            '{32'h0002_FFF0, 8'd3, 3'd2, "S1 4-beat burst ending at 0x0002_FFFF"}
        };

        `uvm_info("BOUNDARY", "==== Phase 1: mapped edges, both managers, write + read ====", UVM_NONE)
        for (int m = 0; m < 2; m++)
            foreach (mapped[i]) begin
                `uvm_info("BOUNDARY", $sformatf("mgr%0d  %08h  %s", m, mapped[i].addr, mapped[i].what), UVM_LOW)
                send(m, axi_seq_item::WRITE, mapped[i].addr, mapped[i].len, 4'(i), t, mapped[i].size);
                send(m, axi_seq_item::READ,  mapped[i].addr, mapped[i].len, 4'(i), t, mapped[i].size);
            end

        // +SWAP gives the gap addresses to manager 1 and the upper ones to manager 0, so that one
        // run with and one without +SWAP together cover every manager x unmapped-range x
        // direction bin of cg_addr.x_mgr_target_dir (each decoder still sees only ONE decode error).
        `uvm_info("BOUNDARY", "==== Phase 2: unmapped edges, ONE per decoder (lock-up bug) ====", UVM_NONE)
        if (!$test$plusargs("SWAP")) begin
            send(0, axi_seq_item::WRITE, 32'h0001_0000, 8'd0, 4'hA, t);   // mgr0 write decoder: gap
            send(0, axi_seq_item::READ,  32'h0001_FFFC, 8'd0, 4'hB, t);   // mgr0 read  decoder: gap
            send(1, axi_seq_item::WRITE, 32'h0003_0000, 8'd0, 4'hC, t);   // mgr1 write decoder: upper
            send(1, axi_seq_item::READ,  32'hFFFF_FFFC, 8'd0, 4'hD, t);   // mgr1 read  decoder: upper
        end else begin
            send(0, axi_seq_item::WRITE, 32'h0003_0000, 8'd0, 4'hA, t);   // mgr0 write decoder: upper
            send(0, axi_seq_item::READ,  32'hFFFF_FFFC, 8'd0, 4'hB, t);   // mgr0 read  decoder: upper
            send(1, axi_seq_item::WRITE, 32'h0001_0000, 8'd0, 4'hC, t);   // mgr1 write decoder: gap
            send(1, axi_seq_item::READ,  32'h0001_FFFC, 8'd0, 4'hD, t);   // mgr1 read  decoder: gap
        end
        `uvm_info("BOUNDARY", "all edges sent - see the scoreboard table for the routing result", UVM_NONE)
    endtask

endclass : axi_boundary_test
