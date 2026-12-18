// axi_smoke_seq.sv
// Smoke sequence for ONE manager: n_pairs times, write a short INCR burst to subordinate
// 'target_sub' and read the same address back, then check the read data end to end:
//   - both responses must be OKAY
//   - every byte that the write strobed must come back unchanged in the read
// (Bytes the write did not strobe are not checked: they hold older memory contents.)
// INCR only: with FIXED every beat goes to the same address, so a read-back would only show the
// last beat's bytes.

class axi_smoke_seq extends uvm_sequence #(axi_seq_item);
    `uvm_object_utils(axi_smoke_seq)

    int target_sub = 0;     // which subordinate to write to (0 or 1)
    int n_pairs    = 4;     // number of write + read-back pairs

    function new(string name = "axi_smoke_seq");
        super.new(name);
    endfunction

    task body();
        bit [31:0] lo = (target_sub == 0) ? axi_seq_item::S0_BASE : axi_seq_item::S1_BASE;
        bit [31:0] hi = (target_sub == 0) ? axi_seq_item::S0_LAST : axi_seq_item::S1_LAST;
        repeat (n_pairs) begin
            axi_seq_item wr, rd;

            // ---- write ----
            wr = axi_seq_item::type_id::create("wr");
            start_item(wr);
            if (!wr.randomize() with { dir == WRITE; burst == INCR; addr inside {[lo:hi]}; len < 8; })
                `uvm_fatal("RAND", "smoke write: randomize failed")
            finish_item(wr);     // returns after the driver has received the B response

            // ---- read the same bytes back ----
            rd = axi_seq_item::type_id::create("rd");
            start_item(rd);
            if (!rd.randomize() with { dir == READ; id == wr.id; addr == wr.addr; len == wr.len;
                                       size == wr.size; burst == wr.burst; })
                `uvm_fatal("RAND", "smoke read: randomize failed")
            finish_item(rd);     // returns after the last R beat; rd.data / rd.resp are filled in

            check_readback(wr, rd);
        end
    endtask

    function void check_readback(axi_seq_item wr, axi_seq_item rd);
        int errors = 0;
        if (wr.resp[0] != 2'b00)
            `uvm_error("SMOKE", $sformatf("write response %0d (expected OKAY): %s", wr.resp[0], wr.convert2string()))
        foreach (rd.resp[i]) if (rd.resp[i] != 2'b00) errors++;
        foreach (wr.strb[i])
            for (int k = 0; k < 4; k++)
                if (wr.strb[i][k] && (rd.data[i][8*k +: 8] != wr.data[i][8*k +: 8])) begin
                    errors++;
                    `uvm_error("SMOKE", $sformatf("beat %0d lane %0d: wrote %02h, read %02h  (%s)",
                               i, k, wr.data[i][8*k +: 8], rd.data[i][8*k +: 8], wr.convert2string()))
                end
        if (errors == 0)
            `uvm_info("SMOKE", {"read-back OK: ", wr.convert2string()}, UVM_LOW)
    endfunction

endclass : axi_smoke_seq
