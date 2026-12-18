// axi_rand_seq.sv
// Generic random sequence for ONE manager: n_items fully random transactions (reads and writes,
// all burst types, all lengths/sizes, random IDs and attributes), using the constraints of
// axi_seq_item. No checking here - the scoreboard checks every transaction.
//
// Knobs (set by the test before start()):
//   n_items         number of transactions
//   target_sub      -1 = any mapped subordinate, 0 / 1 = only that subordinate
//   allow_unmapped  1 = also generate addresses outside the map (DECERR) - see the decode-error lock-up in the README
//   vary_aw_w       1 = random W timing: first W beat up to 3 cycles before / after the AW
//                       (turns off the item's default c_awoff, which keeps them together)
//   long_bias       1 = replace the default length mix by one that also hits the rare edge
//                       lengths often: exactly 16 beats and exactly 256 beats (coverage closure)
//
// Used by axi_routing_test, axi_cov_test and axi_unmapped_test.

class axi_rand_seq extends uvm_sequence #(axi_seq_item);
    `uvm_object_utils(axi_rand_seq)

    int unsigned n_items        = 50;
    int          target_sub     = -1;
    bit          allow_unmapped = 0;
    bit          vary_aw_w      = 0;
    bit          long_bias      = 0;

    int unsigned n_wr, n_rd;          // what was actually sent (for the log)

    function new(string name = "axi_rand_seq");
        super.new(name);
    endfunction

    task body();
        repeat (n_items) begin
            axi_seq_item t = axi_seq_item::type_id::create("t");
            t.allow_unmapped = allow_unmapped;          // knob read by the c_addr constraint
            if (vary_aw_w) t.c_awoff.constraint_mode(0);       // drop "soft aw_w_offset == 0"
            if (long_bias) t.c_len_dist.constraint_mode(0);    // drop the default length mix
            start_item(t);
            // 'local::' = the sequence's variable, not a field of the item
            if (!t.randomize() with {
                    local::target_sub == 0 -> addr inside {[S0_BASE:S0_LAST]};
                    local::target_sub == 1 -> addr inside {[S1_BASE:S1_LAST]};
                    local::vary_aw_w -> aw_w_offset inside {[-3:3]};
                    local::long_bias -> len dist { 0 :/ 10, [1:14] :/ 25, 15 :/ 15,
                                                   [16:254] :/ 25, 255 :/ 25 };
                })
                `uvm_fatal("RAND", "axi_rand_seq: randomize failed")
            finish_item(t);                              // returns when the transaction is complete
            if (t.dir == axi_seq_item::WRITE) n_wr++; else n_rd++;
        end
        `uvm_info("RANDSEQ", $sformatf("%s finished: %0d writes, %0d reads", get_full_name(), n_wr, n_rd), UVM_LOW)
    endtask

endclass : axi_rand_seq
