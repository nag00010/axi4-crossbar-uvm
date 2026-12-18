// axi_single_seq.sv
// Sends ONE transaction with the fields the test chooses (directed stimulus).
// The fields not set here (data, strobes, lock/cache/prot/qos) are still randomized,
// within the normal constraints. allow_unmapped is switched on, so the test may pick ANY address.
// After start() returns, 'item' holds the finished transaction (resp[], read data).
//
//   axi_single_seq s = axi_single_seq::type_id::create("s");
//   s.dir = axi_seq_item::WRITE; s.addr = 32'h0001_0000; s.len = 3;
//   s.start(env.mgr_agent[0].sequencer);

class axi_single_seq extends uvm_sequence #(axi_seq_item);
    `uvm_object_utils(axi_single_seq)

    axi_seq_item::dir_e   dir   = axi_seq_item::WRITE;
    bit [31:0]            addr  = 32'h0;
    bit [7:0]             len   = 8'd0;
    bit [2:0]             size  = 3'd2;
    axi_seq_item::burst_e burst = axi_seq_item::INCR;
    bit [3:0]             id    = 4'h0;

    axi_seq_item item;      // the transaction that was sent (filled in by the driver)

    function new(string name = "axi_single_seq");
        super.new(name);
    endfunction

    task body();
        item = axi_seq_item::type_id::create("item");
        item.allow_unmapped = 1;                    // directed: any address is allowed
        start_item(item);
        if (!item.randomize() with { dir   == local::dir;   addr  == local::addr; len == local::len;
                                     size  == local::size;  burst == local::burst;
                                     id    == {1'b0, local::id}; })
            `uvm_fatal("RAND", $sformatf("axi_single_seq: fields not legal (addr=%08h len=%0d size=%0d)", addr, len, size))
        finish_item(item);
    endtask

endclass : axi_single_seq
