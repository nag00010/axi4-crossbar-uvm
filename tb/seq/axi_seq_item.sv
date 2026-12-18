// axi_seq_item.sv
// One complete AXI4 transaction (a read or a write burst) for the 2x2 crossbar testbench.
//
// Who uses it:
//   - sequences    : randomize it (fields marked rand) to create stimulus for a manager
//   - manager driver: turns it into AW/W/B or AR/R handshakes
//   - monitors     : build the same kind of object from what they observe on a port, filling in
//                    the "observed" fields (resp[], read data, IDs, times)
//   - scoreboard   : compares items seen on the manager side with items seen on the subordinate side
//
// Widths: 32-bit address, 32-bit data (4 byte lanes), 5-bit ID (the subordinate-side width, also used on the manager side).

class axi_seq_item extends uvm_sequence_item;

    // ---------------- types ----------------
    typedef enum bit {READ = 1'b0, WRITE = 1'b1} dir_e;
    typedef enum bit [1:0] {FIXED = 2'd0, INCR = 2'd1, WRAP = 2'd2} burst_e;   // 2'd3 is reserved

    // ---------------- address map of configuration A (must match top.sv) ----------------
    localparam bit [31:0] S0_BASE = 32'h0000_0000, S0_LAST = 32'h0000_FFFF;   // subordinate 0
    localparam bit [31:0] S1_BASE = 32'h0002_0000, S1_LAST = 32'h0002_FFFF;   // subordinate 1
    localparam bit [31:0] GAP_BASE = 32'h0001_0000, GAP_LAST = 32'h0001_FFFF; // unmapped hole
    localparam bit [31:0] UP_BASE  = 32'h0003_0000;                           // unmapped from here up

    // ---------------- randomized request fields ----------------
    rand dir_e        dir;        // read or write
    rand bit [4:0]    id;         // transaction ID; manager-side sequences keep id[4] = 0
    rand bit [31:0]   addr;       // start address of the burst
    rand bit [7:0]    len;        // number of beats minus 1 (0..255)
    rand bit [2:0]    size;       // bytes per beat = 2**size (0, 1 or 2 on a 32-bit bus)
    rand burst_e      burst;      // FIXED, INCR or WRAP
    rand bit          lock;       // exclusive-access flag (only passed through by the crossbar)
    rand bit [3:0]    cache;      // memory attributes (passed through)
    rand bit [2:0]    prot;       // protection type (passed through; M_SECURE is off)
    rand bit [3:0]    qos;        // quality of service (passed through)
    rand bit [31:0]   data[];     // WRITE: data per beat (randomized). READ: filled in by monitors.
    rand bit [3:0]    strb[];     // WRITE: byte strobes per beat (made legal in post_randomize)
    rand int          aw_w_offset;// WRITE: cycles from the AW handshake to the first W beat
                                  //   (negative = data sent before the address)

    // ---------------- control knobs (not random; set by a sequence or test) ----------------
    bit allow_unmapped = 1'b0;    // 0 = only mapped addresses (default, avoids the decode-error
                                  //     lock-up bug); 1 = ~10% unmapped addresses (decode-error tests)
    int unsigned full_strb_pct = 75;  // % of write beats that write ALL their allowed byte lanes;
                                  //     the rest get a random subset (sparse or even empty).
                                  //     Set to 0 for a strobe-stress test, 100 for full beats only.

    // ---------------- observed fields (filled in by monitors, never randomized) ----------------
    bit [1:0]  resp[];            // WRITE: 1 entry (BRESP). READ: 1 entry per beat (RRESP).
    int        src_mgr = -1;      // manager port the transaction came from (0/1)
    int        dst_sub = -1;      // subordinate port it went to (0/1), -1 = none (decode error)
    time       t_addr;            // time of the address handshake on the manager side
    time       t_sub;             // time of the address handshake on the subordinate side
    time       t_resp;            // time of the B handshake / last R beat on the manager side
    time       t_awvalid;         // WRITE: time AWVALID was first raised for this request
    time       t_wfirst;          // WRITE: time WVALID was first raised for the first beat of this burst

    // ---------------- constraints ----------------
    constraint c_id     { id[4] == 1'b0; }                       // manager side has only 4 ID bits
    constraint c_size   { size <= 3'd2; }                        // beat never wider than 32 bits
    constraint c_len    { (burst == FIXED) -> len <= 15;         // FIXED: 1 to 16 beats
                          (burst == WRAP)  -> len inside {1, 3, 7, 15}; }   // WRAP: 2, 4, 8 or 16 beats
    constraint c_len_dist { len dist { 0 :/ 25, [1:15] :/ 55, [16:255] :/ 20 }; } // mostly short bursts
    constraint c_wrap   { (burst == WRAP) -> (addr % (32'd1 << size)) == 0; }       // WRAP starts aligned
    constraint c_4kb    { (burst == INCR) -> (addr[11:0] + ((32'(len) + 1) << size)) <= 32'd4096; }
                                                                  // INCR must not cross a 4 KB boundary
    constraint c_data   { (dir == WRITE) -> (data.size() == len + 1 && strb.size() == len + 1);
                          (dir == READ)  -> (data.size() == 0      && strb.size() == 0); }
    constraint c_awoff  { soft aw_w_offset == 0; aw_w_offset inside {[-3:3]}; }  // tests may override
    // Address distribution: 45% / 45% to the two subordinates, 10% unmapped when allowed.
    // ":/" spreads each weight over the whole range, so each RANGE gets that share.
    constraint c_addr   {
        if (allow_unmapped)
            addr dist { [S0_BASE:S0_LAST] :/ 45, [S1_BASE:S1_LAST] :/ 45,
                        [GAP_BASE:GAP_LAST] :/ 5, [UP_BASE:32'hFFFF_FFFF] :/ 5 };
        else
            addr inside { [S0_BASE:S0_LAST], [S1_BASE:S1_LAST] };
    }
    // Because both regions are 64 KB and 64 KB-aligned, every region boundary is also a 4 KB
    // boundary, so c_4kb already guarantees that a burst never crosses from one region into another.

    // ---------------- factory registration and field automation ----------------
    `uvm_object_utils_begin(axi_seq_item)
        `uvm_field_enum      (dir_e,   dir,   UVM_ALL_ON)
        `uvm_field_int       (id,             UVM_ALL_ON | UVM_HEX)
        `uvm_field_int       (addr,           UVM_ALL_ON | UVM_HEX)
        `uvm_field_int       (len,            UVM_ALL_ON | UVM_DEC)
        `uvm_field_int       (size,           UVM_ALL_ON | UVM_DEC)
        `uvm_field_enum      (burst_e, burst, UVM_ALL_ON)
        `uvm_field_int       (lock,           UVM_ALL_ON)
        `uvm_field_int       (cache,          UVM_ALL_ON)
        `uvm_field_int       (prot,           UVM_ALL_ON)
        `uvm_field_int       (qos,            UVM_ALL_ON)
        `uvm_field_array_int (data,           UVM_ALL_ON | UVM_HEX)
        `uvm_field_array_int (strb,           UVM_ALL_ON | UVM_BIN)
        `uvm_field_array_int (resp,           UVM_ALL_ON)
        // bookkeeping: copied, but not compared (two monitors see the same transaction at
        // different times and on different ports)
        `uvm_field_int       (aw_w_offset,    UVM_ALL_ON | UVM_NOCOMPARE | UVM_DEC)
        `uvm_field_int       (src_mgr,        UVM_ALL_ON | UVM_NOCOMPARE | UVM_DEC)
        `uvm_field_int       (dst_sub,        UVM_ALL_ON | UVM_NOCOMPARE | UVM_DEC)
        `uvm_field_int       (t_addr,         UVM_ALL_ON | UVM_NOCOMPARE | UVM_NOPRINT)
        `uvm_field_int       (t_sub,          UVM_ALL_ON | UVM_NOCOMPARE | UVM_NOPRINT)
        `uvm_field_int       (t_resp,         UVM_ALL_ON | UVM_NOCOMPARE | UVM_NOPRINT)
        `uvm_field_int       (t_awvalid,      UVM_ALL_ON | UVM_NOCOMPARE | UVM_NOPRINT)
        `uvm_field_int       (t_wfirst,       UVM_ALL_ON | UVM_NOCOMPARE | UVM_NOPRINT)
    `uvm_object_utils_end

    function new(string name = "axi_seq_item");
        super.new(name);
    endfunction

    // ---------------- helper functions ----------------
    // Address of beat i of this burst (AXI rules):
    //   FIXED: every beat uses the start address
    //   INCR : beat 0 = start address, later beats = aligned start + i * bytes-per-beat
    //   WRAP : like INCR but wraps inside an aligned block of (bytes-per-beat * beats) bytes
    function bit [31:0] beat_addr(int i);
        bit [31:0] nb    = 32'd1 << size;          // bytes per beat
        bit [31:0] total = nb * (32'(len) + 1);    // bytes in the whole burst
        bit [31:0] lower;
        case (burst)
            FIXED:   return addr;
            INCR:    return (i == 0) ? addr : ((addr & ~(nb - 1)) + i * nb);
            default: begin                         // WRAP (start is aligned to the beat size)
                lower = addr & ~(total - 1);
                return lower + (((addr - lower) + i * nb) % total);
            end
        endcase
    endfunction

    // Byte lanes that beat i may use (bit k = lane k = WDATA[8k+7:8k]).
    // Lane of a byte = address mod 4. A beat covers the lanes from its own address up to the end
    // of its size-aligned block, e.g. size 1 at 0x6 -> lanes 2,3 (4'b1100); size 2 at 0x103 -> lane 3.
    function bit [3:0] lane_mask(int i);
        bit [31:0] a  = beat_addr(i);
        bit [31:0] nb = 32'd1 << size;
        int lo = a % 4;
        int hi = ((a & ~(nb - 1)) % 4) + nb - 1;
        lane_mask = '0;
        for (int l = lo; l <= hi; l++) lane_mask[l] = 1'b1;
    endfunction

    // After randomization, make every strobe legal and set the strobe mix:
    //   - lanes the beat does NOT use are always cleared (AXI requires them to be 0);
    //   - with probability full_strb_pct the beat writes ALL its allowed lanes;
    //   - otherwise it keeps a random subset of them (sparse, or occasionally none at all).
    // A strobe of 0 on an allowed lane is legal: that byte is simply not written.
    function void post_randomize();
        foreach (strb[i]) begin
            if ($urandom_range(99) < full_strb_pct) strb[i] = lane_mask(i);
            else                                    strb[i] &= lane_mask(i);
        end
    endfunction

    // Which subordinate the address belongs to in configuration A (-1 = unmapped -> DECERR).
    // Used by the scoreboard to predict the routing.
    function int expected_sub();
        if (addr >= S0_BASE && addr <= S0_LAST) return 0;
        if (addr >= S1_BASE && addr <= S1_LAST) return 1;
        return -1;
    endfunction

    // One-line summary for log messages, e.g. "WRITE id=3 addr=0x00020010 len=3 size=2 INCR"
    function string convert2string();
        return $sformatf("%s id=%0h addr=0x%08h len=%0d size=%0d %s mgr=%0d sub=%0d",
                         dir.name(), id, addr, len, size, burst.name(), src_mgr, dst_sub);
    endfunction

endclass : axi_seq_item
