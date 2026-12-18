/*

Copyright (c) 2018 Alex Forencich

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

*/

// Language: Verilog 2001

`resetall
`timescale 1ns / 1ps
`default_nettype none

/*
 * AXI4 crossbar - ADDRESS DECODER AND ADMISSION CONTROL
 *
 * One copy per manager port, and separately for writes (in axi_crossbar_wr) and reads (in
 * axi_crossbar_rd). It sits between the manager's AW (or AR) channel and the crossbar logic and:
 *   1. DECODES the start address: which subordinate (and region) owns it, or "decode error".
 *   2. ADMITS or HOLDS the request: holds AxREADY low while the S_ACCEPT limit is reached, or
 *      while the ID rules of S_THREADS would be broken (see "thread tracking" below).
 *   3. Hands the request on: address valid toward the chosen subordinate, plus a "write command"
 *      (where the W data goes) and/or a "reply command" (send a DECERR response).
 *   4. Counts completions (s_cpl_*) to release the limits again.
 *
 * It handles ONE request at a time: AxREADY is given to the manager only after the request has
 * been passed on (state machine IDLE -> DECODE -> IDLE), so each address takes a few cycles.
 *
 * !!! BUG FOUND (confirmed in simulation with this RTL, 2x2 configuration):
 *   A decode-error request is NOT counted when it starts (trans_start stays 0 in the decode-error
 *   branch), but its completion IS counted (s_cpl_valid is also raised for the crossbar's own
 *   DECERR response). trans_count_reg therefore goes DOWN once more than it went UP. When it was 0,
 *   it wraps to 31, trans_limit becomes permanently true, and AxREADY is never given again:
 *   ONE write to an unmapped address locked the manager's write port for good. With other
 *   transactions in flight, the count just ends up one too low and wraps later. The read path
 *   reports completions the same way, so reads are expected to behave the same.
 *   -> transactions issued after a decode error on that port never complete.
 */
module axi_crossbar_addr #
(
    // Slave interface index
    // Parameters: mostly the same as in axi_crossbar.v. New ones:
    //   S         = index of the manager port this copy serves (used to look up M_CONNECT bits)
    //   ID_WIDTH  = manager-side ID width (S_ID_WIDTH)
    //   S_THREADS / S_ACCEPT = this manager's single 32-bit value (already unpacked by the caller)
    //   WC_OUTPUT = 1 in the write half (produce a write command for the W logic), 0 in the read half
    parameter S = 0,
    // Number of AXI inputs (slave interfaces)
    parameter S_COUNT = 4,
    // Number of AXI outputs (master interfaces)
    parameter M_COUNT = 4,
    // Width of address bus in bits
    parameter ADDR_WIDTH = 32,
    // ID field width
    parameter ID_WIDTH = 8,
    // Number of concurrent unique IDs
    parameter S_THREADS = 32'd2,
    // Number of concurrent operations
    parameter S_ACCEPT = 32'd16,
    // Number of regions per master interface
    parameter M_REGIONS = 1,
    // Master interface base addresses
    // M_COUNT concatenated fields of M_REGIONS concatenated fields of ADDR_WIDTH bits
    // set to zero for default addressing based on M_ADDR_WIDTH
    parameter M_BASE_ADDR = 0,
    // Master interface address widths
    // M_COUNT concatenated fields of M_REGIONS concatenated fields of 32 bits
    parameter M_ADDR_WIDTH = {M_COUNT{{M_REGIONS{32'd24}}}},
    // Connections between interfaces
    // M_COUNT concatenated fields of S_COUNT bits
    parameter M_CONNECT = {M_COUNT{{S_COUNT{1'b1}}}},
    // Secure master (fail operations based on awprot/arprot)
    // M_COUNT bits
    parameter M_SECURE = {M_COUNT{1'b0}},
    // Enable write command output
    parameter WC_OUTPUT = 0
)
(
    input  wire                       clk,
    input  wire                       rst,

    /*
     * Address input
     */
    // FROM THE MANAGER (after its register slice): the request to decode. aprot is needed for the
    // M_SECURE check; aqos is connected but not used. aready is an OUTPUT because the decoder decides
    // when the request is accepted.
    input  wire [ID_WIDTH-1:0]        s_axi_aid,
    input  wire [ADDR_WIDTH-1:0]      s_axi_aaddr,
    input  wire [2:0]                 s_axi_aprot,
    input  wire [3:0]                 s_axi_aqos,
    input  wire                       s_axi_avalid,
    output wire                       s_axi_aready,

    /*
     * Address output
     */
    // TO THE CROSSBAR: which subordinate (m_select) and region, and "request it now" (m_axi_avalid,
    // held until m_axi_aready comes back from that subordinate's arbiter).
    output wire [3:0]                 m_axi_aregion,
    output wire [$clog2(M_COUNT)-1:0] m_select,
    output wire                       m_axi_avalid,
    input  wire                       m_axi_aready,

    /*
     * Write command output
     */
    // WRITE COMMAND (write half only): tells the W logic where this write's data goes (m_wc_select),
    // or that the data must be dropped (m_wc_decerr). Valid/ready handshake with the W logic.
    output wire [$clog2(M_COUNT)-1:0] m_wc_select,
    output wire                       m_wc_decerr,
    output wire                       m_wc_valid,
    input  wire                       m_wc_ready,

    /*
     * Reply command output
     */
    // REPLY COMMAND: asks the DECERR responder to send a decode-error response. Only raised for
    // decode errors. Valid/ready handshake with the responder.
    output wire                       m_rc_decerr,
    output wire                       m_rc_valid,
    input  wire                       m_rc_ready,

    /*
     * Completion input
     */
    // COMPLETION: pulses when a response finishes toward the manager (B handshake, or last R beat),
    // with its ID. Used to decrease the counters. NOTE: also pulses for DECERR responses (see BUG).
    input  wire [ID_WIDTH-1:0]        s_cpl_id,
    input  wire                       s_cpl_valid
);

// Helper constants. S_INT_THREADS = number of thread slots actually built = min(S_THREADS, S_ACCEPT).
parameter CL_S_COUNT = $clog2(S_COUNT);
parameter CL_M_COUNT = $clog2(M_COUNT);

parameter S_INT_THREADS = S_THREADS > S_ACCEPT ? S_ACCEPT : S_THREADS;
parameter CL_S_INT_THREADS = $clog2(S_INT_THREADS);
parameter CL_S_ACCEPT = $clog2(S_ACCEPT);

// DEFAULT ADDRESS MAP: used only when M_BASE_ADDR = 0. Places the regions one after another
// starting at address 0, each aligned to its own size. (The testbench sets M_BASE_ADDR, so the
// function result is not used.) M_BASE_ADDR_INT = the base addresses actually used.
// default address computation
function [M_COUNT*M_REGIONS*ADDR_WIDTH-1:0] calcBaseAddrs(input [31:0] dummy);
    integer i;
    reg [ADDR_WIDTH-1:0] base;
    reg [ADDR_WIDTH-1:0] width;
    reg [ADDR_WIDTH-1:0] size;
    reg [ADDR_WIDTH-1:0] mask;
    begin
        calcBaseAddrs = {M_COUNT*M_REGIONS*ADDR_WIDTH{1'b0}};
        base = 0;
        for (i = 0; i < M_COUNT*M_REGIONS; i = i + 1) begin
            width = M_ADDR_WIDTH[i*32 +: 32];
            mask = {ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - width);
            size = mask + 1;
            if (width > 0) begin
                if ((base & mask) != 0) begin
                   base = base + size - (base & mask); // align
                end
                calcBaseAddrs[i * ADDR_WIDTH +: ADDR_WIDTH] = base;
                base = base + size; // increment
            end
        end
    end
endfunction

parameter M_BASE_ADDR_INT = M_BASE_ADDR ? M_BASE_ADDR : calcBaseAddrs(0);

integer i, j;

// Configuration checks at the start of simulation (stop on error): at least 1 accept, 1 thread and
// 1 region; S_THREADS is reduced to S_ACCEPT with a warning; region sizes 12..ADDR_WIDTH bits;
// every base address aligned to its region size; no two regions overlap.
// It also PRINTS the address map ("Addressing configuration for ...") - check this line in the
// simulation log to confirm the map is what you intended.
// check configuration
initial begin
    if (S_ACCEPT < 1) begin
        $error("Error: need at least 1 accept (instance %m)");
        $finish;
    end

    if (S_THREADS < 1) begin
        $error("Error: need at least 1 thread (instance %m)");
        $finish;
    end

    if (S_THREADS > S_ACCEPT) begin
        $warning("Warning: requested thread count larger than accept count; limiting thread count to accept count (instance %m)");
    end

    if (M_REGIONS < 1) begin
        $error("Error: need at least 1 region (instance %m)");
        $finish;
    end

    for (i = 0; i < M_COUNT*M_REGIONS; i = i + 1) begin
        if (M_ADDR_WIDTH[i*32 +: 32] && (M_ADDR_WIDTH[i*32 +: 32] < 12 || M_ADDR_WIDTH[i*32 +: 32] > ADDR_WIDTH)) begin
            $error("Error: address width out of range (instance %m)");
            $finish;
        end
    end

    $display("Addressing configuration for axi_crossbar_addr instance %m");
    for (i = 0; i < M_COUNT*M_REGIONS; i = i + 1) begin
        if (M_ADDR_WIDTH[i*32 +: 32]) begin
            $display("%2d (%2d): %x / %02d -- %x-%x",
                i/M_REGIONS, i%M_REGIONS,
                M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH],
                M_ADDR_WIDTH[i*32 +: 32],
                M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] & ({ADDR_WIDTH{1'b1}} << M_ADDR_WIDTH[i*32 +: 32]),
                M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] | ({ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - M_ADDR_WIDTH[i*32 +: 32]))
            );
        end
    end

    for (i = 0; i < M_COUNT*M_REGIONS; i = i + 1) begin
        if ((M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] & (2**M_ADDR_WIDTH[i*32 +: 32]-1)) != 0) begin
            $display("Region not aligned:");
            $display("%2d (%2d): %x / %2d -- %x-%x",
                i/M_REGIONS, i%M_REGIONS,
                M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH],
                M_ADDR_WIDTH[i*32 +: 32],
                M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] & ({ADDR_WIDTH{1'b1}} << M_ADDR_WIDTH[i*32 +: 32]),
                M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] | ({ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - M_ADDR_WIDTH[i*32 +: 32]))
            );
            $error("Error: address range not aligned (instance %m)");
            $finish;
        end
    end

    for (i = 0; i < M_COUNT*M_REGIONS; i = i + 1) begin
        for (j = i+1; j < M_COUNT*M_REGIONS; j = j + 1) begin
            if (M_ADDR_WIDTH[i*32 +: 32] && M_ADDR_WIDTH[j*32 +: 32]) begin
                if (((M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] & ({ADDR_WIDTH{1'b1}} << M_ADDR_WIDTH[i*32 +: 32])) <= (M_BASE_ADDR_INT[j*ADDR_WIDTH +: ADDR_WIDTH] | ({ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - M_ADDR_WIDTH[j*32 +: 32]))))
                        && ((M_BASE_ADDR_INT[j*ADDR_WIDTH +: ADDR_WIDTH] & ({ADDR_WIDTH{1'b1}} << M_ADDR_WIDTH[j*32 +: 32])) <= (M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] | ({ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - M_ADDR_WIDTH[i*32 +: 32]))))) begin
                    $display("Overlapping regions:");
                    $display("%2d (%2d): %x / %2d -- %x-%x",
                        i/M_REGIONS, i%M_REGIONS,
                        M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH],
                        M_ADDR_WIDTH[i*32 +: 32],
                        M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] & ({ADDR_WIDTH{1'b1}} << M_ADDR_WIDTH[i*32 +: 32]),
                        M_BASE_ADDR_INT[i*ADDR_WIDTH +: ADDR_WIDTH] | ({ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - M_ADDR_WIDTH[i*32 +: 32]))
                    );
                    $display("%2d (%2d): %x / %2d -- %x-%x",
                        j/M_REGIONS, j%M_REGIONS,
                        M_BASE_ADDR_INT[j*ADDR_WIDTH +: ADDR_WIDTH],
                        M_ADDR_WIDTH[j*32 +: 32],
                        M_BASE_ADDR_INT[j*ADDR_WIDTH +: ADDR_WIDTH] & ({ADDR_WIDTH{1'b1}} << M_ADDR_WIDTH[j*32 +: 32]),
                        M_BASE_ADDR_INT[j*ADDR_WIDTH +: ADDR_WIDTH] | ({ADDR_WIDTH{1'b1}} >> (ADDR_WIDTH - M_ADDR_WIDTH[j*32 +: 32]))
                    );
                    $error("Error: address ranges overlap (instance %m)");
                    $finish;
                end
            end
        end
    end
end

// ---------------- STATE MACHINE AND OUTPUT REGISTERS ----------------
// STATE_IDLE  : waiting for a request; decodes it and either passes it on or holds it.
// STATE_DECODE: waiting until everything was handed on, then pulses AxREADY for one cycle.
// All outputs come from registers (*_reg); the *_next values are computed in the always @* block.
localparam [2:0]
    STATE_IDLE = 3'd0,
    STATE_DECODE = 3'd1;

reg [2:0] state_reg = STATE_IDLE, state_next;

reg s_axi_aready_reg = 0, s_axi_aready_next;

reg [3:0] m_axi_aregion_reg = 4'd0, m_axi_aregion_next;
reg [CL_M_COUNT-1:0] m_select_reg = 0, m_select_next;
reg m_axi_avalid_reg = 1'b0, m_axi_avalid_next;
reg m_decerr_reg = 1'b0, m_decerr_next;
reg m_wc_valid_reg = 1'b0, m_wc_valid_next;
reg m_rc_valid_reg = 1'b0, m_rc_valid_next;

assign s_axi_aready = s_axi_aready_reg;

assign m_axi_aregion = m_axi_aregion_reg;
assign m_select = m_select_reg;
assign m_axi_avalid = m_axi_avalid_reg;

assign m_wc_select = m_select_reg;
assign m_wc_decerr = m_decerr_reg;
assign m_wc_valid = m_wc_valid_reg;

assign m_rc_decerr = m_decerr_reg;
assign m_rc_valid = m_rc_valid_reg;

// match          = the address hit a connected, allowed region
// trans_start    = a request is admitted this cycle (counters go up)
// trans_complete = a completion arrives this cycle (counters go down)
reg match;
reg trans_start;
reg trans_complete;
// FIX 1 (decode-error counter underflow): a decode-error request is now counted when it is admitted, exactly like a
// normal request, so its completion no longer underflows trans_count_reg. It is counted ONLY in
// the S_ACCEPT counter, not in the ID thread table (the thread logic is left unchanged).
reg trans_start_decerr;

// S_ACCEPT COUNTER: number of admitted requests still waiting for their response.
// trans_limit = counter at the limit (a completion in the same cycle frees a slot).
// BUG: the counter is only $clog2(S_ACCEPT+1) bits and has no protection against going below 0,
// so an extra decrement (DECERR completion) wraps it to the maximum value -> trans_limit stuck at 1.
reg [$clog2(S_ACCEPT+1)-1:0] trans_count_reg = 0;
wire trans_limit = trans_count_reg >= S_ACCEPT && !trans_complete;

// ---------------- THREAD TABLE (S_THREADS rule) ----------------
// One entry ("thread") per distinct ID in flight. Each entry stores:
//   thread_id_reg     - the ID
//   thread_m_reg      - the subordinate those transactions went to
//   thread_region_reg - the region
//   thread_count_reg  - how many transactions with that ID are still in flight (0 = entry free)
// Purpose: AXI says responses with the SAME ID must return in order. Two subordinates could answer
// in any order, so a new request whose ID is already in flight to a DIFFERENT subordinate must wait.
// transfer ID thread tracking
reg [ID_WIDTH-1:0] thread_id_reg[S_INT_THREADS-1:0];
reg [CL_M_COUNT-1:0] thread_m_reg[S_INT_THREADS-1:0];
reg [3:0] thread_region_reg[S_INT_THREADS-1:0];
reg [$clog2(S_ACCEPT+1)-1:0] thread_count_reg[S_INT_THREADS-1:0];

wire [S_INT_THREADS-1:0] thread_active;
wire [S_INT_THREADS-1:0] thread_match;
wire [S_INT_THREADS-1:0] thread_match_dest;
wire [S_INT_THREADS-1:0] thread_cpl_match;
wire [S_INT_THREADS-1:0] thread_trans_start;
wire [S_INT_THREADS-1:0] thread_trans_complete;

generate
    genvar n;

    for (n = 0; n < S_INT_THREADS; n = n + 1) begin
        initial begin
            thread_count_reg[n] <= 0;
        end

        // Per entry n:
        //   active      : entry in use
        //   match       : entry holds the same ID as the new request
        //   match_dest  : same ID AND same subordinate/region as the new request -> allowed to join
        //   cpl_match   : entry holds the ID of the completion that just arrived
        //   trans_start : on admission, use the matching entry; if the ID is new, use the LOWEST-numbered
        //                 free entry (the mask expression blocks all higher entries)
        //   trans_complete : decrement the entry whose ID completed
        assign thread_active[n] = thread_count_reg[n] != 0;
        assign thread_match[n] = thread_active[n] && thread_id_reg[n] == s_axi_aid;
        assign thread_match_dest[n] = thread_match[n] && thread_m_reg[n] == m_select_next && (M_REGIONS < 2 || thread_region_reg[n] == m_axi_aregion_next);
        assign thread_cpl_match[n] = thread_active[n] && thread_id_reg[n] == s_cpl_id;
        assign thread_trans_start[n] = (thread_match[n] || (!thread_active[n] && !thread_match && !(thread_trans_start & ({S_INT_THREADS{1'b1}} >> (S_INT_THREADS-n))))) && trans_start;
        assign thread_trans_complete[n] = thread_cpl_match[n] && trans_complete;

        always @(posedge clk) begin
            if (rst) begin
                thread_count_reg[n] <= 0;
            end else begin
                if (thread_trans_start[n] && !thread_trans_complete[n]) begin
                    thread_count_reg[n] <= thread_count_reg[n] + 1;
                end else if (!thread_trans_start[n] && thread_trans_complete[n]) begin
                    thread_count_reg[n] <= thread_count_reg[n] - 1;
                end
            end

            if (thread_trans_start[n]) begin
                thread_id_reg[n] <= s_axi_aid;
                thread_m_reg[n] <= m_select_next;
                thread_region_reg[n] <= m_axi_aregion_next;
            end
        end
    end
endgenerate

// ---------------- NEXT-STATE LOGIC ----------------
// Defaults: keep values; a valid output stays high until its handshake happens.
always @* begin
    state_next = STATE_IDLE;

    match = 1'b0;
    trans_start = 1'b0;
    trans_complete = 1'b0;
    trans_start_decerr = 1'b0;

    s_axi_aready_next = 1'b0;

    m_axi_aregion_next = m_axi_aregion_reg;
    m_select_next = m_select_reg;
    m_axi_avalid_next = m_axi_avalid_reg && !m_axi_aready;
    m_decerr_next = m_decerr_reg;
    m_wc_valid_next = m_wc_valid_reg && !m_wc_ready;
    m_rc_valid_next = m_rc_valid_reg && !m_rc_ready;

    case (state_reg)
        STATE_IDLE: begin
            // idle state, store values
            s_axi_aready_next = 1'b0;

            // New request (and not the one being accepted this very cycle).
            // DECODE: try every subordinate i and region j. A region matches when it exists (size not 0),
            // the access is allowed (not a non-secure access to an M_SECURE subordinate, and the manager is
            // connected via M_CONNECT), and the address bits ABOVE the region size equal the base address bits.
            // Example (testbench map, size 16 bits): addr >> 16 == 0x0000 -> subordinate 0, == 0x0002 -> subordinate 1.
            if (s_axi_avalid && !s_axi_aready) begin
                match = 1'b0;
                for (i = 0; i < M_COUNT; i = i + 1) begin
                    for (j = 0; j < M_REGIONS; j = j + 1) begin
                        if (M_ADDR_WIDTH[(i*M_REGIONS+j)*32 +: 32] && (!M_SECURE[i] || !s_axi_aprot[1]) && (M_CONNECT & (1 << (S+i*S_COUNT))) && (s_axi_aaddr >> M_ADDR_WIDTH[(i*M_REGIONS+j)*32 +: 32]) == (M_BASE_ADDR_INT[(i*M_REGIONS+j)*ADDR_WIDTH +: ADDR_WIDTH] >> M_ADDR_WIDTH[(i*M_REGIONS+j)*32 +: 32])) begin
                            m_select_next = i;
                            m_axi_aregion_next = j;
                            match = 1'b1;
                        end
                    end
                end

                // ADMISSION: allowed when the S_ACCEPT limit is not reached AND
                //   (the ID is already in flight to the SAME destination  -> join that thread)  OR
                //   (the ID is not in flight anywhere AND a free thread entry exists).
                // Otherwise stay in IDLE with AxREADY low: the request waits (same ID to a different subordinate,
                // all threads busy, or S_ACCEPT reached).
                if (match) begin
                    // address decode successful
                    if (!trans_limit && (thread_match_dest || (!(&thread_active) && !thread_match))) begin
                        // transaction limit not reached
                        m_axi_avalid_next = 1'b1;
                        m_decerr_next = 1'b0;
                        m_wc_valid_next = WC_OUTPUT;
                        m_rc_valid_next = 1'b0;
                        trans_start = 1'b1;
                        state_next = STATE_DECODE;
                    end else begin
                        // transaction limit reached; block in idle
                        state_next = STATE_IDLE;
                    end
                end else begin
                    // DECODE ERROR: no subordinate is asked (avalid stays 0). Instead a reply command is sent to the
                    // DECERR responder, and in the write half a write command with decerr = 1 so the W beats are
                    // dropped. NOTE: trans_start is NOT set here, and the thread table is not checked:
                    //   - this is the missing increment behind the counter BUG above;
                    //   - the DECERR response is not ordered against earlier responses with the same ID, so it may
                    //     reach the manager before an older same-ID response (possible AXI ordering violation; check
                    //     with a directed test: slow response to ID x, then an unmapped access with ID x).
                    // decode error
                    // FIX 1: like a normal request, a decode-error request is admitted only below the
                    // S_ACCEPT limit, and it is counted when admitted (trans_start_decerr).
                    if (!trans_limit) begin
                        m_axi_avalid_next = 1'b0;
                        m_decerr_next = 1'b1;
                        m_wc_valid_next = WC_OUTPUT;
                        m_rc_valid_next = 1'b1;
                        trans_start_decerr = 1'b1;
                        state_next = STATE_DECODE;
                    end else begin
                        state_next = STATE_IDLE;
                    end
                end
            end else begin
                state_next = STATE_IDLE;
            end
        end
        // Wait until the address was accepted downstream, the write command was taken, and the reply
        // command was taken; then give AxREADY to the manager for one cycle and go back to IDLE.
        // So the manager's AW/AR handshake happens only AFTER the crossbar has forwarded the request.
        STATE_DECODE: begin
            if (!m_axi_avalid_next && (!m_wc_valid_next || !WC_OUTPUT) && !m_rc_valid_next) begin
                s_axi_aready_next = 1'b1;
                state_next = STATE_IDLE;
            end else begin
                state_next = STATE_DECODE;
            end
        end
    endcase

    // Every completion pulse counts as "one transaction finished" - including DECERR responses,
    // which (with FIX 1) are now counted as started too.
    // manage completions
    trans_complete = s_cpl_valid;
end

// ---------------- REGISTERS ----------------
// Synchronous reset clears the state, the valid outputs and the S_ACCEPT counter.
// The counter goes +1 on trans_start, -1 on trans_complete (unchanged when both happen).
always @(posedge clk) begin
    if (rst) begin
        state_reg <= STATE_IDLE;
        s_axi_aready_reg <= 1'b0;
        m_axi_avalid_reg <= 1'b0;
        m_wc_valid_reg <= 1'b0;
        m_rc_valid_reg <= 1'b0;

        trans_count_reg <= 0;
    end else begin
        state_reg <= state_next;
        s_axi_aready_reg <= s_axi_aready_next;
        m_axi_avalid_reg <= m_axi_avalid_next;
        m_wc_valid_reg <= m_wc_valid_next;
        m_rc_valid_reg <= m_rc_valid_next;

        // FIX 1: a decode-error admission counts as a start too
        if ((trans_start || trans_start_decerr) && !trans_complete) begin
            trans_count_reg <= trans_count_reg + 1;
        end else if (!(trans_start || trans_start_decerr) && trans_complete) begin
            trans_count_reg <= trans_count_reg - 1;
        end
    end

    m_axi_aregion_reg <= m_axi_aregion_next;
    m_select_reg <= m_select_next;
    m_decerr_reg <= m_decerr_next;
end

endmodule

`resetall
