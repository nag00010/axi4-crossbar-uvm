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
 * AXI4 crossbar - TOP LEVEL
 *
 * Connects S_COUNT managers to M_COUNT subordinates. Any manager can reach any subordinate, and
 * different manager/subordinate pairs can transfer at the same time.
 *
 * This file contains NO logic. It only:
 *   1. declares the parameters (sizes, address map, limits, pipeline options),
 *   2. declares the ports (all AXI channels for every manager and subordinate port),
 *   3. splits the work into two independent halves:
 *        axi_crossbar_wr  - write channels AW, W, B
 *        axi_crossbar_rd  - read channels  AR, R
 *      The halves share only clk and rst, so reads and writes never block each other.
 */
module axi_crossbar #
(
    // ---------------- PARAMETERS ----------------
    // Per-port parameters (marked "one value per port") are packed: port 0 in the lowest bits,
    // e.g. S_THREADS = {32'd2 /*port 1*/, 32'd2 /*port 0*/}.
    // The values written in the code are the LIBRARY DEFAULTS. The testbench overrides some of them when it
    // instantiates the crossbar; "Testbench:" in each comment gives the value used there.

    // How many MANAGER ports the crossbar has (managers = CPUs/DMAs that start transfers).
    // Each manager plugs into one set of s_axi_* ports. Testbench: 2.
    parameter S_COUNT = 4,

    // How many SUBORDINATE ports the crossbar has (subordinates = memories/peripherals that answer).
    // Each subordinate plugs into one set of m_axi_* ports. Testbench: 2.
    parameter M_COUNT = 4,

    // Width of the read and write data buses (RDATA/WDATA) in bits. Testbench: 32 (4 bytes per beat).
    parameter DATA_WIDTH = 32,

    // Width of the address buses (AWADDR/ARADDR) in bits. Testbench: 32.
    parameter ADDR_WIDTH = 32,

    // Width of WSTRB: one strobe bit per byte of data, so DATA_WIDTH/8. Derived automatically; do not change.
    parameter STRB_WIDTH = (DATA_WIDTH/8),

    // Width of the transaction ID on the manager side (AWID/ARID/BID/RID on s_axi_*).
    // Testbench: 4 bits, so each manager can use IDs 0-15.
    parameter S_ID_WIDTH = 8,

    // Width of the ID on the subordinate side (m_axi_*). It is WIDER than S_ID_WIDTH because the
    // crossbar adds the source manager number on top of the ID ($clog2(S_COUNT) extra bits) so it can
    // send each response back to the right manager. Testbench: 4 + 1 = 5 bits. Derived; do not change.
    parameter M_ID_WIDTH = S_ID_WIDTH+$clog2(S_COUNT),

    // USER sideband signals are optional extra bits a system can attach to a transaction.
    // xUSER_ENABLE = 1 passes them through the crossbar; 0 ignores them (outputs tied to 0).
    // xUSER_WIDTH sets their width. All are disabled in the testbench.
    // AWUSER = extra bits on the write-address channel.
    parameter AWUSER_ENABLE = 0,
    parameter AWUSER_WIDTH = 1,

    // WUSER = extra bits on the write-data channel.
    parameter WUSER_ENABLE = 0,
    parameter WUSER_WIDTH = 1,

    // BUSER = extra bits on the write-response channel.
    parameter BUSER_ENABLE = 0,
    parameter BUSER_WIDTH = 1,

    // ARUSER = extra bits on the read-address channel.
    parameter ARUSER_ENABLE = 0,
    parameter ARUSER_WIDTH = 1,

    // RUSER = extra bits on the read-data channel.
    parameter RUSER_ENABLE = 0,
    parameter RUSER_WIDTH = 1,

    // Per manager port: how many DIFFERENT IDs may be in flight at the same time (separately for reads and writes).
    // A request with a new ID waits (READY held low) when all threads are busy. A request whose ID is
    // already in flight to a DIFFERENT subordinate also waits, so same-ID responses cannot come back out of order.
    // Packed as one 32-bit number per manager port. Testbench: 2.
    parameter S_THREADS = {S_COUNT{32'd2}},

    // Per manager port: how many transactions may be in flight in total (accepted, response not yet returned).
    // At the limit, new requests wait. One 32-bit number per manager port.
    // Testbench: 16 (default), or 4 when compiled with +define+CFG_B.
    parameter S_ACCEPT = {S_COUNT{32'd16}},

    // How many separate address ranges ("regions") each subordinate port owns. Testbench: 1.
    // With 1 region, the m_axi_*region outputs are always 0.
    parameter M_REGIONS = 1,

    // Start address of each subordinate region. One ADDR_WIDTH-bit number per subordinate port (and region).
    // Leave at 0 to let the crossbar place the regions back to back from address 0.
    // Testbench: subordinate 0 at 0x0000_0000, subordinate 1 at 0x0002_0000.
    parameter M_BASE_ADDR = 0,

    // SIZE of each region, given as a number of address bits: a region covers 2^M_ADDR_WIDTH bytes.
    // This is NOT the bus width. One 32-bit number per subordinate port (and region); must be 12 or more.
    // Testbench: 16 for both ports (64 KB each). Addresses outside every region get a DECERR response.
    parameter M_ADDR_WIDTH = {M_COUNT{{M_REGIONS{32'd24}}}},

    // Which managers are allowed to READ from which subordinates (one bit per manager, per subordinate).
    // A read to a subordinate the manager is not connected to gets DECERR. Testbench: all 1 (full connectivity).
    parameter M_CONNECT_READ = {M_COUNT{{S_COUNT{1'b1}}}},

    // Same as M_CONNECT_READ, but for WRITES. Testbench: all 1.
    parameter M_CONNECT_WRITE = {M_COUNT{{S_COUNT{1'b1}}}},

    // Per subordinate port: how many transactions the crossbar may have in flight to that subordinate
    // (sent, response not yet back), separately for reads and writes. At the limit, new requests to it wait.
    // One 32-bit number per subordinate port. Testbench: 4.
    parameter M_ISSUE = {M_COUNT{32'd4}},

    // Per subordinate port: 1 = "secure-only". Requests marked non-secure (AxPROT[1] = 1) to that
    // subordinate are rejected with DECERR. Testbench: 0 (not used).
    parameter M_SECURE = {M_COUNT{1'b0}},

    // REGISTER SLICES: optional pipeline registers on each channel, used to help timing in hardware.
    // 0 = none (wire straight through), 1 = simple register, 2 = skid buffer (register that keeps full speed).
    // They add latency but do not change behavior. One 2-bit field per port. Testbench: defaults.
    // S_* = on the manager-side ports. AW = write address (input to the crossbar).
    parameter S_AW_REG_TYPE = {S_COUNT{2'd0}},

    // W = write data (input).
    parameter S_W_REG_TYPE = {S_COUNT{2'd0}},

    // B = write response (output).
    parameter S_B_REG_TYPE = {S_COUNT{2'd1}},

    // AR = read address (input).
    parameter S_AR_REG_TYPE = {S_COUNT{2'd0}},

    // R = read data (output).
    parameter S_R_REG_TYPE = {S_COUNT{2'd2}},

    // M_* = on the subordinate-side ports.
    // NOTE: the M_*_REG_TYPE parameters are declared here but NOT passed to the axi_crossbar_wr / _rd
    // instances below, so changing them at this level has no effect (the sub-modules use their own defaults,
    // which happen to be the same values). AW = write address (output from the crossbar).
    parameter M_AW_REG_TYPE = {M_COUNT{2'd1}},

    // W = write data (output).
    parameter M_W_REG_TYPE = {M_COUNT{2'd2}},

    // B = write response (input).
    parameter M_B_REG_TYPE = {M_COUNT{2'd0}},

    // AR = read address (output).
    parameter M_AR_REG_TYPE = {M_COUNT{2'd1}},

    // R = read data (input).
    parameter M_R_REG_TYPE = {M_COUNT{2'd0}}
)
(
    // ---------------- CLOCK AND RESET ----------------
    input  wire                             clk,            // one clock for every port
    input  wire                             rst,            // active-HIGH, SYNCHRONOUS reset (sampled on the clock edge)

    // ================= MANAGER-SIDE PORTS (s_axi_*) =================
    // The library calls these "slave interfaces": here the CROSSBAR acts as the subordinate and a
    // manager drives it. Every signal is a FLATTENED vector holding all S_COUNT ports side by side:
    // manager i uses bits [i*W +: W] (W = width per port). E.g. s_axi_awaddr[63:32] = manager 1.
    // Direction rule: on AW, W and AR the manager is the SENDER, so VALID and the payload are INPUTS
    // and READY is an OUTPUT. On B and R the crossbar is the sender, so it is the other way round.

    // --- Write address channel (AW): manager -> crossbar ---
    input  wire [S_COUNT*S_ID_WIDTH-1:0]    s_axi_awid,     // ID chosen by the manager for this write
    input  wire [S_COUNT*ADDR_WIDTH-1:0]    s_axi_awaddr,   // start address of the write burst
    input  wire [S_COUNT*8-1:0]             s_axi_awlen,    // burst length minus 1 (0-255 = 1-256 beats)
    input  wire [S_COUNT*3-1:0]             s_axi_awsize,   // bytes per beat = 2^size
    input  wire [S_COUNT*2-1:0]             s_axi_awburst,  // burst type: 0 FIXED, 1 INCR, 2 WRAP
    input  wire [S_COUNT-1:0]               s_axi_awlock,   // exclusive-access flag (passed through)
    input  wire [S_COUNT*4-1:0]             s_axi_awcache,  // memory attributes (passed through)
    input  wire [S_COUNT*3-1:0]             s_axi_awprot,   // protection type (passed through; checked only if M_SECURE)
    input  wire [S_COUNT*4-1:0]             s_axi_awqos,    // quality of service (passed through, not used for arbitration)
    input  wire [S_COUNT*AWUSER_WIDTH-1:0]  s_axi_awuser,   // user sideband (unused)
    input  wire [S_COUNT-1:0]               s_axi_awvalid,  // manager says "AW information is valid"
    output wire [S_COUNT-1:0]               s_axi_awready,  // crossbar says "I accept the address" (OUTPUT: the receiver drives READY)
    // --- Write data channel (W): manager -> crossbar ---
    input  wire [S_COUNT*DATA_WIDTH-1:0]    s_axi_wdata,    // one beat of write data
    input  wire [S_COUNT*STRB_WIDTH-1:0]    s_axi_wstrb,    // which bytes of wdata to write
    input  wire [S_COUNT-1:0]               s_axi_wlast,    // 1 on the last beat of the burst
    input  wire [S_COUNT*WUSER_WIDTH-1:0]   s_axi_wuser,    // user sideband (unused)
    input  wire [S_COUNT-1:0]               s_axi_wvalid,   // manager says "this data beat is valid"
    output wire [S_COUNT-1:0]               s_axi_wready,   // crossbar accepts the data beat (OUTPUT)
    // --- Write response channel (B): crossbar -> manager ---
    output wire [S_COUNT*S_ID_WIDTH-1:0]    s_axi_bid,      // ID of the finished write (original manager ID)
    output wire [S_COUNT*2-1:0]             s_axi_bresp,    // result: 0 OKAY, 2 SLVERR, 3 DECERR
    output wire [S_COUNT*BUSER_WIDTH-1:0]   s_axi_buser,    // user sideband (unused, 0)
    output wire [S_COUNT-1:0]               s_axi_bvalid,   // crossbar says "response is valid"
    input  wire [S_COUNT-1:0]               s_axi_bready,   // manager accepts the response (INPUT: the manager is the receiver here)
    // --- Read address channel (AR): manager -> crossbar ---
    input  wire [S_COUNT*S_ID_WIDTH-1:0]    s_axi_arid,     // ID chosen by the manager for this read
    input  wire [S_COUNT*ADDR_WIDTH-1:0]    s_axi_araddr,   // start address of the read burst
    input  wire [S_COUNT*8-1:0]             s_axi_arlen,    // burst length minus 1
    input  wire [S_COUNT*3-1:0]             s_axi_arsize,   // bytes per beat = 2^size
    input  wire [S_COUNT*2-1:0]             s_axi_arburst,  // burst type: 0 FIXED, 1 INCR, 2 WRAP
    input  wire [S_COUNT-1:0]               s_axi_arlock,   // exclusive-access flag (passed through)
    input  wire [S_COUNT*4-1:0]             s_axi_arcache,  // memory attributes (passed through)
    input  wire [S_COUNT*3-1:0]             s_axi_arprot,   // protection type (passed through; checked only if M_SECURE)
    input  wire [S_COUNT*4-1:0]             s_axi_arqos,    // quality of service (passed through)
    input  wire [S_COUNT*ARUSER_WIDTH-1:0]  s_axi_aruser,   // user sideband (unused)
    input  wire [S_COUNT-1:0]               s_axi_arvalid,  // manager says "AR information is valid"
    output wire [S_COUNT-1:0]               s_axi_arready,  // crossbar accepts the read address (OUTPUT)
    // --- Read data channel (R): crossbar -> manager ---
    output wire [S_COUNT*S_ID_WIDTH-1:0]    s_axi_rid,      // ID of the read this beat belongs to (original manager ID)
    output wire [S_COUNT*DATA_WIDTH-1:0]    s_axi_rdata,    // one beat of read data
    output wire [S_COUNT*2-1:0]             s_axi_rresp,    // result for this beat: 0 OKAY, 2 SLVERR, 3 DECERR
    output wire [S_COUNT-1:0]               s_axi_rlast,    // 1 on the last beat of the burst
    output wire [S_COUNT*RUSER_WIDTH-1:0]   s_axi_ruser,    // user sideband (unused, 0)
    output wire [S_COUNT-1:0]               s_axi_rvalid,   // crossbar says "this read beat is valid"
    input  wire [S_COUNT-1:0]               s_axi_rready,   // manager accepts the read beat (INPUT)


    // ================= SUBORDINATE-SIDE PORTS (m_axi_*) =================
    // The library calls these "master interfaces": here the CROSSBAR acts as the manager toward each
    // subordinate (memory). Flattened the same way: subordinate j uses bits [j*W +: W].
    // Directions are the mirror image of the manager side: the crossbar SENDS on AW, W and AR
    // (outputs, READY is an input) and RECEIVES on B and R (inputs, READY is an output).

    // --- Write address channel (AW): crossbar -> subordinate ---
    output wire [M_COUNT*M_ID_WIDTH-1:0]    m_axi_awid,     // WIDENED ID: {source manager number, original ID}
    output wire [M_COUNT*ADDR_WIDTH-1:0]    m_axi_awaddr,   // start address, unchanged
    output wire [M_COUNT*8-1:0]             m_axi_awlen,    // burst length minus 1, unchanged
    output wire [M_COUNT*3-1:0]             m_axi_awsize,   // bytes per beat, unchanged
    output wire [M_COUNT*2-1:0]             m_axi_awburst,  // burst type, unchanged
    output wire [M_COUNT-1:0]               m_axi_awlock,   // unchanged
    output wire [M_COUNT*4-1:0]             m_axi_awcache,  // unchanged
    output wire [M_COUNT*3-1:0]             m_axi_awprot,   // unchanged
    output wire [M_COUNT*4-1:0]             m_axi_awqos,    // unchanged
    output wire [M_COUNT*4-1:0]             m_axi_awregion, // which region of this subordinate was hit (always 0 when M_REGIONS = 1)
    output wire [M_COUNT*AWUSER_WIDTH-1:0]  m_axi_awuser,   // user sideband (unused, 0)
    output wire [M_COUNT-1:0]               m_axi_awvalid,  // crossbar says "AW information is valid"
    input  wire [M_COUNT-1:0]               m_axi_awready,  // subordinate accepts the address (INPUT)
    // --- Write data channel (W): crossbar -> subordinate ---
    output wire [M_COUNT*DATA_WIDTH-1:0]    m_axi_wdata,    // write data beat, unchanged
    output wire [M_COUNT*STRB_WIDTH-1:0]    m_axi_wstrb,    // byte strobes, unchanged
    output wire [M_COUNT-1:0]               m_axi_wlast,    // last beat of the burst
    output wire [M_COUNT*WUSER_WIDTH-1:0]   m_axi_wuser,    // user sideband (unused, 0)
    output wire [M_COUNT-1:0]               m_axi_wvalid,   // crossbar says "this data beat is valid"
    input  wire [M_COUNT-1:0]               m_axi_wready,   // subordinate accepts the data beat (INPUT)
    // --- Write response channel (B): subordinate -> crossbar ---
    input  wire [M_COUNT*M_ID_WIDTH-1:0]    m_axi_bid,      // widened ID echoed by the subordinate; its top bit tells the crossbar which manager gets the response
    input  wire [M_COUNT*2-1:0]             m_axi_bresp,    // result from the subordinate (OKAY/SLVERR), forwarded unchanged
    input  wire [M_COUNT*BUSER_WIDTH-1:0]   m_axi_buser,    // user sideband (ignored)
    input  wire [M_COUNT-1:0]               m_axi_bvalid,   // subordinate says "response is valid"
    output wire [M_COUNT-1:0]               m_axi_bready,   // crossbar accepts the response (OUTPUT)
    // --- Read address channel (AR): crossbar -> subordinate ---
    output wire [M_COUNT*M_ID_WIDTH-1:0]    m_axi_arid,     // WIDENED ID: {source manager number, original ID}
    output wire [M_COUNT*ADDR_WIDTH-1:0]    m_axi_araddr,   // start address, unchanged
    output wire [M_COUNT*8-1:0]             m_axi_arlen,    // burst length minus 1, unchanged
    output wire [M_COUNT*3-1:0]             m_axi_arsize,   // bytes per beat, unchanged
    output wire [M_COUNT*2-1:0]             m_axi_arburst,  // burst type, unchanged
    output wire [M_COUNT-1:0]               m_axi_arlock,   // unchanged
    output wire [M_COUNT*4-1:0]             m_axi_arcache,  // unchanged
    output wire [M_COUNT*3-1:0]             m_axi_arprot,   // unchanged
    output wire [M_COUNT*4-1:0]             m_axi_arqos,    // unchanged
    output wire [M_COUNT*4-1:0]             m_axi_arregion, // region hit (always 0 when M_REGIONS = 1)
    output wire [M_COUNT*ARUSER_WIDTH-1:0]  m_axi_aruser,   // user sideband (unused, 0)
    output wire [M_COUNT-1:0]               m_axi_arvalid,  // crossbar says "AR information is valid"
    input  wire [M_COUNT-1:0]               m_axi_arready,  // subordinate accepts the read address (INPUT)
    // --- Read data channel (R): subordinate -> crossbar ---
    input  wire [M_COUNT*M_ID_WIDTH-1:0]    m_axi_rid,      // widened ID echoed by the subordinate; top bit selects the manager
    input  wire [M_COUNT*DATA_WIDTH-1:0]    m_axi_rdata,    // read data beat, forwarded unchanged
    input  wire [M_COUNT*2-1:0]             m_axi_rresp,    // result for this beat, forwarded unchanged
    input  wire [M_COUNT-1:0]               m_axi_rlast,    // last beat of the burst
    input  wire [M_COUNT*RUSER_WIDTH-1:0]   m_axi_ruser,    // user sideband (ignored)
    input  wire [M_COUNT-1:0]               m_axi_rvalid,   // subordinate says "this read beat is valid"
    output wire [M_COUNT-1:0]               m_axi_rready    // crossbar accepts the read beat (OUTPUT)
);


// =====================================================================================
// WRITE HALF: handles only the write channels (AW, W, B) of every port.
// Inside: address decode + ID/limit tracking per manager, a round-robin arbiter per
// subordinate, W-data routing, the DECERR responder and B-response routing.
// Parameter connections: everything is passed down unchanged, except that M_CONNECT_WRITE
// is renamed M_CONNECT. Note that M_AW/M_W/M_B_REG_TYPE are NOT passed (see the parameter note).
// Port connections: only the AW, W and B signals; every port is wired straight through.
// =====================================================================================
axi_crossbar_wr #(
    .S_COUNT(S_COUNT),
    .M_COUNT(M_COUNT),
    .DATA_WIDTH(DATA_WIDTH),
    .ADDR_WIDTH(ADDR_WIDTH),
    .STRB_WIDTH(STRB_WIDTH),
    .S_ID_WIDTH(S_ID_WIDTH),
    .M_ID_WIDTH(M_ID_WIDTH),
    .AWUSER_ENABLE(AWUSER_ENABLE),
    .AWUSER_WIDTH(AWUSER_WIDTH),
    .WUSER_ENABLE(WUSER_ENABLE),
    .WUSER_WIDTH(WUSER_WIDTH),
    .BUSER_ENABLE(BUSER_ENABLE),
    .BUSER_WIDTH(BUSER_WIDTH),
    .S_THREADS(S_THREADS),
    .S_ACCEPT(S_ACCEPT),
    .M_REGIONS(M_REGIONS),
    .M_BASE_ADDR(M_BASE_ADDR),
    .M_ADDR_WIDTH(M_ADDR_WIDTH),
    .M_CONNECT(M_CONNECT_WRITE),
    .M_ISSUE(M_ISSUE),
    .M_SECURE(M_SECURE),
    .S_AW_REG_TYPE(S_AW_REG_TYPE),
    .S_W_REG_TYPE (S_W_REG_TYPE),
    .S_B_REG_TYPE (S_B_REG_TYPE)
)
axi_crossbar_wr_inst (
    .clk(clk),
    .rst(rst),

    /*
     * Manager-side (s_axi_*) connections
     */
    .s_axi_awid(s_axi_awid),
    .s_axi_awaddr(s_axi_awaddr),
    .s_axi_awlen(s_axi_awlen),
    .s_axi_awsize(s_axi_awsize),
    .s_axi_awburst(s_axi_awburst),
    .s_axi_awlock(s_axi_awlock),
    .s_axi_awcache(s_axi_awcache),
    .s_axi_awprot(s_axi_awprot),
    .s_axi_awqos(s_axi_awqos),
    .s_axi_awuser(s_axi_awuser),
    .s_axi_awvalid(s_axi_awvalid),
    .s_axi_awready(s_axi_awready),
    .s_axi_wdata(s_axi_wdata),
    .s_axi_wstrb(s_axi_wstrb),
    .s_axi_wlast(s_axi_wlast),
    .s_axi_wuser(s_axi_wuser),
    .s_axi_wvalid(s_axi_wvalid),
    .s_axi_wready(s_axi_wready),
    .s_axi_bid(s_axi_bid),
    .s_axi_bresp(s_axi_bresp),
    .s_axi_buser(s_axi_buser),
    .s_axi_bvalid(s_axi_bvalid),
    .s_axi_bready(s_axi_bready),

    /*
     * Subordinate-side (m_axi_*) connections
     */
    .m_axi_awid(m_axi_awid),
    .m_axi_awaddr(m_axi_awaddr),
    .m_axi_awlen(m_axi_awlen),
    .m_axi_awsize(m_axi_awsize),
    .m_axi_awburst(m_axi_awburst),
    .m_axi_awlock(m_axi_awlock),
    .m_axi_awcache(m_axi_awcache),
    .m_axi_awprot(m_axi_awprot),
    .m_axi_awqos(m_axi_awqos),
    .m_axi_awregion(m_axi_awregion),
    .m_axi_awuser(m_axi_awuser),
    .m_axi_awvalid(m_axi_awvalid),
    .m_axi_awready(m_axi_awready),
    .m_axi_wdata(m_axi_wdata),
    .m_axi_wstrb(m_axi_wstrb),
    .m_axi_wlast(m_axi_wlast),
    .m_axi_wuser(m_axi_wuser),
    .m_axi_wvalid(m_axi_wvalid),
    .m_axi_wready(m_axi_wready),
    .m_axi_bid(m_axi_bid),
    .m_axi_bresp(m_axi_bresp),
    .m_axi_buser(m_axi_buser),
    .m_axi_bvalid(m_axi_bvalid),
    .m_axi_bready(m_axi_bready)
);


// =====================================================================================
// READ HALF: handles only the read channels (AR, R) of every port. Same structure as the
// write half (decode, limits, arbitration, DECERR responder, response routing), minus W data.
// M_CONNECT_READ is renamed M_CONNECT; M_AR/M_R_REG_TYPE are NOT passed down.
// Port connections: only the AR and R signals, wired straight through.
// =====================================================================================
axi_crossbar_rd #(
    .S_COUNT(S_COUNT),
    .M_COUNT(M_COUNT),
    .DATA_WIDTH(DATA_WIDTH),
    .ADDR_WIDTH(ADDR_WIDTH),
    .STRB_WIDTH(STRB_WIDTH),
    .S_ID_WIDTH(S_ID_WIDTH),
    .M_ID_WIDTH(M_ID_WIDTH),
    .ARUSER_ENABLE(ARUSER_ENABLE),
    .ARUSER_WIDTH(ARUSER_WIDTH),
    .RUSER_ENABLE(RUSER_ENABLE),
    .RUSER_WIDTH(RUSER_WIDTH),
    .S_THREADS(S_THREADS),
    .S_ACCEPT(S_ACCEPT),
    .M_REGIONS(M_REGIONS),
    .M_BASE_ADDR(M_BASE_ADDR),
    .M_ADDR_WIDTH(M_ADDR_WIDTH),
    .M_CONNECT(M_CONNECT_READ),
    .M_ISSUE(M_ISSUE),
    .M_SECURE(M_SECURE),
    .S_AR_REG_TYPE(S_AR_REG_TYPE),
    .S_R_REG_TYPE (S_R_REG_TYPE)
)
axi_crossbar_rd_inst (
    .clk(clk),
    .rst(rst),

    /*
     * Manager-side (s_axi_*) connections
     */
    .s_axi_arid(s_axi_arid),
    .s_axi_araddr(s_axi_araddr),
    .s_axi_arlen(s_axi_arlen),
    .s_axi_arsize(s_axi_arsize),
    .s_axi_arburst(s_axi_arburst),
    .s_axi_arlock(s_axi_arlock),
    .s_axi_arcache(s_axi_arcache),
    .s_axi_arprot(s_axi_arprot),
    .s_axi_arqos(s_axi_arqos),
    .s_axi_aruser(s_axi_aruser),
    .s_axi_arvalid(s_axi_arvalid),
    .s_axi_arready(s_axi_arready),
    .s_axi_rid(s_axi_rid),
    .s_axi_rdata(s_axi_rdata),
    .s_axi_rresp(s_axi_rresp),
    .s_axi_rlast(s_axi_rlast),
    .s_axi_ruser(s_axi_ruser),
    .s_axi_rvalid(s_axi_rvalid),
    .s_axi_rready(s_axi_rready),

    /*
     * Subordinate-side (m_axi_*) connections
     */
    .m_axi_arid(m_axi_arid),
    .m_axi_araddr(m_axi_araddr),
    .m_axi_arlen(m_axi_arlen),
    .m_axi_arsize(m_axi_arsize),
    .m_axi_arburst(m_axi_arburst),
    .m_axi_arlock(m_axi_arlock),
    .m_axi_arcache(m_axi_arcache),
    .m_axi_arprot(m_axi_arprot),
    .m_axi_arqos(m_axi_arqos),
    .m_axi_arregion(m_axi_arregion),
    .m_axi_aruser(m_axi_aruser),
    .m_axi_arvalid(m_axi_arvalid),
    .m_axi_arready(m_axi_arready),
    .m_axi_rid(m_axi_rid),
    .m_axi_rdata(m_axi_rdata),
    .m_axi_rresp(m_axi_rresp),
    .m_axi_rlast(m_axi_rlast),
    .m_axi_ruser(m_axi_ruser),
    .m_axi_rvalid(m_axi_rvalid),
    .m_axi_rready(m_axi_rready)
);

endmodule

`resetall
