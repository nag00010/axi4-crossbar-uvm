// axi_if.sv
// One AXI4 port: all five channels (AW, W, B, AR, R) plus clock and reset.
//
// The testbench creates FOUR instances of this interface in top.sv:
//   mgr_if[0], mgr_if[1] : connected to the crossbar's manager-side ports (s_axi_*)
//   sub_if[0], sub_if[1] : connected to the crossbar's subordinate-side ports (m_axi_*)
//
// The SAME interface type is used on both sides ; only the roles swap:
//   manager side    : testbench drives AW, W, AR (VALID + payload) and BREADY, RREADY;
//                     the DUT drives AWREADY, WREADY, ARREADY and the B and R channels.
//   subordinate side: exactly the reverse.
//
// How the testbench uses it:
//   - DRIVING : drivers write the signals directly with nonblocking assignments right after a
//               clock edge, e.g.  @(vif.cb); vif.awvalid <= 1'b1;
//               The DUT samples on the rising edge BEFORE these updates take effect, so it
//               sees the new value on the next edge - no race.
//   - SAMPLING: drivers and monitors read signals only through the clocking block 'cb'
//               (e.g. vif.cb.awready). It returns each signal's value just before the rising
//               edge, i.e. exactly what the DUT saw.
//   The clocking block has INPUTS ONLY on purpose: because one signal is driven by the DUT in
//   some instances and by the testbench in others, clocking-block outputs could be treated as
//   an extra driver in the instances where the DUT drives the signal.
//
// Widths: ID_W = 5 everywhere. The crossbar's manager-side IDs are only 4 bits,
// so top.sv connects id[3:0] on the manager side and the manager driver keeps id[4] = 0.
// The USER sideband signals are not included (disabled in this configuration; top.sv ties them to 0).

interface axi_if #(
    parameter int ADDR_W = 32,    // address width
    parameter int DATA_W = 32,    // data width (4 byte lanes)
    parameter int ID_W   = 5      // ID width: 5 = subordinate-side width, also used on the manager side
) (
    input logic clk,              // common clock for all ports
    input logic rst               // active-HIGH synchronous reset (same as the DUT)
);

    localparam int STRB_W = DATA_W / 8;   // one strobe bit per byte lane

    // ---------------- Write address channel (AW): manager -> subordinate ----------------
    logic [ID_W-1:0]   awid;      // transaction ID
    logic [ADDR_W-1:0] awaddr;    // start address of the burst
    logic [7:0]        awlen;     // number of beats minus 1
    logic [2:0]        awsize;    // bytes per beat = 2**awsize
    logic [1:0]        awburst;   // 0 FIXED, 1 INCR, 2 WRAP
    logic              awlock;    // exclusive-access flag
    logic [3:0]        awcache;   // memory attributes
    logic [2:0]        awprot;    // protection type
    logic [3:0]        awqos;     // quality of service
    logic [3:0]        awregion;  // region (driven by the crossbar on the subordinate side only)
    logic              awvalid;   // sender: AW information is valid
    logic              awready;   // receiver: AW accepted

    // ---------------- Write data channel (W): manager -> subordinate ----------------
    logic [DATA_W-1:0] wdata;     // one beat of write data
    logic [STRB_W-1:0] wstrb;     // byte strobes, bit k = write byte lane k
    logic              wlast;     // last beat of the burst
    logic              wvalid;    // sender: data beat is valid
    logic              wready;    // receiver: data beat accepted

    // ---------------- Write response channel (B): subordinate -> manager ----------------
    logic [ID_W-1:0]   bid;       // ID of the finished write
    logic [1:0]        bresp;     // 0 OKAY, 1 EXOKAY, 2 SLVERR, 3 DECERR
    logic              bvalid;    // sender: response is valid
    logic              bready;    // receiver: response accepted

    // ---------------- Read address channel (AR): manager -> subordinate ----------------
    logic [ID_W-1:0]   arid;
    logic [ADDR_W-1:0] araddr;
    logic [7:0]        arlen;
    logic [2:0]        arsize;
    logic [1:0]        arburst;
    logic              arlock;
    logic [3:0]        arcache;
    logic [2:0]        arprot;
    logic [3:0]        arqos;
    logic [3:0]        arregion;
    logic              arvalid;
    logic              arready;

    // ---------------- Read data channel (R): subordinate -> manager ----------------
    logic [ID_W-1:0]   rid;       // ID of the read this beat belongs to
    logic [DATA_W-1:0] rdata;     // one beat of read data
    logic [1:0]        rresp;     // response for this beat
    logic              rlast;     // last beat of the burst
    logic              rvalid;
    logic              rready;

    // ---------------- Sampling clocking block ----------------
    // All signals are inputs, sampled 1 time step before each rising edge (the default input
    // skew #1step). Use @(vif.cb) to wait for the next rising edge and vif.cb.<signal> to read.
    clocking cb @(posedge clk);
        input rst;
        input awid, awaddr, awlen, awsize, awburst, awlock, awcache, awprot, awqos, awregion,
              awvalid, awready;
        input wdata, wstrb, wlast, wvalid, wready;
        input bid, bresp, bvalid, bready;
        input arid, araddr, arlen, arsize, arburst, arlock, arcache, arprot, arqos, arregion,
              arvalid, arready;
        input rid, rdata, rresp, rlast, rvalid, rready;
    endclocking

    // ---------------- Modports (direction documentation) ----------------
    // The classes use the plain 'virtual axi_if' handle; these modports record which side drives
    // what, and can be used by modules (for example an assertion module) that connect to one role.
    modport mgr_mp (                       // testbench acting as a MANAGER
        clocking cb, input clk, rst,
        output awid, awaddr, awlen, awsize, awburst, awlock, awcache, awprot, awqos, awvalid,
        input  awready,
        output wdata, wstrb, wlast, wvalid,
        input  wready,
        input  bid, bresp, bvalid,
        output bready,
        output arid, araddr, arlen, arsize, arburst, arlock, arcache, arprot, arqos, arvalid,
        input  arready,
        input  rid, rdata, rresp, rlast, rvalid,
        output rready
    );

    modport sub_mp (                       // testbench acting as a SUBORDINATE (memory)
        clocking cb, input clk, rst,
        input  awid, awaddr, awlen, awsize, awburst, awlock, awcache, awprot, awqos, awregion, awvalid,
        output awready,
        input  wdata, wstrb, wlast, wvalid,
        output wready,
        output bid, bresp, bvalid,
        input  bready,
        input  arid, araddr, arlen, arsize, arburst, arlock, arcache, arprot, arqos, arregion, arvalid,
        output arready,
        output rid, rdata, rresp, rlast, rvalid,
        input  rready
    );

    modport mon_mp (clocking cb, input clk, rst);   // monitors only observe

endinterface : axi_if
