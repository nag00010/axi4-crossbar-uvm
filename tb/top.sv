// top.sv
// Top-level module of the AXI crossbar testbench.
//   1. generates the clock and the reset
//   2. creates four axi_if interfaces: two for the managers, two for the subordinates
//   3. instantiates the 2x2 crossbar (configuration A, or B with +define+CFG_B)
//   4. connects every interface to its slice of the crossbar's flattened ports
//   5. stores the interfaces in the UVM configuration database and starts the test
//
// Port naming reminder: the crossbar's s_axi_* ports face the MANAGERS (mgr_if),
// its m_axi_* ports face the SUBORDINATES (sub_if).

`include "uvm_macros.svh"

module top;
    import uvm_pkg::*;
    import axi_tb_pkg::*;

    // ---------------- configuration ----------------
    localparam int S_COUNT    = 2;                 // manager ports
    localparam int M_COUNT    = 2;                 // subordinate ports
    localparam int DATA_W     = 32;
    localparam int ADDR_W     = 32;
    localparam int STRB_W     = DATA_W / 8;
    localparam int S_ID_W     = 4;                 // manager-side ID width
    localparam int M_ID_W     = S_ID_W + 1;        // subordinate-side ID width = S_ID_W + $clog2(S_COUNT)
`ifdef CFG_B
    localparam logic [31:0] ACCEPT = 32'd4;        // +define+CFG_B: S_ACCEPT = 4
`else
    localparam logic [31:0] ACCEPT = 32'd16;       // default: library default (16)
`endif

    // ---------------- clock and reset ----------------
    logic clk = 1'b0;
    logic rst = 1'b1;

    always #5 clk = ~clk;                          // 10 ns period (100 MHz)

    // Active-HIGH synchronous reset: held for 5 rising edges, released just after an edge.
    initial begin
        repeat (5) @(posedge clk);
        rst <= 1'b0;
    end

    // ---------------- interfaces ----------------
    // ID_W = 5 on every interface (manager side uses bits [3:0]). Instance arrays: mgr_if[0], mgr_if[1], sub_if[0], sub_if[1].
    axi_if #(.ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(M_ID_W)) mgr_if [S_COUNT] (.clk(clk), .rst(rst));
    axi_if #(.ADDR_W(ADDR_W), .DATA_W(DATA_W), .ID_W(M_ID_W)) sub_if [M_COUNT] (.clk(clk), .rst(rst));

    // ---------------- flattened DUT port wires ----------------
    // Each wire holds all ports side by side: port i uses bits [i*W +: W].
    // Manager side (s_axi_*)
    wire [S_COUNT*S_ID_W-1:0] s_awid,  s_bid,  s_arid,  s_rid;
    wire [S_COUNT*ADDR_W-1:0] s_awaddr, s_araddr;
    wire [S_COUNT*8-1:0]      s_awlen,  s_arlen;
    wire [S_COUNT*3-1:0]      s_awsize, s_arsize, s_awprot, s_arprot;
    wire [S_COUNT*2-1:0]      s_awburst, s_arburst, s_bresp, s_rresp;
    wire [S_COUNT*4-1:0]      s_awcache, s_arcache, s_awqos, s_arqos;
    wire [S_COUNT-1:0]        s_awlock, s_arlock;
    wire [S_COUNT-1:0]        s_awvalid, s_awready, s_wvalid, s_wready, s_wlast, s_bvalid, s_bready,
                              s_arvalid, s_arready, s_rvalid, s_rready, s_rlast;
    wire [S_COUNT*DATA_W-1:0] s_wdata, s_rdata;
    wire [S_COUNT*STRB_W-1:0] s_wstrb;
    // Subordinate side (m_axi_*)
    wire [M_COUNT*M_ID_W-1:0] m_awid,  m_bid,  m_arid,  m_rid;
    wire [M_COUNT*ADDR_W-1:0] m_awaddr, m_araddr;
    wire [M_COUNT*8-1:0]      m_awlen,  m_arlen;
    wire [M_COUNT*3-1:0]      m_awsize, m_arsize, m_awprot, m_arprot;
    wire [M_COUNT*2-1:0]      m_awburst, m_arburst, m_bresp, m_rresp;
    wire [M_COUNT*4-1:0]      m_awcache, m_arcache, m_awqos, m_arqos, m_awregion, m_arregion;
    wire [M_COUNT-1:0]        m_awlock, m_arlock;
    wire [M_COUNT-1:0]        m_awvalid, m_awready, m_wvalid, m_wready, m_wlast, m_bvalid, m_bready,
                              m_arvalid, m_arready, m_rvalid, m_rready, m_rlast;
    wire [M_COUNT*DATA_W-1:0] m_wdata, m_rdata;
    wire [M_COUNT*STRB_W-1:0] m_wstrb;

    // ---------------- DUT: 2x2 AXI crossbar ----------------
    axi_crossbar #(
        .S_COUNT      (S_COUNT),
        .M_COUNT      (M_COUNT),
        .DATA_WIDTH   (DATA_W),
        .ADDR_WIDTH   (ADDR_W),
        .S_ID_WIDTH   (S_ID_W),
        .S_THREADS    ({S_COUNT{32'd2}}),
        .S_ACCEPT     ({S_COUNT{ACCEPT}}),   // one 32-bit value per manager port
        .M_REGIONS    (1),
        // Address map: subordinate 1 at 0x0002_0000, subordinate 0 at 0x0000_0000 (port 0 in the low bits),
        // both 2^16 = 64 KB. Everything else is unmapped -> DECERR.
        .M_BASE_ADDR  ({32'h0002_0000, 32'h0000_0000}),
        .M_ADDR_WIDTH ({32'd16, 32'd16}),
        .M_ISSUE      ({M_COUNT{32'd4}})
        // all other parameters keep their defaults (see rtl/axi_crossbar.v)
    ) dut (
        .clk(clk), .rst(rst),
        // manager side
        .s_axi_awid(s_awid), .s_axi_awaddr(s_awaddr), .s_axi_awlen(s_awlen), .s_axi_awsize(s_awsize),
        .s_axi_awburst(s_awburst), .s_axi_awlock(s_awlock), .s_axi_awcache(s_awcache), .s_axi_awprot(s_awprot),
        .s_axi_awqos(s_awqos), .s_axi_awuser({S_COUNT{1'b0}}), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
        .s_axi_wdata(s_wdata), .s_axi_wstrb(s_wstrb), .s_axi_wlast(s_wlast), .s_axi_wuser({S_COUNT{1'b0}}),
        .s_axi_wvalid(s_wvalid), .s_axi_wready(s_wready),
        .s_axi_bid(s_bid), .s_axi_bresp(s_bresp), .s_axi_buser(), .s_axi_bvalid(s_bvalid), .s_axi_bready(s_bready),
        .s_axi_arid(s_arid), .s_axi_araddr(s_araddr), .s_axi_arlen(s_arlen), .s_axi_arsize(s_arsize),
        .s_axi_arburst(s_arburst), .s_axi_arlock(s_arlock), .s_axi_arcache(s_arcache), .s_axi_arprot(s_arprot),
        .s_axi_arqos(s_arqos), .s_axi_aruser({S_COUNT{1'b0}}), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
        .s_axi_rid(s_rid), .s_axi_rdata(s_rdata), .s_axi_rresp(s_rresp), .s_axi_rlast(s_rlast), .s_axi_ruser(),
        .s_axi_rvalid(s_rvalid), .s_axi_rready(s_rready),
        // subordinate side
        .m_axi_awid(m_awid), .m_axi_awaddr(m_awaddr), .m_axi_awlen(m_awlen), .m_axi_awsize(m_awsize),
        .m_axi_awburst(m_awburst), .m_axi_awlock(m_awlock), .m_axi_awcache(m_awcache), .m_axi_awprot(m_awprot),
        .m_axi_awqos(m_awqos), .m_axi_awregion(m_awregion), .m_axi_awuser(), .m_axi_awvalid(m_awvalid),
        .m_axi_awready(m_awready),
        .m_axi_wdata(m_wdata), .m_axi_wstrb(m_wstrb), .m_axi_wlast(m_wlast), .m_axi_wuser(),
        .m_axi_wvalid(m_wvalid), .m_axi_wready(m_wready),
        .m_axi_bid(m_bid), .m_axi_bresp(m_bresp), .m_axi_buser({M_COUNT{1'b0}}), .m_axi_bvalid(m_bvalid),
        .m_axi_bready(m_bready),
        .m_axi_arid(m_arid), .m_axi_araddr(m_araddr), .m_axi_arlen(m_arlen), .m_axi_arsize(m_arsize),
        .m_axi_arburst(m_arburst), .m_axi_arlock(m_arlock), .m_axi_arcache(m_arcache), .m_axi_arprot(m_arprot),
        .m_axi_arqos(m_arqos), .m_axi_arregion(m_arregion), .m_axi_aruser(), .m_axi_arvalid(m_arvalid),
        .m_axi_arready(m_arready),
        .m_axi_rid(m_rid), .m_axi_rdata(m_rdata), .m_axi_rresp(m_rresp), .m_axi_rlast(m_rlast),
        .m_axi_ruser({M_COUNT{1'b0}}), .m_axi_rvalid(m_rvalid), .m_axi_rready(m_rready)
    );

    // ---------------- connect manager-side interfaces ----------------
    // Testbench (manager driver) drives AW/W/AR and BREADY/RREADY -> into the DUT.
    // DUT drives AWREADY/WREADY/ARREADY and B/R -> into the interface.
    for (genvar i = 0; i < S_COUNT; i++) begin : g_mgr
        // AW: interface -> DUT (only ID bits [3:0]; bit 4 is not connected, the driver keeps it 0)
        assign s_awid   [i*S_ID_W +: S_ID_W] = mgr_if[i].awid[S_ID_W-1:0];
        assign s_awaddr [i*ADDR_W +: ADDR_W] = mgr_if[i].awaddr;
        assign s_awlen  [i*8 +: 8]           = mgr_if[i].awlen;
        assign s_awsize [i*3 +: 3]           = mgr_if[i].awsize;
        assign s_awburst[i*2 +: 2]           = mgr_if[i].awburst;
        assign s_awlock [i]                  = mgr_if[i].awlock;
        assign s_awcache[i*4 +: 4]           = mgr_if[i].awcache;
        assign s_awprot [i*3 +: 3]           = mgr_if[i].awprot;
        assign s_awqos  [i*4 +: 4]           = mgr_if[i].awqos;
        assign s_awvalid[i]                  = mgr_if[i].awvalid;
        assign mgr_if[i].awready             = s_awready[i];
        assign mgr_if[i].awregion            = 4'd0;   // no region signal on the manager side
        // W: interface -> DUT
        assign s_wdata  [i*DATA_W +: DATA_W] = mgr_if[i].wdata;
        assign s_wstrb  [i*STRB_W +: STRB_W] = mgr_if[i].wstrb;
        assign s_wlast  [i]                  = mgr_if[i].wlast;
        assign s_wvalid [i]                  = mgr_if[i].wvalid;
        assign mgr_if[i].wready              = s_wready[i];
        // B: DUT -> interface (4-bit ID widened to 5 bits with a 0 on top)
        assign mgr_if[i].bid                 = {1'b0, s_bid[i*S_ID_W +: S_ID_W]};
        assign mgr_if[i].bresp               = s_bresp[i*2 +: 2];
        assign mgr_if[i].bvalid              = s_bvalid[i];
        assign s_bready [i]                  = mgr_if[i].bready;
        // AR: interface -> DUT
        assign s_arid   [i*S_ID_W +: S_ID_W] = mgr_if[i].arid[S_ID_W-1:0];
        assign s_araddr [i*ADDR_W +: ADDR_W] = mgr_if[i].araddr;
        assign s_arlen  [i*8 +: 8]           = mgr_if[i].arlen;
        assign s_arsize [i*3 +: 3]           = mgr_if[i].arsize;
        assign s_arburst[i*2 +: 2]           = mgr_if[i].arburst;
        assign s_arlock [i]                  = mgr_if[i].arlock;
        assign s_arcache[i*4 +: 4]           = mgr_if[i].arcache;
        assign s_arprot [i*3 +: 3]           = mgr_if[i].arprot;
        assign s_arqos  [i*4 +: 4]           = mgr_if[i].arqos;
        assign s_arvalid[i]                  = mgr_if[i].arvalid;
        assign mgr_if[i].arready             = s_arready[i];
        assign mgr_if[i].arregion            = 4'd0;
        // R: DUT -> interface
        assign mgr_if[i].rid                 = {1'b0, s_rid[i*S_ID_W +: S_ID_W]};
        assign mgr_if[i].rdata               = s_rdata[i*DATA_W +: DATA_W];
        assign mgr_if[i].rresp               = s_rresp[i*2 +: 2];
        assign mgr_if[i].rlast               = s_rlast[i];
        assign mgr_if[i].rvalid              = s_rvalid[i];
        assign s_rready [i]                  = mgr_if[i].rready;
    end

    // ---------------- connect subordinate-side interfaces ----------------
    // DUT drives AW/W/AR and BREADY/RREADY -> into the interface.
    // Testbench (subordinate responder) drives AWREADY/WREADY/ARREADY and B/R -> into the DUT.
    for (genvar j = 0; j < M_COUNT; j++) begin : g_sub
        // AW: DUT -> interface (full 5-bit widened ID)
        assign sub_if[j].awid                = m_awid   [j*M_ID_W +: M_ID_W];
        assign sub_if[j].awaddr              = m_awaddr [j*ADDR_W +: ADDR_W];
        assign sub_if[j].awlen               = m_awlen  [j*8 +: 8];
        assign sub_if[j].awsize              = m_awsize [j*3 +: 3];
        assign sub_if[j].awburst             = m_awburst[j*2 +: 2];
        assign sub_if[j].awlock              = m_awlock [j];
        assign sub_if[j].awcache             = m_awcache[j*4 +: 4];
        assign sub_if[j].awprot              = m_awprot [j*3 +: 3];
        assign sub_if[j].awqos               = m_awqos  [j*4 +: 4];
        assign sub_if[j].awregion            = m_awregion[j*4 +: 4];
        assign sub_if[j].awvalid             = m_awvalid[j];
        assign m_awready[j]                  = sub_if[j].awready;
        // W: DUT -> interface
        assign sub_if[j].wdata               = m_wdata  [j*DATA_W +: DATA_W];
        assign sub_if[j].wstrb               = m_wstrb  [j*STRB_W +: STRB_W];
        assign sub_if[j].wlast               = m_wlast  [j];
        assign sub_if[j].wvalid              = m_wvalid [j];
        assign m_wready[j]                   = sub_if[j].wready;
        // B: interface -> DUT
        assign m_bid    [j*M_ID_W +: M_ID_W] = sub_if[j].bid;
        assign m_bresp  [j*2 +: 2]           = sub_if[j].bresp;
        assign m_bvalid [j]                  = sub_if[j].bvalid;
        assign sub_if[j].bready              = m_bready[j];
        // AR: DUT -> interface
        assign sub_if[j].arid                = m_arid   [j*M_ID_W +: M_ID_W];
        assign sub_if[j].araddr              = m_araddr [j*ADDR_W +: ADDR_W];
        assign sub_if[j].arlen               = m_arlen  [j*8 +: 8];
        assign sub_if[j].arsize              = m_arsize [j*3 +: 3];
        assign sub_if[j].arburst             = m_arburst[j*2 +: 2];
        assign sub_if[j].arlock              = m_arlock [j];
        assign sub_if[j].arcache             = m_arcache[j*4 +: 4];
        assign sub_if[j].arprot              = m_arprot [j*3 +: 3];
        assign sub_if[j].arqos               = m_arqos  [j*4 +: 4];
        assign sub_if[j].arregion            = m_arregion[j*4 +: 4];
        assign sub_if[j].arvalid             = m_arvalid[j];
        assign m_arready[j]                  = sub_if[j].arready;
        // R: interface -> DUT
        assign m_rid    [j*M_ID_W +: M_ID_W] = sub_if[j].rid;
        assign m_rdata  [j*DATA_W +: DATA_W] = sub_if[j].rdata;
        assign m_rresp  [j*2 +: 2]           = sub_if[j].rresp;
        assign m_rlast  [j]                  = sub_if[j].rlast;
        assign m_rvalid [j]                  = sub_if[j].rvalid;
        assign sub_if[j].rready              = m_rready[j];
    end

    // ---------------- UVM start ----------------

    initial begin
        // Store the four interfaces under fixed names. Literal indices (0, 1) are constants, so this
        // works inside a normal initial block (a generate loop would only be needed for a loop-variable
        // index). Doing it here, BEFORE run_test(), also avoids any
        // race with the start of the UVM build phase.
        uvm_config_db #(virtual axi_if)::set(null, "*", "mgr_vif_0", mgr_if[0]);
        uvm_config_db #(virtual axi_if)::set(null, "*", "mgr_vif_1", mgr_if[1]);
        uvm_config_db #(virtual axi_if)::set(null, "*", "sub_vif_0", sub_if[0]);
        uvm_config_db #(virtual axi_if)::set(null, "*", "sub_vif_1", sub_if[1]);
        run_test();
    end

    // Protocol assertions (tb/sva/axi_sva.sv) on all four AXI ports: bind puts one axi_sva (an interface,
    // because a module may not be instantiated inside an interface)
    // inside EVERY axi_if instance; .* connects its ports to the interface signals of the same name.
    bind axi_if axi_sva u_sva (.*);

    // Subordinate-port assertions (tb/sva/axi_sub_sva.sv): routing A4/A5, region A6, issue limit A9.
    // These need to know which port they watch, so they are instantiated per port instead of bound.
    for (genvar j = 0; j < M_COUNT; j++) begin : g_sub_sva
        axi_sub_sva #(.PORT(j), .REGION_HI(j == 0 ? 16'h0000 : 16'h0002), .M_ISSUE(4)) u_sub_sva (
            .clk     (clk),                .rst     (rst),
            .awaddr  (sub_if[j].awaddr),   .awregion(sub_if[j].awregion),
            .awvalid (sub_if[j].awvalid),  .awready (sub_if[j].awready),
            .bvalid  (sub_if[j].bvalid),   .bready  (sub_if[j].bready),
            .araddr  (sub_if[j].araddr),   .arregion(sub_if[j].arregion),
            .arvalid (sub_if[j].arvalid),  .arready (sub_if[j].arready),
            .rvalid  (sub_if[j].rvalid),   .rready  (sub_if[j].rready),   .rlast(sub_if[j].rlast));
    end

    // Optional waveform dump for DVE: add +dump to the simv command line.
    initial if ($test$plusargs("dump")) $vcdpluson;

endmodule : top
