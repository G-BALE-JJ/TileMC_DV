// CPU-less top-level DUT wrapper for VCS/UVM verification.
// Integrates CSR controller, ICB-to-HBM descriptor bridge, 4x 512b->2x256b
// AXI pair splitters, and the full accelerator core (system_top).
module accel_top #(
    parameter int ROW_BITS = 12
) (
    input  wire        clk,
    input  wire        rst_n,

    // Host handshake registers
    input  wire [31:0] host_request,
    output wire [31:0] cpu_mailbox,

    // CSR ICB slave interface (base 0x1000_0000 -> csr_ctrl)
    input  wire        csr_cmd_valid,
    input  wire        csr_cmd_read,
    input  wire [31:0] csr_cmd_addr,
    input  wire [31:0] csr_cmd_wdata,
    input  wire [3:0]  csr_cmd_wmask,
    output wire        csr_cmd_ready,
    output wire        csr_rsp_valid,
    output wire        csr_rsp_err,
    input  wire        csr_rsp_ready,
    output wire [31:0] csr_rsp_rdata,

    // External memory / descriptor ICB slave interface (0x4000_0000 -> icb_hbm_bridge)
    input  wire        mem_cmd_valid,
    input  wire        mem_cmd_read,
    input  wire [31:0] mem_cmd_addr,
    input  wire [31:0] mem_cmd_wdata,
    input  wire [3:0]  mem_cmd_wmask,
    output wire        mem_cmd_ready,
    output wire        mem_rsp_valid,
    output wire        mem_rsp_err,
    input  wire        mem_rsp_ready,
    output wire [31:0] mem_rsp_rdata,

    // 16x 256-bit AXI4 Read-Only weight ports (M_G00 .. M_G15)
    output wire [15:0][3:0]   m_g_arid,
    output wire [15:0][31:0]  m_g_araddr,
    output wire [15:0][7:0]   m_g_arlen,
    output wire [15:0][2:0]   m_g_arsize,
    output wire [15:0][1:0]   m_g_arburst,
    output wire [15:0][2:0]   m_g_arprot,
    output wire [15:0][3:0]   m_g_arcache,
    output wire [15:0][3:0]   m_g_aruser,
    output wire [15:0]        m_g_arvalid,
    input  wire [15:0]        m_g_arready,
    input  wire [15:0][255:0] m_g_rdata,
    input  wire [15:0][1:0]   m_g_rresp,
    input  wire [15:0]        m_g_rlast,
    input  wire [15:0]        m_g_rvalid,
    output wire [15:0]        m_g_rready,

    // M_A0 / M_A1: 256-bit AXI4 Read-Only (paired from 512-bit DMA A)
    output wire [3:0]   m_a0_arid,
    output wire [31:0]  m_a0_araddr,
    output wire [7:0]   m_a0_arlen,
    output wire [2:0]   m_a0_arsize,
    output wire [1:0]   m_a0_arburst,
    output wire [2:0]   m_a0_arprot,
    output wire [3:0]   m_a0_arcache,
    output wire [3:0]   m_a0_aruser,
    output wire         m_a0_arvalid,
    input  wire         m_a0_arready,
    input  wire [255:0] m_a0_rdata,
    input  wire [1:0]   m_a0_rresp,
    input  wire         m_a0_rlast,
    input  wire         m_a0_rvalid,
    output wire         m_a0_rready,

    output wire [3:0]   m_a1_arid,
    output wire [31:0]  m_a1_araddr,
    output wire [7:0]   m_a1_arlen,
    output wire [2:0]   m_a1_arsize,
    output wire [1:0]   m_a1_arburst,
    output wire [2:0]   m_a1_arprot,
    output wire [3:0]   m_a1_arcache,
    output wire [3:0]   m_a1_aruser,
    output wire         m_a1_arvalid,
    input  wire         m_a1_arready,
    input  wire [255:0] m_a1_rdata,
    input  wire [1:0]   m_a1_rresp,
    input  wire         m_a1_rlast,
    input  wire         m_a1_rvalid,
    output wire         m_a1_rready,

    // M_B0 / M_B1: 256-bit AXI4 Read-Only (paired from 512-bit DMA B)
    output wire [3:0]   m_b0_arid,
    output wire [31:0]  m_b0_araddr,
    output wire [7:0]   m_b0_arlen,
    output wire [2:0]   m_b0_arsize,
    output wire [1:0]   m_b0_arburst,
    output wire [2:0]   m_b0_arprot,
    output wire [3:0]   m_b0_arcache,
    output wire [3:0]   m_b0_aruser,
    output wire         m_b0_arvalid,
    input  wire         m_b0_arready,
    input  wire [255:0] m_b0_rdata,
    input  wire [1:0]   m_b0_rresp,
    input  wire         m_b0_rlast,
    input  wire         m_b0_rvalid,
    output wire         m_b0_rready,

    output wire [3:0]   m_b1_arid,
    output wire [31:0]  m_b1_araddr,
    output wire [7:0]   m_b1_arlen,
    output wire [2:0]   m_b1_arsize,
    output wire [1:0]   m_b1_arburst,
    output wire [2:0]   m_b1_arprot,
    output wire [3:0]   m_b1_arcache,
    output wire [3:0]   m_b1_aruser,
    output wire         m_b1_arvalid,
    input  wire         m_b1_arready,
    input  wire [255:0] m_b1_rdata,
    input  wire [1:0]   m_b1_rresp,
    input  wire         m_b1_rlast,
    input  wire         m_b1_rvalid,
    output wire         m_b1_rready,

    // M_C0 / M_C1: 256-bit AXI4 Write-Only (paired from 512-bit DMA C)
    output wire [3:0]   m_c0_awid,
    output wire [31:0]  m_c0_awaddr,
    output wire [7:0]   m_c0_awlen,
    output wire [2:0]   m_c0_awsize,
    output wire [1:0]   m_c0_awburst,
    output wire [2:0]   m_c0_awprot,
    output wire [3:0]   m_c0_awcache,
    output wire [3:0]   m_c0_awuser,
    output wire         m_c0_awvalid,
    input  wire         m_c0_awready,
    output wire [255:0] m_c0_wdata,
    output wire [31:0]  m_c0_wstrb,
    output wire         m_c0_wlast,
    output wire         m_c0_wvalid,
    input  wire         m_c0_wready,
    input  wire [1:0]   m_c0_bresp,
    input  wire         m_c0_bvalid,
    output wire         m_c0_bready,

    output wire [3:0]   m_c1_awid,
    output wire [31:0]  m_c1_awaddr,
    output wire [7:0]   m_c1_awlen,
    output wire [2:0]   m_c1_awsize,
    output wire [1:0]   m_c1_awburst,
    output wire [2:0]   m_c1_awprot,
    output wire [3:0]   m_c1_awcache,
    output wire [3:0]   m_c1_awuser,
    output wire         m_c1_awvalid,
    input  wire         m_c1_awready,
    output wire [255:0] m_c1_wdata,
    output wire [31:0]  m_c1_wstrb,
    output wire         m_c1_wlast,
    output wire         m_c1_wvalid,
    input  wire         m_c1_wready,
    input  wire [1:0]   m_c1_bresp,
    input  wire         m_c1_bvalid,
    output wire         m_c1_bready,

    // M_KV0 / M_KV1: 256-bit AXI4 Read-Write (paired from 512-bit DMA KV)
    output wire [3:0]   m_kv0_arid,
    output wire [31:0]  m_kv0_araddr,
    output wire [7:0]   m_kv0_arlen,
    output wire [2:0]   m_kv0_arsize,
    output wire [1:0]   m_kv0_arburst,
    output wire [2:0]   m_kv0_arprot,
    output wire [3:0]   m_kv0_arcache,
    output wire [3:0]   m_kv0_aruser,
    output wire         m_kv0_arvalid,
    input  wire         m_kv0_arready,
    input  wire [255:0] m_kv0_rdata,
    input  wire [1:0]   m_kv0_rresp,
    input  wire         m_kv0_rlast,
    input  wire         m_kv0_rvalid,
    output wire         m_kv0_rready,
    output wire [3:0]   m_kv0_awid,
    output wire [31:0]  m_kv0_awaddr,
    output wire [7:0]   m_kv0_awlen,
    output wire [2:0]   m_kv0_awsize,
    output wire [1:0]   m_kv0_awburst,
    output wire [2:0]   m_kv0_awprot,
    output wire [3:0]   m_kv0_awcache,
    output wire [3:0]   m_kv0_awuser,
    output wire         m_kv0_awvalid,
    input  wire         m_kv0_awready,
    output wire [255:0] m_kv0_wdata,
    output wire [31:0]  m_kv0_wstrb,
    output wire         m_kv0_wlast,
    output wire         m_kv0_wvalid,
    input  wire         m_kv0_wready,
    input  wire [1:0]   m_kv0_bresp,
    input  wire         m_kv0_bvalid,
    output wire         m_kv0_bready,

    output wire [3:0]   m_kv1_arid,
    output wire [31:0]  m_kv1_araddr,
    output wire [7:0]   m_kv1_arlen,
    output wire [2:0]   m_kv1_arsize,
    output wire [1:0]   m_kv1_arburst,
    output wire [2:0]   m_kv1_arprot,
    output wire [3:0]   m_kv1_arcache,
    output wire [3:0]   m_kv1_aruser,
    output wire         m_kv1_arvalid,
    input  wire         m_kv1_arready,
    input  wire [255:0] m_kv1_rdata,
    input  wire [1:0]   m_kv1_rresp,
    input  wire         m_kv1_rlast,
    input  wire         m_kv1_rvalid,
    output wire         m_kv1_rready,
    output wire [3:0]   m_kv1_awid,
    output wire [31:0]  m_kv1_awaddr,
    output wire [7:0]   m_kv1_awlen,
    output wire [2:0]   m_kv1_awsize,
    output wire [1:0]   m_kv1_awburst,
    output wire [2:0]   m_kv1_awprot,
    output wire [3:0]   m_kv1_awcache,
    output wire [3:0]   m_kv1_awuser,
    output wire         m_kv1_awvalid,
    input  wire         m_kv1_awready,
    output wire [255:0] m_kv1_wdata,
    output wire [31:0]  m_kv1_wstrb,
    output wire         m_kv1_wlast,
    output wire         m_kv1_wvalid,
    input  wire         m_kv1_wready,
    input  wire [1:0]   m_kv1_bresp,
    input  wire         m_kv1_bvalid,
    output wire         m_kv1_bready,

    // M_CPU: 256-bit AXI4 Read-Write (from icb_hbm_bridge)
    output wire [31:0]  m_cpu_awaddr,
    output wire [2:0]   m_cpu_awprot,
    output wire         m_cpu_awvalid,
    input  wire         m_cpu_awready,
    output wire [7:0]   m_cpu_awlen,
    output wire [7:0]   m_cpu_arlen,
    output wire [2:0]   m_cpu_awsize,
    output wire [2:0]   m_cpu_arsize,
    output wire [1:0]   m_cpu_awburst,
    output wire [1:0]   m_cpu_arburst,
    output wire         m_cpu_wlast,
    input  wire         m_cpu_rlast,
    output wire [255:0] m_cpu_wdata,
    output wire [31:0]  m_cpu_wstrb,
    output wire         m_cpu_wvalid,
    input  wire         m_cpu_wready,
    input  wire [1:0]   m_cpu_bresp,
    input  wire         m_cpu_bvalid,
    output wire         m_cpu_bready,
    output wire [31:0]  m_cpu_araddr,
    output wire [2:0]   m_cpu_arprot,
    output wire         m_cpu_arvalid,
    input  wire         m_cpu_arready,
    input  wire [255:0] m_cpu_rdata,
    input  wire [1:0]   m_cpu_rresp,
    input  wire         m_cpu_rvalid,
    output wire         m_cpu_rready
);

    // 16-channel weight AXI4 read-only mapping (prepend HBM PC index [31:28])
    wire [15:0]        g_arvalid;
    wire [15:0]        g_arready;
    wire [15:0][27:0]  g_araddr;
    wire [15:0][7:0]   g_arlen;
    wire [15:0][255:0] g_rdata;
    wire [15:0][1:0]   g_rresp;
    wire [15:0]        g_rlast;
    wire [15:0]        g_rvalid;
    wire [15:0]        g_rready;

    for (genvar i = 0; i < 16; i++) begin : gen_g_axi
        assign m_g_arid[i]    = 4'd0;
        assign m_g_araddr[i]  = {i[3:0], g_araddr[i]};
        assign m_g_arlen[i]   = g_arlen[i];
        assign m_g_arsize[i]  = 3'd5;
        assign m_g_arburst[i] = 2'd1;
        assign m_g_arprot[i]  = 3'd0;
        assign m_g_arcache[i] = 4'd3;
        assign m_g_aruser[i]  = 4'd0;
        assign m_g_arvalid[i] = g_arvalid[i];
        assign g_arready[i]   = m_g_arready[i];
        assign g_rdata[i]     = m_g_rdata[i];
        assign g_rresp[i]     = m_g_rresp[i];
        assign g_rlast[i]     = m_g_rlast[i];
        assign g_rvalid[i]    = m_g_rvalid[i];
        assign m_g_rready[i]  = g_rready[i];
    end

    // Internal control signals between csr_ctrl and system_top
    wire                cmd_valid;
    wire                cmd_load;
    wire                cmd_ready;
    wire                cmd_reject;
    wire [1:0]          cmd_lane;
    wire [1:0]          cmd_bank;
    wire [ROW_BITS-1:0] cmd_row;
    wire [63:0]         cmd_addr;
    wire [22:0]         cmd_bytes;
    wire [3:0]          dma_busy;
    wire [3:0]          dma_done;
    wire [3:0]          dma_error;
    wire [3:0]          dma_fault;

    wire                feed_valid;
    wire                first;
    wire                last;
    wire                accumulate;
    wire [3:0]          mode;
    wire [1:0]          a_bank;
    wire [1:0]          b_bank;
    wire [ROW_BITS-1:0] a_row;
    wire [ROW_BITS-1:0] b_row;
    wire                feed_ready;
    wire                tile_valid;

    wire                store_start;
    wire [1:0]          dst_bank;
    wire [ROW_BITS-1:0] dst_row;
    wire                store_ready;
    wire                store_done;
    wire                store_reject;

    wire                copy_valid;
    wire [1:0]          copy_src_bank;
    wire [1:0]          copy_dst_bank;
    wire [ROW_BITS-1:0] copy_src_row;
    wire [ROW_BITS-1:0] copy_dst_row;
    wire [ROW_BITS+6:0] copy_bytes;
    wire                copy_ready;
    wire                copy_done;
    wire                copy_error;

    wire                issue_valid;
    wire [208:0]        command;
    wire                sfu_issue_ready;
    wire                busy;
    wire                done;
    wire                format_error;

    wire                profile_start;
    wire                profile_stop;
    wire                profile_active;
    wire [47:0]         profile_cycles;
    wire [47:0]         profile_te_cycles;
    wire [47:0]         profile_dma_cycles;
    wire [47:0]         profile_sfu_cycles;
    wire [47:0]         profile_vpu_cycles;

    wire                cfg_rms_accurate;
    wire                cfg_lut_accurate;
    wire [287:0]        cfg;

    // 512-bit internal AXI4 buses between system_top and hbm_axi_pair splitters
    wire [3:0]   m_a_arid;
    wire [63:0]  m_a_araddr;
    wire [7:0]   m_a_arlen;
    wire [2:0]   m_a_arsize;
    wire [1:0]   m_a_arburst;
    wire [2:0]   m_a_arprot;
    wire [3:0]   m_a_arcache;
    wire [3:0]   m_a_aruser;
    wire         m_a_arvalid;
    wire         m_a_arready;
    wire [511:0] m_a_rdata;
    wire [1:0]   m_a_rresp;
    wire         m_a_rlast;
    wire         m_a_rvalid;
    wire         m_a_rready;

    wire [3:0]   m_b_arid;
    wire [63:0]  m_b_araddr;
    wire [7:0]   m_b_arlen;
    wire [2:0]   m_b_arsize;
    wire [1:0]   m_b_arburst;
    wire [2:0]   m_b_arprot;
    wire [3:0]   m_b_arcache;
    wire [3:0]   m_b_aruser;
    wire         m_b_arvalid;
    wire         m_b_arready;
    wire [511:0] m_b_rdata;
    wire [1:0]   m_b_rresp;
    wire         m_b_rlast;
    wire         m_b_rvalid;
    wire         m_b_rready;

    wire [3:0]   m_c_awid;
    wire [63:0]  m_c_awaddr;
    wire [7:0]   m_c_awlen;
    wire [2:0]   m_c_awsize;
    wire [1:0]   m_c_awburst;
    wire [2:0]   m_c_awprot;
    wire [3:0]   m_c_awcache;
    wire [3:0]   m_c_awuser;
    wire         m_c_awvalid;
    wire         m_c_awready;
    wire [511:0] m_c_wdata;
    wire [63:0]  m_c_wstrb;
    wire         m_c_wlast;
    wire         m_c_wvalid;
    wire         m_c_wready;
    wire [1:0]   m_c_bresp;
    wire         m_c_bvalid;
    wire         m_c_bready;

    wire [3:0]   m_kv_arid;
    wire [63:0]  m_kv_araddr;
    wire [7:0]   m_kv_arlen;
    wire [2:0]   m_kv_arsize;
    wire [1:0]   m_kv_arburst;
    wire [2:0]   m_kv_arprot;
    wire [3:0]   m_kv_arcache;
    wire [3:0]   m_kv_aruser;
    wire         m_kv_arvalid;
    wire         m_kv_arready;
    wire [511:0] m_kv_rdata;
    wire [1:0]   m_kv_rresp;
    wire         m_kv_rlast;
    wire         m_kv_rvalid;
    wire         m_kv_rready;
    wire [3:0]   m_kv_awid;
    wire [63:0]  m_kv_awaddr;
    wire [7:0]   m_kv_awlen;
    wire [2:0]   m_kv_awsize;
    wire [1:0]   m_kv_awburst;
    wire [2:0]   m_kv_awprot;
    wire [3:0]   m_kv_awcache;
    wire [3:0]   m_kv_awuser;
    wire         m_kv_awvalid;
    wire         m_kv_awready;
    wire [511:0] m_kv_wdata;
    wire [63:0]  m_kv_wstrb;
    wire         m_kv_wlast;
    wire         m_kv_wvalid;
    wire         m_kv_wready;
    wire [1:0]   m_kv_bresp;
    wire         m_kv_bvalid;
    wire         m_kv_bready;

    hbm_axi_pair #(.READ_ENABLE(1'b1), .WRITE_ENABLE(1'b0)) u_a_pair (
        .clk(clk), .rst_n(rst_n),
        .s_arid(m_a_arid),       .m_arid({m_a1_arid, m_a0_arid}),
        .s_araddr(m_a_araddr),   .m_araddr({m_a1_araddr, m_a0_araddr}),
        .s_arlen(m_a_arlen),     .m_arlen({m_a1_arlen, m_a0_arlen}),
        .s_arsize(m_a_arsize),   .m_arsize({m_a1_arsize, m_a0_arsize}),
        .s_arburst(m_a_arburst), .m_arburst({m_a1_arburst, m_a0_arburst}),
        .s_arprot(m_a_arprot),   .m_arprot({m_a1_arprot, m_a0_arprot}),
        .s_arcache(m_a_arcache), .m_arcache({m_a1_arcache, m_a0_arcache}),
        .s_aruser(m_a_aruser),   .m_aruser({m_a1_aruser, m_a0_aruser}),
        .s_arvalid(m_a_arvalid), .m_arvalid({m_a1_arvalid, m_a0_arvalid}),
        .s_arready(m_a_arready), .m_arready({m_a1_arready, m_a0_arready}),
        .s_rdata(m_a_rdata),     .m_rdata({m_a1_rdata, m_a0_rdata}),
        .s_rresp(m_a_rresp),     .m_rresp({m_a1_rresp, m_a0_rresp}),
        .s_rlast(m_a_rlast),     .m_rlast({m_a1_rlast, m_a0_rlast}),
        .s_rvalid(m_a_rvalid),   .m_rvalid({m_a1_rvalid, m_a0_rvalid}),
        .s_rready(m_a_rready),   .m_rready({m_a1_rready, m_a0_rready}),
        .s_awvalid(1'b0), .s_wvalid(1'b0), .s_bready(1'b0),
        .m_awready(2'b0), .m_wready(2'b0), .m_bvalid(2'b0)
    );

    hbm_axi_pair #(.READ_ENABLE(1'b1), .WRITE_ENABLE(1'b0)) u_b_pair (
        .clk(clk), .rst_n(rst_n),
        .s_arid(m_b_arid),       .m_arid({m_b1_arid, m_b0_arid}),
        .s_araddr(m_b_araddr),   .m_araddr({m_b1_araddr, m_b0_araddr}),
        .s_arlen(m_b_arlen),     .m_arlen({m_b1_arlen, m_b0_arlen}),
        .s_arsize(m_b_arsize),   .m_arsize({m_b1_arsize, m_b0_arsize}),
        .s_arburst(m_b_arburst), .m_arburst({m_b1_arburst, m_b0_arburst}),
        .s_arprot(m_b_arprot),   .m_arprot({m_b1_arprot, m_b0_arprot}),
        .s_arcache(m_b_arcache), .m_arcache({m_b1_arcache, m_b0_arcache}),
        .s_aruser(m_b_aruser),   .m_aruser({m_b1_aruser, m_b0_aruser}),
        .s_arvalid(m_b_arvalid), .m_arvalid({m_b1_arvalid, m_b0_arvalid}),
        .s_arready(m_b_arready), .m_arready({m_b1_arready, m_b0_arready}),
        .s_rdata(m_b_rdata),     .m_rdata({m_b1_rdata, m_b0_rdata}),
        .s_rresp(m_b_rresp),     .m_rresp({m_b1_rresp, m_b0_rresp}),
        .s_rlast(m_b_rlast),     .m_rlast({m_b1_rlast, m_b0_rlast}),
        .s_rvalid(m_b_rvalid),   .m_rvalid({m_b1_rvalid, m_b0_rvalid}),
        .s_rready(m_b_rready),   .m_rready({m_b1_rready, m_b0_rready}),
        .s_awvalid(1'b0), .s_wvalid(1'b0), .s_bready(1'b0),
        .m_awready(2'b0), .m_wready(2'b0), .m_bvalid(2'b0)
    );

    hbm_axi_pair #(.READ_ENABLE(1'b0), .WRITE_ENABLE(1'b1)) u_c_pair (
        .clk(clk), .rst_n(rst_n),
        .s_awid(m_c_awid),       .m_awid({m_c1_awid, m_c0_awid}),
        .s_awaddr(m_c_awaddr),   .m_awaddr({m_c1_awaddr, m_c0_awaddr}),
        .s_awlen(m_c_awlen),     .m_awlen({m_c1_awlen, m_c0_awlen}),
        .s_awsize(m_c_awsize),   .m_awsize({m_c1_awsize, m_c0_awsize}),
        .s_awburst(m_c_awburst), .m_awburst({m_c1_awburst, m_c0_awburst}),
        .s_awprot(m_c_awprot),   .m_awprot({m_c1_awprot, m_c0_awprot}),
        .s_awcache(m_c_awcache), .m_awcache({m_c1_awcache, m_c0_awcache}),
        .s_awuser(m_c_awuser),   .m_awuser({m_c1_awuser, m_c0_awuser}),
        .s_awvalid(m_c_awvalid), .m_awvalid({m_c1_awvalid, m_c0_awvalid}),
        .s_awready(m_c_awready), .m_awready({m_c1_awready, m_c0_awready}),
        .s_wdata(m_c_wdata),     .m_wdata({m_c1_wdata, m_c0_wdata}),
        .s_wstrb(m_c_wstrb),     .m_wstrb({m_c1_wstrb, m_c0_wstrb}),
        .s_wlast(m_c_wlast),     .m_wlast({m_c1_wlast, m_c0_wlast}),
        .s_wvalid(m_c_wvalid),   .m_wvalid({m_c1_wvalid, m_c0_wvalid}),
        .s_wready(m_c_wready),   .m_wready({m_c1_wready, m_c0_wready}),
        .s_bresp(m_c_bresp),     .m_bresp({m_c1_bresp, m_c0_bresp}),
        .s_bvalid(m_c_bvalid),   .m_bvalid({m_c1_bvalid, m_c0_bvalid}),
        .s_bready(m_c_bready),   .m_bready({m_c1_bready, m_c0_bready}),
        .s_arvalid(1'b0), .s_rready(1'b0),
        .m_arready(2'b0), .m_rvalid(2'b0)
    );

    hbm_axi_pair #(.READ_ENABLE(1'b1), .WRITE_ENABLE(1'b1)) u_kv_pair (
        .clk(clk), .rst_n(rst_n),
        .s_arid(m_kv_arid),       .m_arid({m_kv1_arid, m_kv0_arid}),
        .s_araddr(m_kv_araddr),   .m_araddr({m_kv1_araddr, m_kv0_araddr}),
        .s_arlen(m_kv_arlen),     .m_arlen({m_kv1_arlen, m_kv0_arlen}),
        .s_arsize(m_kv_arsize),   .m_arsize({m_kv1_arsize, m_kv0_arsize}),
        .s_arburst(m_kv_arburst), .m_arburst({m_kv1_arburst, m_kv0_arburst}),
        .s_arprot(m_kv_arprot),   .m_arprot({m_kv1_arprot, m_kv0_arprot}),
        .s_arcache(m_kv_arcache), .m_arcache({m_kv1_arcache, m_kv0_arcache}),
        .s_aruser(m_kv_aruser),   .m_aruser({m_kv1_aruser, m_kv0_aruser}),
        .s_arvalid(m_kv_arvalid), .m_arvalid({m_kv1_arvalid, m_kv0_arvalid}),
        .s_arready(m_kv_arready), .m_arready({m_kv1_arready, m_kv0_arready}),
        .s_rdata(m_kv_rdata),     .m_rdata({m_kv1_rdata, m_kv0_rdata}),
        .s_rresp(m_kv_rresp),     .m_rresp({m_kv1_rresp, m_kv0_rresp}),
        .s_rlast(m_kv_rlast),     .m_rlast({m_kv1_rlast, m_kv0_rlast}),
        .s_rvalid(m_kv_rvalid),   .m_rvalid({m_kv1_rvalid, m_kv0_rvalid}),
        .s_rready(m_kv_rready),   .m_rready({m_kv1_rready, m_kv0_rready}),
        .s_awid(m_kv_awid),       .m_awid({m_kv1_awid, m_kv0_awid}),
        .s_awaddr(m_kv_awaddr),   .m_awaddr({m_kv1_awaddr, m_kv0_awaddr}),
        .s_awlen(m_kv_awlen),     .m_awlen({m_kv1_awlen, m_kv0_awlen}),
        .s_awsize(m_kv_awsize),   .m_awsize({m_kv1_awsize, m_kv0_awsize}),
        .s_awburst(m_kv_awburst), .m_awburst({m_kv1_awburst, m_kv0_awburst}),
        .s_awprot(m_kv_awprot),   .m_awprot({m_kv1_awprot, m_kv0_awprot}),
        .s_awcache(m_kv_awcache), .m_awcache({m_kv1_awcache, m_kv0_awcache}),
        .s_awuser(m_kv_awuser),   .m_awuser({m_kv1_awuser, m_kv0_awuser}),
        .s_awvalid(m_kv_awvalid), .m_awvalid({m_kv1_awvalid, m_kv0_awvalid}),
        .s_awready(m_kv_awready), .m_awready({m_kv1_awready, m_kv0_awready}),
        .s_wdata(m_kv_wdata),     .m_wdata({m_kv1_wdata, m_kv0_wdata}),
        .s_wstrb(m_kv_wstrb),     .m_wstrb({m_kv1_wstrb, m_kv0_wstrb}),
        .s_wlast(m_kv_wlast),     .m_wlast({m_kv1_wlast, m_kv0_wlast}),
        .s_wvalid(m_kv_wvalid),   .m_wvalid({m_kv1_wvalid, m_kv0_wvalid}),
        .s_wready(m_kv_wready),   .m_wready({m_kv1_wready, m_kv0_wready}),
        .s_bresp(m_kv_bresp),     .m_bresp({m_kv1_bresp, m_kv0_bresp}),
        .s_bvalid(m_kv_bvalid),   .m_bvalid({m_kv1_bvalid, m_kv0_bvalid}),
        .s_bready(m_kv_bready),   .m_bready({m_kv1_bready, m_kv0_bready})
    );

    icb_hbm_bridge u_icb_hbm (
        .clk(clk), .rst_n(rst_n),
        .mem_cmd_valid(mem_cmd_valid),
        .mem_cmd_read(mem_cmd_read),
        .mem_cmd_addr(mem_cmd_addr),
        .mem_cmd_wdata(mem_cmd_wdata),
        .mem_cmd_wmask(mem_cmd_wmask),
        .mem_cmd_ready(mem_cmd_ready),
        .mem_rsp_valid(mem_rsp_valid),
        .mem_rsp_err(mem_rsp_err),
        .mem_rsp_ready(mem_rsp_ready),
        .mem_rsp_rdata(mem_rsp_rdata),
        .m_cpu_awaddr(m_cpu_awaddr),
        .m_cpu_awprot(m_cpu_awprot),
        .m_cpu_awvalid(m_cpu_awvalid),
        .m_cpu_awready(m_cpu_awready),
        .m_cpu_awlen(m_cpu_awlen),
        .m_cpu_arlen(m_cpu_arlen),
        .m_cpu_awsize(m_cpu_awsize),
        .m_cpu_arsize(m_cpu_arsize),
        .m_cpu_awburst(m_cpu_awburst),
        .m_cpu_arburst(m_cpu_arburst),
        .m_cpu_wlast(m_cpu_wlast),
        .m_cpu_rlast(m_cpu_rlast),
        .m_cpu_wdata(m_cpu_wdata),
        .m_cpu_wstrb(m_cpu_wstrb),
        .m_cpu_wvalid(m_cpu_wvalid),
        .m_cpu_wready(m_cpu_wready),
        .m_cpu_bresp(m_cpu_bresp),
        .m_cpu_bvalid(m_cpu_bvalid),
        .m_cpu_bready(m_cpu_bready),
        .m_cpu_araddr(m_cpu_araddr),
        .m_cpu_arprot(m_cpu_arprot),
        .m_cpu_arvalid(m_cpu_arvalid),
        .m_cpu_arready(m_cpu_arready),
        .m_cpu_rdata(m_cpu_rdata),
        .m_cpu_rresp(m_cpu_rresp),
        .m_cpu_rvalid(m_cpu_rvalid),
        .m_cpu_rready(m_cpu_rready)
    );

    csr_ctrl #(.ROW_BITS(ROW_BITS)) u_csr_ctrl (
        .clk(clk), .rst_n(rst_n),
        .hbm_accept({
            m_kv1_rvalid & m_kv1_rready,
            m_kv0_rvalid & m_kv0_rready,
            m_b1_rvalid  & m_b1_rready,
            m_b0_rvalid  & m_b0_rready,
            m_a1_rvalid  & m_a1_rready,
            m_a0_rvalid  & m_a0_rready,
            g_rvalid     & g_rready
        }),
        .csr_cmd_valid(csr_cmd_valid),
        .csr_cmd_read(csr_cmd_read),
        .csr_cmd_addr(csr_cmd_addr),
        .csr_cmd_wdata(csr_cmd_wdata),
        .csr_cmd_wmask(csr_cmd_wmask),
        .csr_cmd_ready(csr_cmd_ready),
        .csr_rsp_valid(csr_rsp_valid),
        .csr_rsp_err(csr_rsp_err),
        .csr_rsp_ready(csr_rsp_ready),
        .csr_rsp_rdata(csr_rsp_rdata),
        .cmd_valid(cmd_valid),
        .cmd_load(cmd_load),
        .cmd_ready(cmd_ready),
        .cmd_reject(cmd_reject),
        .cmd_lane(cmd_lane),
        .cmd_bank(cmd_bank),
        .cmd_row(cmd_row),
        .cmd_addr(cmd_addr),
        .cmd_bytes(cmd_bytes),
        .dma_busy(dma_busy),
        .dma_done(dma_done),
        .dma_error(dma_error),
        .dma_fault(dma_fault),
        .feed_valid(feed_valid),
        .first(first),
        .last(last),
        .accumulate(accumulate),
        .mode(mode),
        .a_bank(a_bank),
        .b_bank(b_bank),
        .a_row(a_row),
        .b_row(b_row),
        .feed_ready(feed_ready),
        .tile_valid(tile_valid),
        .store_start(store_start),
        .dst_bank(dst_bank),
        .dst_row(dst_row),
        .store_ready(store_ready),
        .store_done(store_done),
        .store_reject(store_reject),
        .copy_valid(copy_valid),
        .copy_src_bank(copy_src_bank),
        .copy_dst_bank(copy_dst_bank),
        .copy_src_row(copy_src_row),
        .copy_dst_row(copy_dst_row),
        .copy_bytes(copy_bytes),
        .copy_ready(copy_ready),
        .copy_done(copy_done),
        .copy_error(copy_error),
        .issue_valid(issue_valid),
        .command(command),
        .sfu_issue_ready(sfu_issue_ready),
        .busy(busy),
        .done(done),
        .format_error(format_error),
        .profile_start(profile_start),
        .profile_stop(profile_stop),
        .profile_active(profile_active),
        .profile_cycles(profile_cycles),
        .profile_te_cycles(profile_te_cycles),
        .profile_dma_cycles(profile_dma_cycles),
        .profile_sfu_cycles(profile_sfu_cycles),
        .profile_vpu_cycles(profile_vpu_cycles),
        .cfg_rms_accurate(cfg_rms_accurate),
        .cfg_lut_accurate(cfg_lut_accurate),
        .cfg(cfg),
        .host_request(host_request),
        .cpu_mailbox(cpu_mailbox)
    );

    system_top #(.ROW_BITS(ROW_BITS)) u_system_top (
        .clk(clk), .rst_n(rst_n),
        .hbm_clk(clk), .hbm_rst_n(rst_n),
        .g_arvalid(g_arvalid),
        .g_arready(g_arready),
        .g_araddr(g_araddr),
        .g_arlen(g_arlen),
        .g_rdata(g_rdata),
        .g_rresp(g_rresp),
        .g_rlast(g_rlast),
        .g_rvalid(g_rvalid),
        .g_rready(g_rready),
        .a_mm2s_err(),
        .a_m_axi_mm2s_arid(m_a_arid),
        .a_m_axi_mm2s_araddr(m_a_araddr),
        .a_m_axi_mm2s_arlen(m_a_arlen),
        .a_m_axi_mm2s_arsize(m_a_arsize),
        .a_m_axi_mm2s_arburst(m_a_arburst),
        .a_m_axi_mm2s_arprot(m_a_arprot),
        .a_m_axi_mm2s_arcache(m_a_arcache),
        .a_m_axi_mm2s_aruser(m_a_aruser),
        .a_m_axi_mm2s_arvalid(m_a_arvalid),
        .a_m_axi_mm2s_arready(m_a_arready),
        .a_m_axi_mm2s_rdata(m_a_rdata),
        .a_m_axi_mm2s_rresp(m_a_rresp),
        .a_m_axi_mm2s_rlast(m_a_rlast),
        .a_m_axi_mm2s_rvalid(m_a_rvalid),
        .a_m_axi_mm2s_rready(m_a_rready),
        .b_mm2s_err(),
        .b_m_axi_mm2s_arid(m_b_arid),
        .b_m_axi_mm2s_araddr(m_b_araddr),
        .b_m_axi_mm2s_arlen(m_b_arlen),
        .b_m_axi_mm2s_arsize(m_b_arsize),
        .b_m_axi_mm2s_arburst(m_b_arburst),
        .b_m_axi_mm2s_arprot(m_b_arprot),
        .b_m_axi_mm2s_arcache(m_b_arcache),
        .b_m_axi_mm2s_aruser(m_b_aruser),
        .b_m_axi_mm2s_arvalid(m_b_arvalid),
        .b_m_axi_mm2s_arready(m_b_arready),
        .b_m_axi_mm2s_rdata(m_b_rdata),
        .b_m_axi_mm2s_rresp(m_b_rresp),
        .b_m_axi_mm2s_rlast(m_b_rlast),
        .b_m_axi_mm2s_rvalid(m_b_rvalid),
        .b_m_axi_mm2s_rready(m_b_rready),
        .c_s2mm_err(),
        .c_m_axi_s2mm_awid(m_c_awid),
        .c_m_axi_s2mm_awaddr(m_c_awaddr),
        .c_m_axi_s2mm_awlen(m_c_awlen),
        .c_m_axi_s2mm_awsize(m_c_awsize),
        .c_m_axi_s2mm_awburst(m_c_awburst),
        .c_m_axi_s2mm_awprot(m_c_awprot),
        .c_m_axi_s2mm_awcache(m_c_awcache),
        .c_m_axi_s2mm_awuser(m_c_awuser),
        .c_m_axi_s2mm_awvalid(m_c_awvalid),
        .c_m_axi_s2mm_awready(m_c_awready),
        .c_m_axi_s2mm_wdata(m_c_wdata),
        .c_m_axi_s2mm_wstrb(m_c_wstrb),
        .c_m_axi_s2mm_wlast(m_c_wlast),
        .c_m_axi_s2mm_wvalid(m_c_wvalid),
        .c_m_axi_s2mm_wready(m_c_wready),
        .c_m_axi_s2mm_bresp(m_c_bresp),
        .c_m_axi_s2mm_bvalid(m_c_bvalid),
        .c_m_axi_s2mm_bready(m_c_bready),
        .kv_mm2s_err(),
        .kv_m_axi_mm2s_arid(m_kv_arid),
        .kv_m_axi_mm2s_araddr(m_kv_araddr),
        .kv_m_axi_mm2s_arlen(m_kv_arlen),
        .kv_m_axi_mm2s_arsize(m_kv_arsize),
        .kv_m_axi_mm2s_arburst(m_kv_arburst),
        .kv_m_axi_mm2s_arprot(m_kv_arprot),
        .kv_m_axi_mm2s_arcache(m_kv_arcache),
        .kv_m_axi_mm2s_aruser(m_kv_aruser),
        .kv_m_axi_mm2s_arvalid(m_kv_arvalid),
        .kv_m_axi_mm2s_arready(m_kv_arready),
        .kv_m_axi_mm2s_rdata(m_kv_rdata),
        .kv_m_axi_mm2s_rresp(m_kv_rresp),
        .kv_m_axi_mm2s_rlast(m_kv_rlast),
        .kv_m_axi_mm2s_rvalid(m_kv_rvalid),
        .kv_m_axi_mm2s_rready(m_kv_rready),
        .kv_s2mm_err(),
        .kv_m_axi_s2mm_awid(m_kv_awid),
        .kv_m_axi_s2mm_awaddr(m_kv_awaddr),
        .kv_m_axi_s2mm_awlen(m_kv_awlen),
        .kv_m_axi_s2mm_awsize(m_kv_awsize),
        .kv_m_axi_s2mm_awburst(m_kv_awburst),
        .kv_m_axi_s2mm_awprot(m_kv_awprot),
        .kv_m_axi_s2mm_awcache(m_kv_awcache),
        .kv_m_axi_s2mm_awuser(m_kv_awuser),
        .kv_m_axi_s2mm_awvalid(m_kv_awvalid),
        .kv_m_axi_s2mm_awready(m_kv_awready),
        .kv_m_axi_s2mm_wdata(m_kv_wdata),
        .kv_m_axi_s2mm_wstrb(m_kv_wstrb),
        .kv_m_axi_s2mm_wlast(m_kv_wlast),
        .kv_m_axi_s2mm_wvalid(m_kv_wvalid),
        .kv_m_axi_s2mm_wready(m_kv_wready),
        .kv_m_axi_s2mm_bresp(m_kv_bresp),
        .kv_m_axi_s2mm_bvalid(m_kv_bvalid),
        .kv_m_axi_s2mm_bready(m_kv_bready),
        .cmd_valid(cmd_valid),
        .cmd_load(cmd_load),
        .cmd_ready(cmd_ready),
        .cmd_reject(cmd_reject),
        .cmd_lane(cmd_lane),
        .cmd_bank(cmd_bank),
        .cmd_row(cmd_row),
        .cmd_addr(cmd_addr),
        .cmd_bytes(cmd_bytes),
        .dma_busy(dma_busy),
        .dma_done(dma_done),
        .dma_error(dma_error),
        .dma_fault(dma_fault),
        .feed_valid(feed_valid),
        .first(first),
        .last(last),
        .accumulate(accumulate),
        .mode(mode),
        .a_bank(a_bank),
        .b_bank(b_bank),
        .a_row(a_row),
        .b_row(b_row),
        .feed_ready(feed_ready),
        .tile_valid(tile_valid),
        .store_start(store_start),
        .dst_bank(dst_bank),
        .dst_row(dst_row),
        .store_ready(store_ready),
        .store_done(store_done),
        .store_reject(store_reject),
        .copy_valid(copy_valid),
        .copy_src_bank(copy_src_bank),
        .copy_dst_bank(copy_dst_bank),
        .copy_src_row(copy_src_row),
        .copy_dst_row(copy_dst_row),
        .copy_bytes(copy_bytes),
        .copy_ready(copy_ready),
        .copy_done(copy_done),
        .copy_error(copy_error),
        .issue_valid(issue_valid),
        .command(command),
        .sfu_issue_ready(sfu_issue_ready),
        .busy(busy),
        .done(done),
        .format_error(format_error),
        .profile_start(profile_start),
        .profile_stop(profile_stop),
        .profile_active(profile_active),
        .profile_cycles(profile_cycles),
        .profile_te_cycles(profile_te_cycles),
        .profile_dma_cycles(profile_dma_cycles),
        .profile_sfu_cycles(profile_sfu_cycles),
        .profile_vpu_cycles(profile_vpu_cycles),
        .cfg_rms_accurate(cfg_rms_accurate),
        .cfg_lut_accurate(cfg_lut_accurate),
        .cfg_gamma_line(cfg[0 +: 16]),
        .cfg_beta_line(cfg[16 +: 16]),
        .cfg_scale_fp16(cfg[32 +: 16]),
        .cfg_causal(cfg[48 +: 16]),
        .cfg_vec_src1_line(cfg[64 +: 16]),
        .cfg_vec_opcode(cfg[80 +: 16]),
        .cfg_vec_scale_fp16(cfg[96 +: 16]),
        .cfg_vec_m(cfg[112 +: 16]),
        .cfg_vec_k(cfg[128 +: 16]),
        .cfg_vec_imm(cfg[144 +: 16]),
        .cfg_vec_src0_offset(cfg[160 +: 16]),
        .cfg_vec_dst_offset(cfg[176 +: 16]),
        .cfg_vec_transpose(cfg[192 +: 16]),
        .cfg_rope_rows(cfg[208 +: 16]),
        .cfg_rope_dim(cfg[224 +: 16]),
        .cfg_rope_pos(cfg[240 +: 16]),
        .cfg_rope_sin_line(cfg[256 +: 16]),
        .cfg_rope_cos_line(cfg[272 +: 16])
    );

endmodule
