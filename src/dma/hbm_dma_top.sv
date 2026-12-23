`ifdef DMA_512
`define DMA_BITS 512
`define DMA_READER_IP dma_reader_512
`define DMA_WRITER_IP dma_writer_512
`define DMA_KV_IP dma_kv_512
`define DMA_PAYLOAD_CDC dma_payload_cdc_512
`else
`define DMA_BITS 256
`define DMA_READER_IP dma_reader_256
`define DMA_WRITER_IP dma_writer_256
`define DMA_KV_IP dma_kv_256
`define DMA_PAYLOAD_CDC dma_payload_cdc
`endif
module hbm_dma_top #(
    parameter int ROW_BITS = 10,
    localparam int DATA_BITS = `DMA_BITS,
    parameter int COMPUTE_CLIENTS = 4,
    localparam int ROW_BYTES = DATA_BITS/8,
    localparam int OFFSET_BITS = $clog2(ROW_BYTES),
    localparam int CO_BITS = $clog2(COMPUTE_CLIENTS+1),
    localparam int CLIENTS = COMPUTE_CLIENTS+4,
    localparam int OWNER_BITS = $clog2(CLIENTS+1)
)(
    output wire legacy_re,legacy_we,
    output wire [11:0] legacy_ra,legacy_wa,
    output wire [511:0] legacy_data,
    output wire [63:0] legacy_mask,
    input wire [511:0] legacy_q,
    input  logic clk, rst_n,
    input  logic cmd_valid, cmd_load,
    output logic cmd_ready, cmd_reject,
    input  logic [1:0] cmd_lane, cmd_bank,
    input  logic [ROW_BITS-1:0] cmd_row,
    input  logic [63:0] cmd_addr,
    input  logic [22:0] cmd_bytes,
    output logic [3:0] dma_busy, dma_done, dma_error, dma_fault,

    input  logic [3:0][CO_BITS-1:0] compute_rd_owner, compute_wr_owner,
    input  logic [COMPUTE_CLIENTS-1:0] compute_rd_valid, compute_wr_valid,
    input  logic [COMPUTE_CLIENTS-1:0][1:0] compute_rd_bank, compute_wr_bank,
    input  logic [COMPUTE_CLIENTS-1:0][ROW_BITS-1:0] compute_rd_row, compute_wr_row,
    input  logic [COMPUTE_CLIENTS-1:0][DATA_BITS-1:0] compute_wr_data,
    input  logic [COMPUTE_CLIENTS-1:0][ROW_BYTES-1:0] compute_wr_mask,
    output logic [COMPUTE_CLIENTS-1:0] compute_rd_ready, compute_wr_ready, compute_rsp_valid,
    output logic [COMPUTE_CLIENTS-1:0][DATA_BITS-1:0] compute_rsp_data,

    input  logic copy_valid,
    output logic copy_ready, copy_done, copy_error,
    input  logic [1:0] copy_src_bank, copy_dst_bank,
    input  logic [ROW_BITS-1:0] copy_src_row, copy_dst_row,
    input  logic [ROW_BITS+OFFSET_BITS:0] copy_bytes,

    input logic hbm_clk, hbm_rst_n,
    output wire a_mm2s_err,
    output wire [3 : 0] a_m_axi_mm2s_arid,
    output wire [63 : 0] a_m_axi_mm2s_araddr,
    output wire [7 : 0] a_m_axi_mm2s_arlen,
    output wire [2 : 0] a_m_axi_mm2s_arsize,
    output wire [1 : 0] a_m_axi_mm2s_arburst,
    output wire [2 : 0] a_m_axi_mm2s_arprot,
    output wire [3 : 0] a_m_axi_mm2s_arcache,
    output wire [3 : 0] a_m_axi_mm2s_aruser,
    output wire  a_m_axi_mm2s_arvalid,
    input wire  a_m_axi_mm2s_arready,
    input wire [DATA_BITS-1:0] a_m_axi_mm2s_rdata,
    input wire [1 : 0] a_m_axi_mm2s_rresp,
    input wire  a_m_axi_mm2s_rlast,
    input wire  a_m_axi_mm2s_rvalid,
    output wire  a_m_axi_mm2s_rready,
    output wire b_mm2s_err,
    output wire [3 : 0] b_m_axi_mm2s_arid,
    output wire [63 : 0] b_m_axi_mm2s_araddr,
    output wire [7 : 0] b_m_axi_mm2s_arlen,
    output wire [2 : 0] b_m_axi_mm2s_arsize,
    output wire [1 : 0] b_m_axi_mm2s_arburst,
    output wire [2 : 0] b_m_axi_mm2s_arprot,
    output wire [3 : 0] b_m_axi_mm2s_arcache,
    output wire [3 : 0] b_m_axi_mm2s_aruser,
    output wire  b_m_axi_mm2s_arvalid,
    input wire  b_m_axi_mm2s_arready,
    input wire [DATA_BITS-1:0] b_m_axi_mm2s_rdata,
    input wire [1 : 0] b_m_axi_mm2s_rresp,
    input wire  b_m_axi_mm2s_rlast,
    input wire  b_m_axi_mm2s_rvalid,
    output wire  b_m_axi_mm2s_rready,
    output wire c_s2mm_err,
    output wire [3 : 0] c_m_axi_s2mm_awid,
    output wire [63 : 0] c_m_axi_s2mm_awaddr,
    output wire [7 : 0] c_m_axi_s2mm_awlen,
    output wire [2 : 0] c_m_axi_s2mm_awsize,
    output wire [1 : 0] c_m_axi_s2mm_awburst,
    output wire [2 : 0] c_m_axi_s2mm_awprot,
    output wire [3 : 0] c_m_axi_s2mm_awcache,
    output wire [3 : 0] c_m_axi_s2mm_awuser,
    output wire  c_m_axi_s2mm_awvalid,
    input wire  c_m_axi_s2mm_awready,
    output wire [DATA_BITS-1:0] c_m_axi_s2mm_wdata,
    output wire [ROW_BYTES-1:0] c_m_axi_s2mm_wstrb,
    output wire  c_m_axi_s2mm_wlast,
    output wire  c_m_axi_s2mm_wvalid,
    input wire  c_m_axi_s2mm_wready,
    input wire [1 : 0] c_m_axi_s2mm_bresp,
    input wire  c_m_axi_s2mm_bvalid,
    output wire  c_m_axi_s2mm_bready,
    output wire kv_mm2s_err,
    output wire [3 : 0] kv_m_axi_mm2s_arid,
    output wire [63 : 0] kv_m_axi_mm2s_araddr,
    output wire [7 : 0] kv_m_axi_mm2s_arlen,
    output wire [2 : 0] kv_m_axi_mm2s_arsize,
    output wire [1 : 0] kv_m_axi_mm2s_arburst,
    output wire [2 : 0] kv_m_axi_mm2s_arprot,
    output wire [3 : 0] kv_m_axi_mm2s_arcache,
    output wire [3 : 0] kv_m_axi_mm2s_aruser,
    output wire  kv_m_axi_mm2s_arvalid,
    input wire  kv_m_axi_mm2s_arready,
    input wire [DATA_BITS-1:0] kv_m_axi_mm2s_rdata,
    input wire [1 : 0] kv_m_axi_mm2s_rresp,
    input wire  kv_m_axi_mm2s_rlast,
    input wire  kv_m_axi_mm2s_rvalid,
    output wire  kv_m_axi_mm2s_rready,
    output wire kv_s2mm_err,
    output wire [3 : 0] kv_m_axi_s2mm_awid,
    output wire [63 : 0] kv_m_axi_s2mm_awaddr,
    output wire [7 : 0] kv_m_axi_s2mm_awlen,
    output wire [2 : 0] kv_m_axi_s2mm_awsize,
    output wire [1 : 0] kv_m_axi_s2mm_awburst,
    output wire [2 : 0] kv_m_axi_s2mm_awprot,
    output wire [3 : 0] kv_m_axi_s2mm_awcache,
    output wire [3 : 0] kv_m_axi_s2mm_awuser,
    output wire  kv_m_axi_s2mm_awvalid,
    input wire  kv_m_axi_s2mm_awready,
    output wire [DATA_BITS-1:0] kv_m_axi_s2mm_wdata,
    output wire [ROW_BYTES-1:0] kv_m_axi_s2mm_wstrb,
    output wire  kv_m_axi_s2mm_wlast,
    output wire  kv_m_axi_s2mm_wvalid,
    input wire  kv_m_axi_s2mm_wready,
    input wire [1 : 0] kv_m_axi_s2mm_bresp,
    input wire  kv_m_axi_s2mm_bvalid,
    output wire  kv_m_axi_s2mm_bready
);
    wire [3:0] mm2s_cmd_valid, s2mm_cmd_valid;
    wire [3:0] mm2s_cmd_ready, s2mm_cmd_ready;
    wire [3:0][103:0] mover_cmd;
    wire [3:0] mm2s_sts_valid, s2mm_sts_valid;
    wire [3:0][7:0] mm2s_sts, s2mm_sts;
    wire [3:0] mm2s_sts_ready, s2mm_sts_ready;
    wire [3:0] mm2s_valid;
    wire [3:0] mm2s_ready;
    wire [3:0][DATA_BITS-1:0] mm2s_data;
    wire [3:0][ROW_BYTES-1:0] mm2s_keep;
    wire [3:0] mm2s_last;
    wire [3:0] s2mm_valid;
    wire [3:0] s2mm_ready;
    wire [3:0][DATA_BITS-1:0] s2mm_data;
    wire [3:0][ROW_BYTES-1:0] s2mm_keep;
    wire [3:0] s2mm_last;
    assign s2mm_cmd_ready[0] = '0;
    assign s2mm_sts_valid[0] = '0;
    assign s2mm_sts[0] = '0;
    assign s2mm_ready[0] = '0;
    assign s2mm_cmd_ready[1] = '0;
    assign s2mm_sts_valid[1] = '0;
    assign s2mm_sts[1] = '0;
    assign s2mm_ready[1] = '0;
    assign mm2s_cmd_ready[2] = '0;
    assign mm2s_sts_valid[2] = '0;
    assign mm2s_sts[2] = '0;
    assign mm2s_valid[2] = '0;
    assign mm2s_data[2] = '0;
    assign mm2s_keep[2] = '0;
    assign mm2s_last[2] = '0;
    dma_sram_subsys #(.ROW_BITS(ROW_BITS), .DATA_BITS(DATA_BITS), .COMPUTE_CLIENTS(COMPUTE_CLIENTS)) subsystem (.*);
    wire a_mm2s_cmd_valid;
    wire a_mm2s_cmd_ready;
    wire [103:0] a_mm2s_cmd_data;
    wire a_mm2s_sts_valid;
    wire a_mm2s_sts_ready;
    wire [7:0] a_mm2s_sts_data;
    wire a_mm2s_payload_valid;
    wire a_mm2s_payload_ready;
    wire [DATA_BITS-1:0] a_mm2s_payload_data;
    wire [ROW_BYTES-1:0] a_mm2s_payload_keep;
    wire a_mm2s_payload_last;
    wire b_mm2s_cmd_valid;
    wire b_mm2s_cmd_ready;
    wire [103:0] b_mm2s_cmd_data;
    wire b_mm2s_sts_valid;
    wire b_mm2s_sts_ready;
    wire [7:0] b_mm2s_sts_data;
    wire b_mm2s_payload_valid;
    wire b_mm2s_payload_ready;
    wire [DATA_BITS-1:0] b_mm2s_payload_data;
    wire [ROW_BYTES-1:0] b_mm2s_payload_keep;
    wire b_mm2s_payload_last;
    wire c_s2mm_cmd_valid;
    wire c_s2mm_cmd_ready;
    wire [103:0] c_s2mm_cmd_data;
    wire c_s2mm_sts_valid;
    wire c_s2mm_sts_ready;
    wire [7:0] c_s2mm_sts_data;
    wire c_s2mm_payload_valid;
    wire c_s2mm_payload_ready;
    wire [DATA_BITS-1:0] c_s2mm_payload_data;
    wire [ROW_BYTES-1:0] c_s2mm_payload_keep;
    wire c_s2mm_payload_last;
    wire kv_mm2s_cmd_valid;
    wire kv_mm2s_cmd_ready;
    wire [103:0] kv_mm2s_cmd_data;
    wire kv_mm2s_sts_valid;
    wire kv_mm2s_sts_ready;
    wire [7:0] kv_mm2s_sts_data;
    wire kv_mm2s_payload_valid;
    wire kv_mm2s_payload_ready;
    wire [DATA_BITS-1:0] kv_mm2s_payload_data;
    wire [ROW_BYTES-1:0] kv_mm2s_payload_keep;
    wire kv_mm2s_payload_last;
    wire kv_s2mm_cmd_valid;
    wire kv_s2mm_cmd_ready;
    wire [103:0] kv_s2mm_cmd_data;
    wire kv_s2mm_sts_valid;
    wire kv_s2mm_sts_ready;
    wire [7:0] kv_s2mm_sts_data;
    wire kv_s2mm_payload_valid;
    wire kv_s2mm_payload_ready;
    wire [DATA_BITS-1:0] kv_s2mm_payload_data;
    wire [ROW_BYTES-1:0] kv_s2mm_payload_keep;
    wire kv_s2mm_payload_last;

`ifdef PAIRED_HBM
    assign a_mm2s_cmd_valid = mm2s_cmd_valid[0];
    assign mm2s_cmd_ready[0] = a_mm2s_cmd_ready;
    assign a_mm2s_cmd_data = mover_cmd[0];
    assign mm2s_sts_valid[0] = a_mm2s_sts_valid;
    assign a_mm2s_sts_ready = mm2s_sts_ready[0];
    assign mm2s_sts[0] = a_mm2s_sts_data;
    assign mm2s_valid[0] = a_mm2s_payload_valid;
    assign mm2s_data[0] = a_mm2s_payload_data;
    assign mm2s_keep[0] = a_mm2s_payload_keep;
    assign mm2s_last[0] = a_mm2s_payload_last;
    assign a_mm2s_payload_ready = mm2s_ready[0];
`else
    dma_command_cdc a_mm2s_cmd_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(mm2s_cmd_valid[0]),
        .m_axis_tvalid(a_mm2s_cmd_valid),
        .s_axis_tready(mm2s_cmd_ready[0]),
        .m_axis_tready(a_mm2s_cmd_ready),
        .s_axis_tdata(mover_cmd[0]),
        .m_axis_tdata(a_mm2s_cmd_data)
    );

    dma_status_cdc a_mm2s_sts_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(a_mm2s_sts_valid),
        .m_axis_tvalid(mm2s_sts_valid[0]),
        .s_axis_tready(a_mm2s_sts_ready),
        .m_axis_tready(mm2s_sts_ready[0]),
        .s_axis_tdata(a_mm2s_sts_data),
        .m_axis_tdata(mm2s_sts[0])
    );

    `DMA_PAYLOAD_CDC a_mm2s_payload_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(a_mm2s_payload_valid),
        .m_axis_tvalid(mm2s_valid[0]),
        .s_axis_tready(a_mm2s_payload_ready),
        .m_axis_tready(mm2s_ready[0]),
        .s_axis_tdata(a_mm2s_payload_data),
        .m_axis_tdata(mm2s_data[0]),
        .s_axis_tkeep(a_mm2s_payload_keep),
        .m_axis_tkeep(mm2s_keep[0]),
        .s_axis_tlast(a_mm2s_payload_last),
        .m_axis_tlast(mm2s_last[0])
    );
`endif

    `DMA_READER_IP a_mover (
        .m_axi_mm2s_aclk(hbm_clk),
        .m_axi_mm2s_aresetn(hbm_rst_n),
        .mm2s_err(a_mm2s_err),
        .m_axis_mm2s_cmdsts_aclk(hbm_clk),
        .m_axis_mm2s_cmdsts_aresetn(hbm_rst_n),
        .s_axis_mm2s_cmd_tvalid(a_mm2s_cmd_valid),
        .s_axis_mm2s_cmd_tready(a_mm2s_cmd_ready),
        .s_axis_mm2s_cmd_tdata(a_mm2s_cmd_data),
        .m_axis_mm2s_sts_tvalid(a_mm2s_sts_valid),
        .m_axis_mm2s_sts_tready(a_mm2s_sts_ready),
        .m_axis_mm2s_sts_tdata(a_mm2s_sts_data),
        .m_axis_mm2s_sts_tkeep(),
        .m_axis_mm2s_sts_tlast(),
        .m_axi_mm2s_arid(a_m_axi_mm2s_arid),
        .m_axi_mm2s_araddr(a_m_axi_mm2s_araddr),
        .m_axi_mm2s_arlen(a_m_axi_mm2s_arlen),
        .m_axi_mm2s_arsize(a_m_axi_mm2s_arsize),
        .m_axi_mm2s_arburst(a_m_axi_mm2s_arburst),
        .m_axi_mm2s_arprot(a_m_axi_mm2s_arprot),
        .m_axi_mm2s_arcache(a_m_axi_mm2s_arcache),
        .m_axi_mm2s_aruser(a_m_axi_mm2s_aruser),
        .m_axi_mm2s_arvalid(a_m_axi_mm2s_arvalid),
        .m_axi_mm2s_arready(a_m_axi_mm2s_arready),
        .m_axi_mm2s_rdata(a_m_axi_mm2s_rdata),
        .m_axi_mm2s_rresp(a_m_axi_mm2s_rresp),
        .m_axi_mm2s_rlast(a_m_axi_mm2s_rlast),
        .m_axi_mm2s_rvalid(a_m_axi_mm2s_rvalid),
        .m_axi_mm2s_rready(a_m_axi_mm2s_rready),
        .m_axis_mm2s_tdata(a_mm2s_payload_data),
        .m_axis_mm2s_tkeep(a_mm2s_payload_keep),
        .m_axis_mm2s_tlast(a_mm2s_payload_last),
        .m_axis_mm2s_tvalid(a_mm2s_payload_valid),
        .m_axis_mm2s_tready(a_mm2s_payload_ready)
    );

`ifdef PAIRED_HBM
    assign b_mm2s_cmd_valid = mm2s_cmd_valid[1];
    assign mm2s_cmd_ready[1] = b_mm2s_cmd_ready;
    assign b_mm2s_cmd_data = mover_cmd[1];
    assign mm2s_sts_valid[1] = b_mm2s_sts_valid;
    assign b_mm2s_sts_ready = mm2s_sts_ready[1];
    assign mm2s_sts[1] = b_mm2s_sts_data;
    assign mm2s_valid[1] = b_mm2s_payload_valid;
    assign mm2s_data[1] = b_mm2s_payload_data;
    assign mm2s_keep[1] = b_mm2s_payload_keep;
    assign mm2s_last[1] = b_mm2s_payload_last;
    assign b_mm2s_payload_ready = mm2s_ready[1];
`else
    dma_command_cdc b_mm2s_cmd_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(mm2s_cmd_valid[1]),
        .m_axis_tvalid(b_mm2s_cmd_valid),
        .s_axis_tready(mm2s_cmd_ready[1]),
        .m_axis_tready(b_mm2s_cmd_ready),
        .s_axis_tdata(mover_cmd[1]),
        .m_axis_tdata(b_mm2s_cmd_data)
    );

    dma_status_cdc b_mm2s_sts_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(b_mm2s_sts_valid),
        .m_axis_tvalid(mm2s_sts_valid[1]),
        .s_axis_tready(b_mm2s_sts_ready),
        .m_axis_tready(mm2s_sts_ready[1]),
        .s_axis_tdata(b_mm2s_sts_data),
        .m_axis_tdata(mm2s_sts[1])
    );

    `DMA_PAYLOAD_CDC b_mm2s_payload_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(b_mm2s_payload_valid),
        .m_axis_tvalid(mm2s_valid[1]),
        .s_axis_tready(b_mm2s_payload_ready),
        .m_axis_tready(mm2s_ready[1]),
        .s_axis_tdata(b_mm2s_payload_data),
        .m_axis_tdata(mm2s_data[1]),
        .s_axis_tkeep(b_mm2s_payload_keep),
        .m_axis_tkeep(mm2s_keep[1]),
        .s_axis_tlast(b_mm2s_payload_last),
        .m_axis_tlast(mm2s_last[1])
    );
`endif

    `DMA_READER_IP b_mover (
        .m_axi_mm2s_aclk(hbm_clk),
        .m_axi_mm2s_aresetn(hbm_rst_n),
        .mm2s_err(b_mm2s_err),
        .m_axis_mm2s_cmdsts_aclk(hbm_clk),
        .m_axis_mm2s_cmdsts_aresetn(hbm_rst_n),
        .s_axis_mm2s_cmd_tvalid(b_mm2s_cmd_valid),
        .s_axis_mm2s_cmd_tready(b_mm2s_cmd_ready),
        .s_axis_mm2s_cmd_tdata(b_mm2s_cmd_data),
        .m_axis_mm2s_sts_tvalid(b_mm2s_sts_valid),
        .m_axis_mm2s_sts_tready(b_mm2s_sts_ready),
        .m_axis_mm2s_sts_tdata(b_mm2s_sts_data),
        .m_axis_mm2s_sts_tkeep(),
        .m_axis_mm2s_sts_tlast(),
        .m_axi_mm2s_arid(b_m_axi_mm2s_arid),
        .m_axi_mm2s_araddr(b_m_axi_mm2s_araddr),
        .m_axi_mm2s_arlen(b_m_axi_mm2s_arlen),
        .m_axi_mm2s_arsize(b_m_axi_mm2s_arsize),
        .m_axi_mm2s_arburst(b_m_axi_mm2s_arburst),
        .m_axi_mm2s_arprot(b_m_axi_mm2s_arprot),
        .m_axi_mm2s_arcache(b_m_axi_mm2s_arcache),
        .m_axi_mm2s_aruser(b_m_axi_mm2s_aruser),
        .m_axi_mm2s_arvalid(b_m_axi_mm2s_arvalid),
        .m_axi_mm2s_arready(b_m_axi_mm2s_arready),
        .m_axi_mm2s_rdata(b_m_axi_mm2s_rdata),
        .m_axi_mm2s_rresp(b_m_axi_mm2s_rresp),
        .m_axi_mm2s_rlast(b_m_axi_mm2s_rlast),
        .m_axi_mm2s_rvalid(b_m_axi_mm2s_rvalid),
        .m_axi_mm2s_rready(b_m_axi_mm2s_rready),
        .m_axis_mm2s_tdata(b_mm2s_payload_data),
        .m_axis_mm2s_tkeep(b_mm2s_payload_keep),
        .m_axis_mm2s_tlast(b_mm2s_payload_last),
        .m_axis_mm2s_tvalid(b_mm2s_payload_valid),
        .m_axis_mm2s_tready(b_mm2s_payload_ready)
    );

`ifdef PAIRED_HBM
    assign c_s2mm_cmd_valid = s2mm_cmd_valid[2];
    assign s2mm_cmd_ready[2] = c_s2mm_cmd_ready;
    assign c_s2mm_cmd_data = mover_cmd[2];
    assign s2mm_sts_valid[2] = c_s2mm_sts_valid;
    assign c_s2mm_sts_ready = s2mm_sts_ready[2];
    assign s2mm_sts[2] = c_s2mm_sts_data;
    assign c_s2mm_payload_valid = s2mm_valid[2];
    assign c_s2mm_payload_data = s2mm_data[2];
    assign c_s2mm_payload_keep = s2mm_keep[2];
    assign c_s2mm_payload_last = s2mm_last[2];
    assign s2mm_ready[2] = c_s2mm_payload_ready;
`else
    dma_command_cdc c_s2mm_cmd_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(s2mm_cmd_valid[2]),
        .m_axis_tvalid(c_s2mm_cmd_valid),
        .s_axis_tready(s2mm_cmd_ready[2]),
        .m_axis_tready(c_s2mm_cmd_ready),
        .s_axis_tdata(mover_cmd[2]),
        .m_axis_tdata(c_s2mm_cmd_data)
    );

    dma_status_cdc c_s2mm_sts_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(c_s2mm_sts_valid),
        .m_axis_tvalid(s2mm_sts_valid[2]),
        .s_axis_tready(c_s2mm_sts_ready),
        .m_axis_tready(s2mm_sts_ready[2]),
        .s_axis_tdata(c_s2mm_sts_data),
        .m_axis_tdata(s2mm_sts[2])
    );

    `DMA_PAYLOAD_CDC c_s2mm_payload_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(s2mm_valid[2]),
        .m_axis_tvalid(c_s2mm_payload_valid),
        .s_axis_tready(s2mm_ready[2]),
        .m_axis_tready(c_s2mm_payload_ready),
        .s_axis_tdata(s2mm_data[2]),
        .m_axis_tdata(c_s2mm_payload_data),
        .s_axis_tkeep(s2mm_keep[2]),
        .m_axis_tkeep(c_s2mm_payload_keep),
        .s_axis_tlast(s2mm_last[2]),
        .m_axis_tlast(c_s2mm_payload_last)
    );
`endif

    `DMA_WRITER_IP c_mover (
        .m_axi_s2mm_aclk(hbm_clk),
        .m_axi_s2mm_aresetn(hbm_rst_n),
        .s2mm_err(c_s2mm_err),
        .m_axis_s2mm_cmdsts_awclk(hbm_clk),
        .m_axis_s2mm_cmdsts_aresetn(hbm_rst_n),
        .s_axis_s2mm_cmd_tvalid(c_s2mm_cmd_valid),
        .s_axis_s2mm_cmd_tready(c_s2mm_cmd_ready),
        .s_axis_s2mm_cmd_tdata(c_s2mm_cmd_data),
        .m_axis_s2mm_sts_tvalid(c_s2mm_sts_valid),
        .m_axis_s2mm_sts_tready(c_s2mm_sts_ready),
        .m_axis_s2mm_sts_tdata(c_s2mm_sts_data),
        .m_axis_s2mm_sts_tkeep(),
        .m_axis_s2mm_sts_tlast(),
        .m_axi_s2mm_awid(c_m_axi_s2mm_awid),
        .m_axi_s2mm_awaddr(c_m_axi_s2mm_awaddr),
        .m_axi_s2mm_awlen(c_m_axi_s2mm_awlen),
        .m_axi_s2mm_awsize(c_m_axi_s2mm_awsize),
        .m_axi_s2mm_awburst(c_m_axi_s2mm_awburst),
        .m_axi_s2mm_awprot(c_m_axi_s2mm_awprot),
        .m_axi_s2mm_awcache(c_m_axi_s2mm_awcache),
        .m_axi_s2mm_awuser(c_m_axi_s2mm_awuser),
        .m_axi_s2mm_awvalid(c_m_axi_s2mm_awvalid),
        .m_axi_s2mm_awready(c_m_axi_s2mm_awready),
        .m_axi_s2mm_wdata(c_m_axi_s2mm_wdata),
        .m_axi_s2mm_wstrb(c_m_axi_s2mm_wstrb),
        .m_axi_s2mm_wlast(c_m_axi_s2mm_wlast),
        .m_axi_s2mm_wvalid(c_m_axi_s2mm_wvalid),
        .m_axi_s2mm_wready(c_m_axi_s2mm_wready),
        .m_axi_s2mm_bresp(c_m_axi_s2mm_bresp),
        .m_axi_s2mm_bvalid(c_m_axi_s2mm_bvalid),
        .m_axi_s2mm_bready(c_m_axi_s2mm_bready),
        .s_axis_s2mm_tdata(c_s2mm_payload_data),
        .s_axis_s2mm_tkeep(c_s2mm_payload_keep),
        .s_axis_s2mm_tlast(c_s2mm_payload_last),
        .s_axis_s2mm_tvalid(c_s2mm_payload_valid),
        .s_axis_s2mm_tready(c_s2mm_payload_ready)
    );

`ifdef PAIRED_HBM
    assign kv_mm2s_cmd_valid = mm2s_cmd_valid[3];
    assign mm2s_cmd_ready[3] = kv_mm2s_cmd_ready;
    assign kv_mm2s_cmd_data = mover_cmd[3];
    assign mm2s_sts_valid[3] = kv_mm2s_sts_valid;
    assign kv_mm2s_sts_ready = mm2s_sts_ready[3];
    assign mm2s_sts[3] = kv_mm2s_sts_data;
    assign mm2s_valid[3] = kv_mm2s_payload_valid;
    assign mm2s_data[3] = kv_mm2s_payload_data;
    assign mm2s_keep[3] = kv_mm2s_payload_keep;
    assign mm2s_last[3] = kv_mm2s_payload_last;
    assign kv_mm2s_payload_ready = mm2s_ready[3];
`else
    dma_command_cdc kv_mm2s_cmd_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(mm2s_cmd_valid[3]),
        .m_axis_tvalid(kv_mm2s_cmd_valid),
        .s_axis_tready(mm2s_cmd_ready[3]),
        .m_axis_tready(kv_mm2s_cmd_ready),
        .s_axis_tdata(mover_cmd[3]),
        .m_axis_tdata(kv_mm2s_cmd_data)
    );

    dma_status_cdc kv_mm2s_sts_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(kv_mm2s_sts_valid),
        .m_axis_tvalid(mm2s_sts_valid[3]),
        .s_axis_tready(kv_mm2s_sts_ready),
        .m_axis_tready(mm2s_sts_ready[3]),
        .s_axis_tdata(kv_mm2s_sts_data),
        .m_axis_tdata(mm2s_sts[3])
    );

    `DMA_PAYLOAD_CDC kv_mm2s_payload_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(kv_mm2s_payload_valid),
        .m_axis_tvalid(mm2s_valid[3]),
        .s_axis_tready(kv_mm2s_payload_ready),
        .m_axis_tready(mm2s_ready[3]),
        .s_axis_tdata(kv_mm2s_payload_data),
        .m_axis_tdata(mm2s_data[3]),
        .s_axis_tkeep(kv_mm2s_payload_keep),
        .m_axis_tkeep(mm2s_keep[3]),
        .s_axis_tlast(kv_mm2s_payload_last),
        .m_axis_tlast(mm2s_last[3])
    );
`endif

`ifdef PAIRED_HBM
    assign kv_s2mm_cmd_valid = s2mm_cmd_valid[3];
    assign s2mm_cmd_ready[3] = kv_s2mm_cmd_ready;
    assign kv_s2mm_cmd_data = mover_cmd[3];
    assign s2mm_sts_valid[3] = kv_s2mm_sts_valid;
    assign kv_s2mm_sts_ready = s2mm_sts_ready[3];
    assign s2mm_sts[3] = kv_s2mm_sts_data;
    assign kv_s2mm_payload_valid = s2mm_valid[3];
    assign kv_s2mm_payload_data = s2mm_data[3];
    assign kv_s2mm_payload_keep = s2mm_keep[3];
    assign kv_s2mm_payload_last = s2mm_last[3];
    assign s2mm_ready[3] = kv_s2mm_payload_ready;
`else
    dma_command_cdc kv_s2mm_cmd_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(s2mm_cmd_valid[3]),
        .m_axis_tvalid(kv_s2mm_cmd_valid),
        .s_axis_tready(s2mm_cmd_ready[3]),
        .m_axis_tready(kv_s2mm_cmd_ready),
        .s_axis_tdata(mover_cmd[3]),
        .m_axis_tdata(kv_s2mm_cmd_data)
    );

    dma_status_cdc kv_s2mm_sts_fifo (
        .s_axis_aclk(hbm_clk),
        .m_axis_aclk(clk),
        .s_axis_aresetn(hbm_rst_n),
        .s_axis_tvalid(kv_s2mm_sts_valid),
        .m_axis_tvalid(s2mm_sts_valid[3]),
        .s_axis_tready(kv_s2mm_sts_ready),
        .m_axis_tready(s2mm_sts_ready[3]),
        .s_axis_tdata(kv_s2mm_sts_data),
        .m_axis_tdata(s2mm_sts[3])
    );

    `DMA_PAYLOAD_CDC kv_s2mm_payload_fifo (
        .s_axis_aclk(clk),
        .m_axis_aclk(hbm_clk),
        .s_axis_aresetn(rst_n),
        .s_axis_tvalid(s2mm_valid[3]),
        .m_axis_tvalid(kv_s2mm_payload_valid),
        .s_axis_tready(s2mm_ready[3]),
        .m_axis_tready(kv_s2mm_payload_ready),
        .s_axis_tdata(s2mm_data[3]),
        .m_axis_tdata(kv_s2mm_payload_data),
        .s_axis_tkeep(s2mm_keep[3]),
        .m_axis_tkeep(kv_s2mm_payload_keep),
        .s_axis_tlast(s2mm_last[3]),
        .m_axis_tlast(kv_s2mm_payload_last)
    );
`endif

    `DMA_KV_IP kv_mover (
        .m_axi_mm2s_aclk(hbm_clk),
        .m_axi_mm2s_aresetn(hbm_rst_n),
        .mm2s_err(kv_mm2s_err),
        .m_axis_mm2s_cmdsts_aclk(hbm_clk),
        .m_axis_mm2s_cmdsts_aresetn(hbm_rst_n),
        .s_axis_mm2s_cmd_tvalid(kv_mm2s_cmd_valid),
        .s_axis_mm2s_cmd_tready(kv_mm2s_cmd_ready),
        .s_axis_mm2s_cmd_tdata(kv_mm2s_cmd_data),
        .m_axis_mm2s_sts_tvalid(kv_mm2s_sts_valid),
        .m_axis_mm2s_sts_tready(kv_mm2s_sts_ready),
        .m_axis_mm2s_sts_tdata(kv_mm2s_sts_data),
        .m_axis_mm2s_sts_tkeep(),
        .m_axis_mm2s_sts_tlast(),
        .m_axi_mm2s_arid(kv_m_axi_mm2s_arid),
        .m_axi_mm2s_araddr(kv_m_axi_mm2s_araddr),
        .m_axi_mm2s_arlen(kv_m_axi_mm2s_arlen),
        .m_axi_mm2s_arsize(kv_m_axi_mm2s_arsize),
        .m_axi_mm2s_arburst(kv_m_axi_mm2s_arburst),
        .m_axi_mm2s_arprot(kv_m_axi_mm2s_arprot),
        .m_axi_mm2s_arcache(kv_m_axi_mm2s_arcache),
        .m_axi_mm2s_aruser(kv_m_axi_mm2s_aruser),
        .m_axi_mm2s_arvalid(kv_m_axi_mm2s_arvalid),
        .m_axi_mm2s_arready(kv_m_axi_mm2s_arready),
        .m_axi_mm2s_rdata(kv_m_axi_mm2s_rdata),
        .m_axi_mm2s_rresp(kv_m_axi_mm2s_rresp),
        .m_axi_mm2s_rlast(kv_m_axi_mm2s_rlast),
        .m_axi_mm2s_rvalid(kv_m_axi_mm2s_rvalid),
        .m_axi_mm2s_rready(kv_m_axi_mm2s_rready),
        .m_axis_mm2s_tdata(kv_mm2s_payload_data),
        .m_axis_mm2s_tkeep(kv_mm2s_payload_keep),
        .m_axis_mm2s_tlast(kv_mm2s_payload_last),
        .m_axis_mm2s_tvalid(kv_mm2s_payload_valid),
        .m_axis_mm2s_tready(kv_mm2s_payload_ready),
        .m_axi_s2mm_aclk(hbm_clk),
        .m_axi_s2mm_aresetn(hbm_rst_n),
        .s2mm_err(kv_s2mm_err),
        .m_axis_s2mm_cmdsts_awclk(hbm_clk),
        .m_axis_s2mm_cmdsts_aresetn(hbm_rst_n),
        .s_axis_s2mm_cmd_tvalid(kv_s2mm_cmd_valid),
        .s_axis_s2mm_cmd_tready(kv_s2mm_cmd_ready),
        .s_axis_s2mm_cmd_tdata(kv_s2mm_cmd_data),
        .m_axis_s2mm_sts_tvalid(kv_s2mm_sts_valid),
        .m_axis_s2mm_sts_tready(kv_s2mm_sts_ready),
        .m_axis_s2mm_sts_tdata(kv_s2mm_sts_data),
        .m_axis_s2mm_sts_tkeep(),
        .m_axis_s2mm_sts_tlast(),
        .m_axi_s2mm_awid(kv_m_axi_s2mm_awid),
        .m_axi_s2mm_awaddr(kv_m_axi_s2mm_awaddr),
        .m_axi_s2mm_awlen(kv_m_axi_s2mm_awlen),
        .m_axi_s2mm_awsize(kv_m_axi_s2mm_awsize),
        .m_axi_s2mm_awburst(kv_m_axi_s2mm_awburst),
        .m_axi_s2mm_awprot(kv_m_axi_s2mm_awprot),
        .m_axi_s2mm_awcache(kv_m_axi_s2mm_awcache),
        .m_axi_s2mm_awuser(kv_m_axi_s2mm_awuser),
        .m_axi_s2mm_awvalid(kv_m_axi_s2mm_awvalid),
        .m_axi_s2mm_awready(kv_m_axi_s2mm_awready),
        .m_axi_s2mm_wdata(kv_m_axi_s2mm_wdata),
        .m_axi_s2mm_wstrb(kv_m_axi_s2mm_wstrb),
        .m_axi_s2mm_wlast(kv_m_axi_s2mm_wlast),
        .m_axi_s2mm_wvalid(kv_m_axi_s2mm_wvalid),
        .m_axi_s2mm_wready(kv_m_axi_s2mm_wready),
        .m_axi_s2mm_bresp(kv_m_axi_s2mm_bresp),
        .m_axi_s2mm_bvalid(kv_m_axi_s2mm_bvalid),
        .m_axi_s2mm_bready(kv_m_axi_s2mm_bready),
        .s_axis_s2mm_tdata(kv_s2mm_payload_data),
        .s_axis_s2mm_tkeep(kv_s2mm_payload_keep),
        .s_axis_s2mm_tlast(kv_s2mm_payload_last),
        .s_axis_s2mm_tvalid(kv_s2mm_payload_valid),
        .s_axis_s2mm_tready(kv_s2mm_payload_ready)
    );
endmodule
`undef DMA_BITS
`undef DMA_READER_IP
`undef DMA_WRITER_IP
`undef DMA_KV_IP
`undef DMA_PAYLOAD_CDC
