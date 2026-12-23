// Translate the E203 system-memory aperture into one HBM pseudochannel.
module icb_hbm_bridge (
    input  logic clk, rst_n,
    input  logic mem_cmd_valid, mem_cmd_read,
    input  logic [31:0] mem_cmd_addr, mem_cmd_wdata,
    input  logic [3:0] mem_cmd_wmask,
    output logic mem_cmd_ready, mem_rsp_valid, mem_rsp_err,
    input  logic mem_rsp_ready,
    output logic [31:0] mem_rsp_rdata,

    output logic [31:0] m_cpu_awaddr, m_cpu_araddr,
    output logic [2:0] m_cpu_awprot, m_cpu_arprot,
    output logic m_cpu_awvalid, m_cpu_arvalid,
    input  logic m_cpu_awready, m_cpu_arready,
    output wire [7:0] m_cpu_awlen, m_cpu_arlen,
    output wire [2:0] m_cpu_awsize, m_cpu_arsize,
    output wire [1:0] m_cpu_awburst, m_cpu_arburst,
    output wire m_cpu_wlast,
    output logic [255:0] m_cpu_wdata,
    output logic [31:0] m_cpu_wstrb,
    output logic m_cpu_wvalid,
    input  logic m_cpu_wready,
    input  logic [1:0] m_cpu_bresp, m_cpu_rresp,
    input  logic [255:0] m_cpu_rdata,
    input  logic m_cpu_rlast,
    input  logic m_cpu_bvalid, m_cpu_rvalid,
    output logic m_cpu_bready, m_cpu_rready
);
    typedef enum logic [1:0] {IDLE, READ, WRITE, RESPONSE} state_t;
    state_t state;
    logic [31:0] address;
    logic address_sent, data_sent;
    localparam logic [31:0] JOB_BASE = 32'h40100000;
    localparam logic [31:0] JOB_LIMIT = JOB_BASE + (16 << 20);
    localparam logic [31:0] RECORD_BASE = JOB_BASE + 1096;
    logic worker_owns_job, cache_valid, fill_line, write_state;
    logic [26:0] cache_tag;
    logic [255:0] cache_data;
    logic [2:0] word_lane;
    logic next_owner;
    wire descriptor = worker_owns_job && mem_cmd_read &&
                      mem_cmd_addr >= RECORD_BASE && mem_cmd_addr < JOB_LIMIT;
    assign m_cpu_awlen = 0;
    assign m_cpu_arlen = 0;
    assign m_cpu_awsize = 3'd2;
    assign m_cpu_arsize = fill_line ? 3'd5 : 3'd2;
    assign m_cpu_awburst = 2'b01;
    assign m_cpu_arburst = 2'b01;
    assign m_cpu_wlast = 1'b1;

    assign mem_cmd_ready = rst_n && state == IDLE;
    assign mem_rsp_valid = state == RESPONSE;
    assign m_cpu_araddr = fill_line ? {address[31:5],5'b0} : address;
    assign m_cpu_awaddr = address;
    assign m_cpu_awprot = 3'b0;
    assign m_cpu_arprot = 3'b0;
    assign m_cpu_arvalid = state == READ && !address_sent;
    assign m_cpu_awvalid = state == WRITE && !address_sent;
    assign m_cpu_wvalid = state == WRITE && !data_sent;
    assign m_cpu_rready = state == READ && address_sent;
    assign m_cpu_bready = state == WRITE && address_sent && data_sent;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE;
            worker_owns_job <= 1'b0;
            cache_valid <= 1'b0;
            fill_line <= 1'b0;
            write_state <= 1'b0;
            next_owner <= 1'b0;
            word_lane <= '0;
            address <= 32'b0;
            m_cpu_wdata <= 32'b0;
            m_cpu_wstrb <= 4'b0;
            mem_rsp_rdata <= 32'b0;
            mem_rsp_err <= 1'b0;
            address_sent <= 1'b0;
            data_sent <= 1'b0;
        end else begin
            case (state)
                IDLE: if (mem_cmd_valid) begin
                    address <= {4'h5, mem_cmd_addr[27:2], 2'b00};
                    word_lane <= mem_cmd_addr[4:2];
                    m_cpu_wdata <= {8{mem_cmd_wdata}};
                    m_cpu_wstrb <= {28'b0,mem_cmd_wmask} << {mem_cmd_addr[4:2],2'b00};
                    fill_line <= descriptor;
                    write_state <= !mem_cmd_read && mem_cmd_addr == JOB_BASE + 12;
                    next_owner <= mem_cmd_wmask == 4'hf && mem_cmd_wdata == 2;
                    if (!mem_cmd_read)
                        cache_valid <= 1'b0;
                    address_sent <= 1'b0;
                    data_sent <= 1'b0;
                    mem_rsp_rdata <= 32'b0;
                    mem_rsp_err <= mem_cmd_addr[31:28] != 4'h4;
                    if (mem_cmd_addr[31:28] != 4'h4)
                        state <= RESPONSE;
                    else if (descriptor && cache_valid && cache_tag == mem_cmd_addr[31:5]) begin
                        mem_rsp_rdata <= cache_data[32*mem_cmd_addr[4:2]+:32];
                        state <= RESPONSE;
                    end
                    else
                        state <= mem_cmd_read ? READ : WRITE;
                end
                READ: begin
                    if (m_cpu_arvalid && m_cpu_arready)
                        address_sent <= 1'b1;
                    if (m_cpu_rvalid && m_cpu_rready) begin
                        mem_rsp_err <= m_cpu_rresp[1] || !m_cpu_rlast;
                        mem_rsp_rdata <= m_cpu_rdata[32*word_lane+:32];
                        if (fill_line && !m_cpu_rresp[1] && m_cpu_rlast) begin
                            cache_valid <= 1'b1;
                            cache_tag <= {4'h4,address[27:5]};
                            cache_data <= m_cpu_rdata;
                        end
                        state <= RESPONSE;
                    end
                end
                WRITE: begin
                    if (m_cpu_awvalid && m_cpu_awready)
                        address_sent <= 1'b1;
                    if (m_cpu_wvalid && m_cpu_wready)
                        data_sent <= 1'b1;
                    if (m_cpu_bvalid && m_cpu_bready) begin
                        mem_rsp_err <= m_cpu_bresp[1];
                        if (write_state && !m_cpu_bresp[1])
                            worker_owns_job <= next_owner;
                        state <= RESPONSE;
                    end
                end
                RESPONSE: if (mem_rsp_ready) state <= IDLE;
                default: state <= IDLE;
            endcase
        end
    end
endmodule
