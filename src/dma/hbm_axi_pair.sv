`timescale 1ns/1ps

// Split each 64-byte DataMover beat across two 32-byte HBM AXI ports.
// The upstream DataMover issues aligned, incrementing, in-order bursts.
module hbm_axi_pair #(
    parameter bit READ_ENABLE = 1,
    parameter bit WRITE_ENABLE = 1
) (
    input  logic clk, rst_n,
    input  logic [63:0] s_araddr, s_awaddr,
    input  logic [7:0] s_arlen, s_awlen,
    input  logic [3:0] s_arid, s_awid, s_arcache, s_awcache, s_aruser, s_awuser,
    input  logic [2:0] s_arsize, s_awsize, s_arprot, s_awprot,
    input  logic [1:0] s_arburst, s_awburst,
    input  logic s_arvalid, s_awvalid,
    output logic s_arready, s_awready,
    output logic [511:0] s_rdata,
    output logic [1:0] s_rresp, s_bresp,
    output logic s_rlast, s_rvalid, s_bvalid,
    input  logic s_rready, s_bready,
    input  logic [511:0] s_wdata,
    input  logic [63:0] s_wstrb,
    input  logic s_wlast, s_wvalid,
    output logic s_wready,

    output logic [1:0][31:0] m_araddr, m_awaddr,
    output logic [1:0][7:0] m_arlen, m_awlen,
    output logic [1:0][3:0] m_arid, m_awid, m_arcache, m_awcache, m_aruser, m_awuser,
    output logic [1:0][2:0] m_arsize, m_awsize, m_arprot, m_awprot,
    output logic [1:0][1:0] m_arburst, m_awburst,
    output logic [1:0] m_arvalid, m_awvalid,
    input  logic [1:0] m_arready, m_awready,
    input  logic [1:0][255:0] m_rdata,
    input  logic [1:0][1:0] m_rresp, m_bresp,
    input  logic [1:0] m_rlast, m_rvalid, m_bvalid,
    output logic [1:0] m_rready, m_bready,
    output logic [1:0][255:0] m_wdata,
    output logic [1:0][31:0] m_wstrb,
    output logic [1:0] m_wlast, m_wvalid,
    input  logic [1:0] m_wready
);
    // Preserve the original low 2 GiB. Bit 31 selects the four PC pairs
    // previously left out of the DMA map. Input AXI IDs do not select PCs.
`ifdef HBM_STACK0_4G
    localparam integer ADDRESS_BITS=32;
`else
    localparam integer ADDRESS_BITS=31;
`endif
    function automatic logic [31:0] half_address(input logic [ADDRESS_BITS-1:0] address, input logic high);
`ifdef HBM_STACK0_4G
        return {address[30],address[31],address[29],high,address[28:1]};
`else
`ifdef PC_STRIPE64K
        // Permute only the PC pair. Preserve the 32-byte half-row offset.
        // Both 64 KiB and 256 KiB weight tiles then change the target pair.
        // The host loader must use the matching layout for every paired DMA.
        return {address[30]^address[18]^address[17], 1'b0,
                address[29]^address[16], high, address[28:1]};
`else
        return {address[30], 1'b0, address[29], high, address[28:1]};
`endif
`endif
    endfunction

    function automatic logic [1:0] merge_response(input logic [1:0] low, high);
        if (low == 2'b11 || high == 2'b11)
            return 2'b11;
        if (low[1] || high[1])
            return 2'b10;
        return 2'b00;
    endfunction

    if (READ_ENABLE) begin : read_pair
        logic [ADDRESS_BITS-1:0] addr;
        logic [7:0] len;
        logic [3:0] id, cache, user_bits;
        logic [2:0] prot;
        logic [1:0] burst;
        logic [1:0] last;
        logic [1:0][1:0] resp;
`ifdef SHARED_PAIR
        // The DataMover IP is configured for aligned, ordered 16-beat bursts.
        // Reserve a complete burst on both halves before accepting AR.
        logic [2:0] outstanding;
        wire ar_space;
        wire credit = outstanding < 4;
        assign s_arready = ar_space && credit;
        always_ff @(posedge clk) begin
            if (!rst_n) outstanding <= 0;
            else case ({s_arvalid && s_arready, s_rvalid && s_rready && s_rlast})
                2'b10: outstanding <= outstanding + 1'b1;
                2'b01: outstanding <= outstanding - 1'b1;
                default: outstanding <= outstanding;
            endcase
        end
        axi_pair_fork #(.WIDTH(ADDRESS_BITS+25)) ar (
            .clk, .rst_n,
            .in_valid(s_arvalid && credit), .in_ready(ar_space),
`else
        axi_pair_fork #(.WIDTH(ADDRESS_BITS+25)) ar (
            .clk, .rst_n,
            .in_valid(s_arvalid), .in_ready(s_arready),
`endif
            .in_data({s_araddr[ADDRESS_BITS-1:0], s_arlen, s_arid, s_arcache, s_aruser, s_arprot, s_arburst}),
            .out_valid(m_arvalid), .out_ready(m_arready),
            .out_data({addr, len, id, cache, user_bits, prot, burst})
        );
        for (genvar half = 0; half < 2; half++) begin : port_map
            assign m_araddr[half] = half_address(addr, half != 0);
            assign m_arlen[half] = len;
            assign m_arid[half] = id;
            assign m_arcache[half] = cache;
            assign m_aruser[half] = user_bits;
            assign m_arprot[half] = prot;
            assign m_arburst[half] = burst;
            assign m_arsize[half] = 3'd5;
        end
`ifdef SHARED_PAIR
        wire [1:0] heads;
        assign s_rvalid = &heads;
        for (genvar h=0; h<2; h++) begin : buffered_read
            half_fifo #(.WIDTH(259),.DEPTH(64)) r (
                .clk,.rst_n,.in_valid(m_rvalid[h]),.in_ready(m_rready[h]),
                .in_data({m_rlast[h],m_rresp[h],m_rdata[h]}),
                .out_valid(heads[h]),.out_ready(s_rvalid && s_rready),
                .out_data({last[h],resp[h],s_rdata[h*256+:256]})
            );
        end
`else
        axi_pair_join #(.WIDTH(259)) r (
            .clk, .rst_n, .in_valid(m_rvalid), .in_ready(m_rready),
            .in_data({m_rlast[1], m_rresp[1], m_rdata[1], m_rlast[0], m_rresp[0], m_rdata[0]}),
            .out_valid(s_rvalid), .out_ready(s_rready),
            .out_data({last[1], resp[1], s_rdata[511:256], last[0], resp[0], s_rdata[255:0]})
        );
`endif
        assign s_rlast = last[0];
        assign s_rresp = (last[0] != last[1]) ? 2'b10 : merge_response(resp[0], resp[1]);
`ifndef SYNTHESIS
        always @(posedge clk) if (rst_n && s_arvalid && s_arready) begin
            assert (s_araddr[63:ADDRESS_BITS] == 0 && s_araddr[5:0] == 0 &&
                    s_arsize == 6 && s_arburst == 1)
                else $fatal(1, "Invalid paired read burst address=%h size=%d", s_araddr, s_arsize);
        end
`endif
    end else begin : no_read
        assign {s_arready, s_rdata, s_rlast, s_rresp, s_rvalid, m_rready} = '0;
        assign {m_araddr, m_arlen, m_arid, m_arcache, m_aruser, m_arprot,
                m_arburst, m_arsize, m_arvalid} = '0;
    end

    if (WRITE_ENABLE) begin : write_pair
        logic [ADDRESS_BITS-1:0] addr;
        logic [7:0] len;
        logic [3:0] id, cache, user_bits;
        logic [2:0] prot;
        logic [1:0] burst;
        logic last;
        logic [1:0][1:0] resp;
        axi_pair_fork #(.WIDTH(ADDRESS_BITS+25)) aw (
            .clk, .rst_n,
            .in_valid(s_awvalid), .in_ready(s_awready),
            .in_data({s_awaddr[ADDRESS_BITS-1:0], s_awlen, s_awid, s_awcache, s_awuser, s_awprot, s_awburst}),
            .out_valid(m_awvalid), .out_ready(m_awready),
            .out_data({addr, len, id, cache, user_bits, prot, burst})
        );
        for (genvar half = 0; half < 2; half++) begin : port_map
            assign m_awaddr[half] = half_address(addr, half != 0);
            assign m_awlen[half] = len;
            assign m_awid[half] = id;
            assign m_awcache[half] = cache;
            assign m_awuser[half] = user_bits;
            assign m_awprot[half] = prot;
            assign m_awburst[half] = burst;
            assign m_awsize[half] = 3'd5;
        end
`ifdef SHARED_PAIR
        wire [1:0] space;
        assign s_wready = &space;
        // AW has already committed both halves. Even an all-zero strobe
        // must consume its W beat and receive B on that port.
        for (genvar h=0; h<2; h++) begin : buffered_write
            half_fifo #(.WIDTH(289),.DEPTH(16)) w (
                .clk,.rst_n,.in_valid(s_wvalid && s_wready),.in_ready(space[h]),
                .in_data({s_wlast,s_wstrb[h*32+:32],s_wdata[h*256+:256]}),
                .out_valid(m_wvalid[h]),.out_ready(m_wready[h]),
                .out_data({m_wlast[h],m_wstrb[h],m_wdata[h]})
            );
        end
`else
        axi_pair_fork #(.WIDTH(577)) w (
            .clk, .rst_n, .in_valid(s_wvalid), .in_ready(s_wready),
            .in_data({s_wlast, s_wstrb, s_wdata}),
            .out_valid(m_wvalid), .out_ready(m_wready), .out_data({last, m_wstrb, m_wdata})
        );
        assign m_wlast = {2{last}};
`endif
        axi_pair_join #(.WIDTH(2)) b (
            .clk, .rst_n, .in_valid(m_bvalid), .in_ready(m_bready), .in_data(m_bresp),
            .out_valid(s_bvalid), .out_ready(s_bready), .out_data(resp)
        );
        assign s_bresp = merge_response(resp[0], resp[1]);
`ifndef SYNTHESIS
        always @(posedge clk) if (rst_n && s_awvalid && s_awready) begin
            assert (s_awaddr[63:ADDRESS_BITS] == 0 && s_awaddr[5:0] == 0 &&
                    s_awsize == 6 && s_awburst == 1)
                else $fatal(1, "Invalid paired write burst address=%h size=%d", s_awaddr, s_awsize);
        end
`endif
    end else begin : no_write
        assign {s_awready, s_wready, s_bresp, s_bvalid, m_bready} = '0;
        assign {m_awaddr, m_awlen, m_awid, m_awcache, m_awuser, m_awprot, m_awburst,
                m_awsize, m_awvalid, m_wdata, m_wstrb, m_wlast, m_wvalid} = '0;
    end
endmodule

// Each sink accepts the same queued beat independently. One sink may finish
// early while the other retains ownership of that beat under backpressure.
module axi_pair_fork #(parameter int WIDTH = 1) (
    input logic clk, rst_n,
    input logic in_valid,
    output logic in_ready,
    input logic [WIDTH-1:0] in_data,
    output logic [1:0] out_valid,
    input logic [1:0] out_ready,
    output logic [WIDTH-1:0] out_data
);
    wire [1:0] remaining = out_valid & ~out_ready;
    assign in_ready = !(|remaining);

    always_ff @(posedge clk) begin
        if (!rst_n)
            out_valid <= '0;
        else if (in_valid && in_ready) begin
            out_data <= in_data;
            out_valid <= '1;
        end else
            out_valid <= remaining;
    end
endmodule

// An independent two-entry queue on each input absorbs skew without making
// either input ready depend on the other input or on downstream ready.
module axi_pair_join #(parameter int WIDTH = 1) (
    input logic clk, rst_n,
    input logic [1:0] in_valid,
    output logic [1:0] in_ready,
    input logic [1:0][WIDTH-1:0] in_data,
    output logic out_valid,
    input logic out_ready,
    output logic [1:0][WIDTH-1:0] out_data
);
    logic [1:0] has_head;
    wire pop = out_valid && out_ready;
    assign out_valid = &has_head;

    for (genvar half = 0; half < 2; half++) begin : fifo
        logic tail_valid;
        logic [WIDTH-1:0] tail_data;
        wire push = in_valid[half] && in_ready[half];
        assign in_ready[half] = !tail_valid;

        always_ff @(posedge clk) begin
            if (!rst_n) begin
                has_head[half] <= 1'b0;
                tail_valid <= 1'b0;
            end else if (pop) begin
                has_head[half] <= tail_valid || push;
                tail_valid <= 1'b0;
                if (tail_valid)
                    out_data[half] <= tail_data;
                else if (push)
                    out_data[half] <= in_data[half];
            end else if (push) begin
                has_head[half] <= 1'b1;
                tail_valid <= has_head[half];
                if (has_head[half])
                    tail_data <= in_data[half];
                else
                    out_data[half] <= in_data[half];
            end
        end
    end
endmodule

// Synchronous simple dual-port RAM with one registered output. Occupancy
// includes the output stage, so the two addresses never collide when full.
module half_fifo #(parameter int WIDTH=259, DEPTH=128,
                        localparam int AW=$clog2(DEPTH)) (
    input wire clk,rst_n,in_valid,out_ready,
    output wire in_ready,
    input wire [WIDTH-1:0] in_data,
    output logic out_valid,
    output logic [WIDTH-1:0] out_data
);
    logic [WIDTH-1:0] ram[0:DEPTH-1];
    logic [AW-1:0] wr, rd;
    logic [AW:0] used;
    wire push = in_valid && in_ready;
    wire pop = out_valid && out_ready;
    wire refill = !out_valid || out_ready;
    wire fetch = refill && (rd != wr);
    // Empty memory: move the new word straight into the output register.
    // A stalled output remains unchanged. Full-rate traffic bypasses RAM.
    wire direct = refill && rd == wr && push;
    assign in_ready = rst_n && used < DEPTH;
    always_ff @(posedge clk) begin
        if (push && !direct) ram[wr] <= in_data;
        if (fetch) out_data <= ram[rd];
        else if (direct) out_data <= in_data;
    end
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wr <= 0;
            rd <= 0;
            used <= 0;
            out_valid <= 0;
        end else begin
            if (push && !direct) wr <= wr + 1'b1;
            if (fetch) rd <= rd + 1'b1;
            if (refill) out_valid <= fetch || direct;
            case ({push,pop})
                2'b10: used <= used + 1'b1;
                2'b01: used <= used - 1'b1;
                default: used <= used;
            endcase
        end
    end
    initial if (DEPTH < 2 || DEPTH != (1<<AW)) $fatal(1,"Invalid FIFO depth");
endmodule
