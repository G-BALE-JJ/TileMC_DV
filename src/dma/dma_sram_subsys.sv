// The DMA dispatcher selects one of four independent DataMovers. Each active
// mover owns one SRAM bank for DMA, while the cu_core may use its opposite port.
module dma_sram_subsys #(
    parameter int ROW_BITS = 10,
    parameter int DATA_BITS = 256,
    parameter int COMPUTE_CLIENTS = 6,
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

    output logic [3:0] mm2s_cmd_valid, s2mm_cmd_valid,
    input  logic [3:0] mm2s_cmd_ready, s2mm_cmd_ready,
    output logic [3:0][103:0] mover_cmd,
    input  logic [3:0] mm2s_sts_valid, s2mm_sts_valid,
    input  logic [3:0][7:0] mm2s_sts, s2mm_sts,
    output logic [3:0] mm2s_sts_ready, s2mm_sts_ready,
    input  logic [3:0] mm2s_valid,
    output logic [3:0] mm2s_ready,
    input  logic [3:0][DATA_BITS-1:0] mm2s_data,
    input  logic [3:0][ROW_BYTES-1:0] mm2s_keep,
    input  logic [3:0] mm2s_last,
    output logic [3:0] s2mm_valid,
    input  logic [3:0] s2mm_ready,
    output logic [3:0][DATA_BITS-1:0] s2mm_data,
    output logic [3:0][ROW_BYTES-1:0] s2mm_keep,
    output logic [3:0] s2mm_last
);
    localparam int BANK_ROWS = 2**ROW_BITS;
    logic [3:0][OWNER_BITS-1:0] rd_owner, wr_owner;
    logic [CLIENTS-1:0] rd_valid, wr_valid, rd_ready, wr_ready, rsp_valid;
    logic [CLIENTS-1:0][1:0] rd_bank, wr_bank;
    logic [CLIENTS-1:0][ROW_BITS-1:0] rd_row, wr_row;
    logic [CLIENTS-1:0][DATA_BITS-1:0] wr_data, rsp_data;
    logic [CLIENTS-1:0][ROW_BYTES-1:0] wr_mask;
    logic [3:0][1:0] lane_bank;
    logic [3:0] lane_load, bank_in_use;
    logic fabric_copy_ready, copy_active;
    wire [23:0] full_rows = {1'b0, cmd_bytes} >> OFFSET_BITS;
    wire [23:0] rows_needed = full_rows + (|cmd_bytes[OFFSET_BITS-1:0]);
    wire [64:0] hbm_end = {1'b0,cmd_addr} + {42'd0,cmd_bytes};
`ifdef HBM_STACK0_4G
    wire hbm_out_of_range = hbm_end > 65'h100000000 ||
        (cmd_addr < 64'h84000000 && hbm_end > 65'h080000000);
`elsif PAIRED_HBM
    wire hbm_out_of_range = hbm_end > 65'h080000000;
`else
    wire hbm_out_of_range = hbm_end[64];
`endif
    wire invalid = cmd_bytes == 0 || (|cmd_addr[OFFSET_BITS-1:0]) ||
        hbm_out_of_range || rows_needed > BANK_ROWS-cmd_row ||
        (cmd_lane < 2 && !cmd_load) || (cmd_lane == 2 && cmd_load);
    wire reject = invalid || dma_fault[cmd_lane];

    assign cmd_ready = rst_n && (reject || (!dma_busy[cmd_lane] &&
                       !bank_in_use[cmd_bank] && !copy_active && !copy_valid));
    assign copy_ready = rst_n && !copy_active && !(|dma_busy) && fabric_copy_ready;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            cmd_reject <= 0;
            copy_active <= 0;
        end else begin
            cmd_reject <= cmd_valid && cmd_ready && reject;
            if (copy_valid && copy_ready) copy_active <= 1;
            if (copy_done || copy_error) copy_active <= 0;
        end
    end

    assign rd_valid[COMPUTE_CLIENTS-1:0] = compute_rd_valid;
    assign wr_valid[COMPUTE_CLIENTS-1:0] = compute_wr_valid;
    assign rd_bank[COMPUTE_CLIENTS-1:0] = compute_rd_bank;
    assign wr_bank[COMPUTE_CLIENTS-1:0] = compute_wr_bank;
    assign rd_row[COMPUTE_CLIENTS-1:0] = compute_rd_row;
    assign wr_row[COMPUTE_CLIENTS-1:0] = compute_wr_row;
    assign wr_data[COMPUTE_CLIENTS-1:0] = compute_wr_data;
    assign wr_mask[COMPUTE_CLIENTS-1:0] = compute_wr_mask;
    assign compute_rd_ready = rd_ready[COMPUTE_CLIENTS-1:0];
    assign compute_wr_ready = wr_ready[COMPUTE_CLIENTS-1:0];
    assign compute_rsp_valid = rsp_valid[COMPUTE_CLIENTS-1:0];
    assign compute_rsp_data = rsp_data[COMPUTE_CLIENTS-1:0];

    always_comb begin
        bank_in_use = '0;
        for (int b=0; b<4; b++) begin
            rd_owner[b] = compute_rd_owner[b] < COMPUTE_CLIENTS ? OWNER_BITS'(compute_rd_owner[b]) : '1;
            wr_owner[b] = compute_wr_owner[b] < COMPUTE_CLIENTS ? OWNER_BITS'(compute_wr_owner[b]) : '1;
        end
        for (int i=0; i<4; i++) begin
            if (dma_busy[i]) begin
                bank_in_use[lane_bank[i]] = 1;
                if (lane_load[i]) wr_owner[lane_bank[i]] = OWNER_BITS'(COMPUTE_CLIENTS+i);
                else rd_owner[lane_bank[i]] = OWNER_BITS'(COMPUTE_CLIENTS+i);
            end
        end
    end

    for (genvar i=0; i<4; i++) begin : lanes
        localparam int CLIENT = COMPUTE_CLIENTS+i;
        assign wr_bank[CLIENT] = lane_bank[i];
        assign rd_bank[CLIENT] = lane_bank[i];
        assign rd_row[CLIENT] = wr_row[CLIENT];
        dma_channel #(
            .ROW_BITS(ROW_BITS), .DATA_BITS(DATA_BITS), .CAN_LOAD(i != 2), .CAN_STORE(i >= 2)
        ) lane (
            .clk, .rst_n, .start(cmd_valid && cmd_ready && !reject && cmd_lane == i),
            .start_load(cmd_load), .start_bank(cmd_bank), .start_row(cmd_row),
            .start_addr(cmd_addr), .start_bytes(cmd_bytes), .busy(dma_busy[i]), .fault(dma_fault[i]),
            .done(dma_done[i]), .error(dma_error[i]), .load(lane_load[i]), .bank(lane_bank[i]),
            .mm2s_cmd_valid(mm2s_cmd_valid[i]), .mm2s_cmd_ready(mm2s_cmd_ready[i]),
            .s2mm_cmd_valid(s2mm_cmd_valid[i]), .s2mm_cmd_ready(s2mm_cmd_ready[i]),
            .mover_cmd(mover_cmd[i]), .mm2s_sts_valid(mm2s_sts_valid[i]), .mm2s_sts(mm2s_sts[i]),
            .mm2s_sts_ready(mm2s_sts_ready[i]), .s2mm_sts_valid(s2mm_sts_valid[i]),
            .s2mm_sts(s2mm_sts[i]), .s2mm_sts_ready(s2mm_sts_ready[i]),
            .mm2s_valid(mm2s_valid[i]), .mm2s_ready(mm2s_ready[i]), .mm2s_data(mm2s_data[i]),
            .mm2s_keep(mm2s_keep[i]), .mm2s_last(mm2s_last[i]),
            .s2mm_valid(s2mm_valid[i]), .s2mm_ready(s2mm_ready[i]), .s2mm_data(s2mm_data[i]),
            .s2mm_keep(s2mm_keep[i]), .s2mm_last(s2mm_last[i]),
            .sram_rd_valid(rd_valid[CLIENT]), .sram_wr_valid(wr_valid[CLIENT]),
            .sram_row(wr_row[CLIENT]), .sram_rd_ready(rd_ready[CLIENT]), .sram_wr_ready(wr_ready[CLIENT]),
            .sram_rsp_valid(rsp_valid[CLIENT]), .sram_rsp_data(rsp_data[CLIENT]),
            .sram_wr_data(wr_data[CLIENT]), .sram_wr_mask(wr_mask[CLIENT])
        );
    end

    sram_fabric #(.ROW_BITS(ROW_BITS), .CLIENTS(CLIENTS), .DATA_BITS(DATA_BITS)) router (.legacy_re,.legacy_we,.legacy_ra,.legacy_wa,.legacy_data,.legacy_mask,.legacy_q,
        .clk, .rst_n, .rd_owner, .wr_owner, .rd_valid, .wr_valid, .rd_bank, .wr_bank,
        .rd_row, .wr_row, .wr_data, .wr_mask, .rd_ready, .wr_ready, .rsp_valid, .rsp_data,
        .copy_valid(copy_valid && copy_ready), .copy_ready(fabric_copy_ready), .copy_done, .copy_error,
        .src_bank(copy_src_bank), .dst_bank(copy_dst_bank), .src_row(copy_src_row),
        .dst_row(copy_dst_row), .byte_count(copy_bytes)
    );
endmodule

