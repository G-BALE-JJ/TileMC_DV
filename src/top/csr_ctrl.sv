// Private peripheral registers for the U50 E203 scheduler.
module csr_ctrl #(
    parameter int ROW_BITS = 10
) (
    input  logic clk, rst_n,
    input  logic csr_cmd_valid, csr_cmd_read,
    input  logic [31:0] csr_cmd_addr, csr_cmd_wdata,
    input  logic [3:0] csr_cmd_wmask,
    output logic csr_cmd_ready, csr_rsp_valid, csr_rsp_err,
    input  logic csr_rsp_ready,
    output logic [31:0] csr_rsp_rdata,
    input  logic [31:0] host_request,
    output logic [31:0] cpu_mailbox,

    output logic cmd_valid, cmd_load,
    input  logic cmd_ready, cmd_reject,
    output logic [1:0] cmd_lane, cmd_bank,
    output logic [ROW_BITS-1:0] cmd_row,
    output logic [63:0] cmd_addr,
    output logic [22:0] cmd_bytes,
    input  logic [3:0] dma_busy, dma_done, dma_error, dma_fault,

    output logic feed_valid, first, last, accumulate,
    output logic [3:0] mode,
    output logic [1:0] a_bank, b_bank,
    output logic [ROW_BITS-1:0] a_row, b_row,
    input  logic feed_ready,
    input  logic tile_valid,

    output logic store_start,
    output logic [1:0] dst_bank,
    output logic [ROW_BITS-1:0] dst_row,
    input  logic store_ready, store_done, store_reject,
    output logic copy_valid,
    output logic [1:0] copy_src_bank, copy_dst_bank,
    output logic [ROW_BITS-1:0] copy_src_row, copy_dst_row,
    output logic [ROW_BITS+6:0] copy_bytes,
    input  logic copy_ready, copy_done, copy_error,

    output logic issue_valid,
    output logic [208:0] command,
    output logic [287:0] cfg,
    output logic cfg_rms_accurate, cfg_lut_accurate,
    input  logic sfu_issue_ready, busy, done, format_error,
    output logic profile_start, profile_stop,
    input  logic profile_active,
    input logic [21:0] hbm_accept,
    input  logic [47:0] profile_cycles, profile_te_cycles, profile_dma_cycles,
    input  logic [47:0] profile_sfu_cycles, profile_vpu_cycles
);
    localparam logic [31:0] BASE = 32'h10000000;
    localparam logic [31:0] ROWS = 32'd1 << ROW_BITS;
    localparam logic [2:0] OP_DMA = 1, OP_FEED = 2, OP_STORE = 3,
        OP_SFU = 4, OP_COPY = 5, OP_PROFILE_START = 6, OP_PROFILE_STOP = 7;

    logic [31:0] args [0:3];
    logic [31:0] sfu_words [0:6];
    logic [31:0] sfu_cfg [0:18];
    logic [31:0] events, new_events, clear_events, byte_mask;
    logic tile_seen;
    logic [ROW_BITS:0] feed_remaining;
    logic [ROW_BITS-1:0] b_increment;
    logic send_first, send_last;
    logic [7:0] offset;
    logic [4:0] arg_index, sfu_index, cfg_index;
    logic arg_access, sfu_access, cfg_access;
    logic select_addr, take, dispatch, dispatch_done, valid_op, valid_feed;
    logic [2:0] pending_op;
    logic [31:0] read_data;
    logic valid_read, valid_write;

    assign offset = csr_cmd_addr[9:2];
    assign select_addr = csr_cmd_addr[31:10] == BASE[31:10]
                         && csr_cmd_addr[1:0] == 2'b00;
    assign arg_access = offset >= 8'h10 && offset <= 8'h13;
    assign sfu_access = offset >= 8'h20 && offset <= 8'h26;
    assign cfg_access = offset >= 8'h30 && offset <= 8'h42;
    assign arg_index = {3'b0, offset[1:0]};
    assign sfu_index = {2'b0, offset[2:0]};
    assign cfg_index = 5'(offset - 8'h30);
    for (genvar byte_num = 0; byte_num < 4; byte_num++) begin : write_mask
        assign byte_mask[byte_num*8 +: 8] = {8{csr_cmd_wmask[byte_num]}};
    end

    // Hold the descriptor until the selected unit accepts it. Registering
    // the opcode separates the peripheral bus response from unit handshakes.
    assign dispatch = select_addr && offset == 8'h03 && !csr_cmd_read
                      && csr_cmd_wmask == 4'hf;
    wire [16:0] b_stride={1'b0,args[0][31:16]}+17'd1;
    // Every argument write forces rsp_valid for at least one full cycle.
    // cmd_ready is low in that cycle, so the earliest subsequent dispatch
    // sees the updated span. Keep all product bits for illegal descriptors.
    wire [ROW_BITS-1:0] steps = args[3][ROW_BITS-1:0] - 1'b1;
    logic [ROW_BITS+16:0] b_span;
    always_ff @(posedge clk) begin
        if (!rst_n) b_span <= '0;
        else b_span <= steps * b_stride;
    end
    wire [ROW_BITS+33:0] b_last = {1'b0,args[2]} + b_span;
    // Mode 6 is an atomic compensated binary16 tile, 1..256 full K rows.
    assign valid_feed = (args[0][7:4]!=4'd6 || (args[3]<=256 && args[0][10:8]==3'b110))
        && args[0][1:0] != args[0][3:2]
        && args[3] != 0 && args[3] <= ROWS
        && args[1] <= ROWS - args[3] && b_stride<=ROWS && b_last<ROWS;
    assign valid_op = csr_cmd_wdata[31:3] == 0 && csr_cmd_wdata[2:0] != 0
        && (csr_cmd_wdata[2:0] != OP_FEED || valid_feed);
    assign csr_cmd_ready = !csr_rsp_valid && pending_op == 0;
    assign take = csr_cmd_valid && csr_cmd_ready;

    assign cmd_valid = pending_op == OP_DMA;
    assign cmd_lane = args[0][1:0];
    assign cmd_bank = args[0][3:2];
    assign cmd_load = args[0][4];
    assign cmd_row = args[0][8 +: ROW_BITS];
    assign cmd_addr = {args[2], args[1]};
    assign cmd_bytes = args[3][22:0];
    assign store_start = pending_op == OP_STORE && store_ready && !feed_valid;
    assign dst_bank = args[0][1:0];
    assign dst_row = args[1][ROW_BITS-1:0];
    assign copy_valid = pending_op == OP_COPY;
    assign copy_src_bank = args[0][1:0];
    assign copy_dst_bank = args[0][3:2];
    assign copy_src_row = args[1][ROW_BITS-1:0];
    assign copy_dst_row = args[2][ROW_BITS-1:0];
    assign copy_bytes = args[3][ROW_BITS+6:0];
    assign issue_valid = pending_op == OP_SFU && sfu_issue_ready && !feed_valid;
    assign command = {sfu_words[6][16:0], sfu_words[5], sfu_words[4],
                      sfu_words[3], sfu_words[2], sfu_words[1], sfu_words[0]};
    for (genvar field = 0; field < 18; field++) begin : config_fields
        assign cfg[16*field +: 16] = sfu_cfg[field][15:0];
    end
    assign {cfg_lut_accurate, cfg_rms_accurate} = sfu_cfg[18][1:0];
    // One increment per accepted 256-bit read beat, in the core clock domain.
    logic [31:0] accepted [0:21];
    logic [63:0] ticks,begin_tick,end_tick;
    logic [21:0] overflow;
    always_ff @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin ticks<=0;begin_tick<=0;end_tick<=0;end
        else begin
            ticks<=ticks+1'b1;
            if(profile_start && !profile_active) begin_tick<=ticks+1'b1;
            if(profile_stop && profile_active) end_tick<=ticks;
        end
    end
    for(genvar pc=0;pc<22;pc++) begin: counters
        always_ff @(posedge clk) begin
            if(!rst_n || (profile_start && !profile_active)) begin
                accepted[pc]<=0;
                overflow[pc]<=0;
            end else if(profile_active && !profile_stop && hbm_accept[pc]) begin
                accepted[pc]<=accepted[pc]+1'b1;
                if(&accepted[pc]) overflow[pc]<=1;
            end
        end
    end
    assign profile_start = pending_op == OP_PROFILE_START;
    assign profile_stop = pending_op == OP_PROFILE_STOP;
    assign feed_valid = feed_remaining != 0;
    assign first = send_first;
    assign last = send_last && feed_remaining == 1;

    wire start_feed = pending_op == OP_FEED && !feed_valid;
    assign dispatch_done = (cmd_valid && cmd_ready) || (copy_valid && copy_ready)
        || store_start || issue_valid || profile_start || profile_stop || start_feed;
    wire tile_complete = tile_seen || tile_valid;
    assign new_events = {16'b0, copy_error, copy_done, store_reject, store_done,
                         cmd_reject, format_error, done, tile_complete && !tile_seen,
                         dma_error, dma_done};
    assign clear_events = take && select_addr && !csr_cmd_read && offset == 8'h02
                          ? csr_cmd_wdata & byte_mask : 32'b0;

    always_comb begin
        read_data = 32'b0;
        valid_read = 1'b1;
        case (offset)
            8'h00: read_data = 32'h55353001;
            8'h01: read_data = {17'b0, profile_active, copy_ready, store_ready,
                                 sfu_issue_ready, feed_valid, busy, dma_fault, dma_busy};
            8'h02: read_data = events;
            8'h04: read_data = cpu_mailbox;
            8'h05: read_data = host_request;
            8'h06: read_data = ROWS;
            8'h60: read_data = accepted[0];
            8'h61: read_data = accepted[1];
            8'h62: read_data = accepted[2];
            8'h63: read_data = accepted[3];
            8'h64: read_data = accepted[4];
            8'h65: read_data = accepted[5];
            8'h66: read_data = accepted[6];
            8'h67: read_data = accepted[7];
            8'h68: read_data = accepted[8];
            8'h69: read_data = accepted[9];
            8'h6a: read_data = accepted[10];
            8'h6b: read_data = accepted[11];
            8'h6c: read_data = accepted[12];
            8'h6d: read_data = accepted[13];
            8'h6e: read_data = accepted[14];
            8'h6f: read_data = accepted[15];
            8'h70: read_data = accepted[16];
            8'h71: read_data = accepted[17];
            8'h72: read_data = accepted[18];
            8'h73: read_data = accepted[19];
            8'h74: read_data = accepted[20];
            8'h75: read_data = accepted[21];
            8'h76: read_data = begin_tick[31:0];
            8'h77: read_data = begin_tick[63:32];
            8'h78: read_data = end_tick[31:0];
            8'h79: read_data = end_tick[63:32];
            8'h7a: read_data = {10'd0,overflow};
            8'h7b: read_data = 32'h48323536;
            8'h50: read_data = profile_cycles[31:0];
            8'h51: read_data = {16'b0, profile_cycles[47:32]};
            8'h52: read_data = profile_te_cycles[31:0];
            8'h53: read_data = {16'b0, profile_te_cycles[47:32]};
            8'h54: read_data = profile_dma_cycles[31:0];
            8'h55: read_data = {16'b0, profile_dma_cycles[47:32]};
            8'h56: read_data = profile_sfu_cycles[31:0];
            8'h57: read_data = {16'b0, profile_sfu_cycles[47:32]};
            8'h58: read_data = profile_vpu_cycles[31:0];
            8'h59: read_data = {16'b0, profile_vpu_cycles[47:32]};
            default: begin
                valid_read = arg_access || sfu_access || cfg_access;
                if (arg_access) read_data = args[arg_index[1:0]];
                if (sfu_access) read_data = sfu_words[sfu_index[2:0]];
                if (cfg_access) read_data = sfu_cfg[cfg_index];
            end
        endcase
    end
    assign valid_write = arg_access || sfu_access || cfg_access || offset == 8'h02
                         || offset == 8'h04 || (dispatch && valid_op);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            csr_rsp_valid <= 1'b0;
            csr_rsp_err <= 1'b0;
            csr_rsp_rdata <= 32'b0;
            pending_op <= 3'b0;
            cpu_mailbox <= 32'b0;
            events <= 32'b0;
            tile_seen <= 1'b0;
            feed_remaining <= '0;
            {a_row, b_row, a_bank, b_bank, mode, accumulate, send_first, send_last} <= '0;
            for (int i = 0; i < 4; i++) args[i] <= 32'b0;
            for (int i = 0; i < 7; i++) sfu_words[i] <= 32'b0;
            for (int i = 0; i < 19; i++) sfu_cfg[i] <= 32'b0;
        end else begin
            events <= (events & ~clear_events) | new_events;
            if (csr_rsp_ready) csr_rsp_valid <= 1'b0;
            if (dispatch_done) begin
                pending_op <= 3'b0;
                csr_rsp_valid <= 1'b1;
            end
            if (take) begin
                if (dispatch && valid_op)
                    pending_op <= csr_cmd_wdata[2:0];
                else
                    csr_rsp_valid <= 1'b1;
                csr_rsp_err <= !select_addr || (csr_cmd_read ? !valid_read : !valid_write);
                csr_rsp_rdata <= csr_cmd_read && select_addr ? read_data : 32'b0;
                if (select_addr && !csr_cmd_read) begin
                    if (arg_access)
                        args[arg_index[1:0]] <= (args[arg_index[1:0]] & ~byte_mask)
                                                | (csr_cmd_wdata & byte_mask);
                    if (sfu_access)
                        sfu_words[sfu_index[2:0]] <= (sfu_words[sfu_index[2:0]] & ~byte_mask)
                                                    | (csr_cmd_wdata & byte_mask);
                    if (cfg_access)
                        sfu_cfg[cfg_index] <= (sfu_cfg[cfg_index] & ~byte_mask)
                                              | (csr_cmd_wdata & byte_mask);
                    if (offset == 8'h04)
                        cpu_mailbox <= (cpu_mailbox & ~byte_mask) | (csr_cmd_wdata & byte_mask);
                end
            end

            if (start_feed) begin
                a_row <= args[1][ROW_BITS-1:0];
                b_row <= args[2][ROW_BITS-1:0];
                b_increment <= b_stride[ROW_BITS-1:0];
                feed_remaining <= args[3][ROW_BITS:0];
                {send_last, send_first, accumulate, mode, b_bank, a_bank} <= args[0][10:0];
                if (args[0][9]) tile_seen <= 1'b0;
            end else if (feed_valid && feed_ready) begin
                a_row <= a_row + 1'b1;
                b_row <= b_row + b_increment;
                feed_remaining <= feed_remaining - 1'b1;
                send_first <= 1'b0;
            end
            if (!start_feed || !args[0][9]) tile_seen <= tile_seen | tile_valid;
        end
    end
endmodule
