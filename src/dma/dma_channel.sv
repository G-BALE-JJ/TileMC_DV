// One descriptor in flight per mover. All ports here use the compute clock.
// AXI-stream clock converters bridge the vendor IP clock if it differs.
module dma_channel #(
    parameter int ROW_BITS = 10,
    parameter int DATA_BITS = 256,
    parameter bit CAN_LOAD = 1,
    parameter bit CAN_STORE = 1,
    localparam int ROW_BYTES = DATA_BITS/8,
    localparam int OFFSET_BITS = $clog2(ROW_BYTES)
)(
    input  logic clk, rst_n,
    input  logic start, start_load,
    input  logic [1:0] start_bank,
    input  logic [ROW_BITS-1:0] start_row,
    input  logic [63:0] start_addr,
    input  logic [22:0] start_bytes,
    output logic busy, fault, done, error,
    output logic load,
    output logic [1:0] bank,
    output logic mm2s_cmd_valid, s2mm_cmd_valid,
    input  logic mm2s_cmd_ready, s2mm_cmd_ready,
    output logic [103:0] mover_cmd,
    input  logic mm2s_sts_valid, s2mm_sts_valid,
    input  logic [7:0] mm2s_sts, s2mm_sts,
    output logic mm2s_sts_ready, s2mm_sts_ready,
    input  logic mm2s_valid,
    output logic mm2s_ready,
    input  logic [DATA_BITS-1:0] mm2s_data,
    input  logic [ROW_BYTES-1:0] mm2s_keep,
    input  logic mm2s_last,
    output logic s2mm_valid,
    input  logic s2mm_ready,
    output logic [DATA_BITS-1:0] s2mm_data,
    output logic [ROW_BYTES-1:0] s2mm_keep,
    output logic s2mm_last,
    output logic sram_rd_valid, sram_wr_valid,
    output logic [ROW_BITS-1:0] sram_row,
    input  logic sram_rd_ready, sram_wr_ready, sram_rsp_valid,
    input  logic [DATA_BITS-1:0] sram_rsp_data,
    output logic [DATA_BITS-1:0] sram_wr_data,
    output logic [ROW_BYTES-1:0] sram_wr_mask
);
    logic cmd_sent, status_seen, data_finished;
    logic [22:0] remaining;
    logic pending, pending_last;
    logic [ROW_BYTES-1:0] pending_keep;

    logic [DATA_BITS-1:0] fifo_data [0:1];
    logic [ROW_BYTES-1:0] fifo_keep [0:1];
    logic fifo_last [0:1];
    logic head, tail;
    logic [1:0] count;

    // Register the mask and last flag together with remaining. Byte j of
    // the next beat is present iff the current count exceeds ROW_BYTES+j.
    // Hold them during stalls. Avoid shift/subtract on the SRAM grant path.
    logic [ROW_BYTES-1:0] row_keep;
    logic last_row;
    wire cmd_fire = (mm2s_cmd_valid && mm2s_cmd_ready) ||
                    (s2mm_cmd_valid && s2mm_cmd_ready);
    wire status_fire = (mm2s_sts_valid && mm2s_sts_ready) ||
                       (s2mm_sts_valid && s2mm_sts_ready);
    wire bad_status = (load ? mm2s_sts : s2mm_sts) != 8'h80;
    wire bad_stream = mm2s_keep != row_keep || mm2s_last != last_row;
    wire loading = CAN_LOAD && busy && load && cmd_sent && !data_finished;
    wire storing = CAN_STORE && busy && !load && cmd_sent;
    wire push = storing && sram_rsp_valid && pending;
    wire pop = s2mm_valid && s2mm_ready;
    wire read_taken = sram_rd_valid && sram_rd_ready;
    wire write_taken = sram_wr_valid && sram_wr_ready;
    wire response_has_room = ({1'b0,count} + {2'b0,pending} < 3'd2) || pop;

    assign mm2s_cmd_valid = CAN_LOAD && busy && load && !cmd_sent;
    assign s2mm_cmd_valid = CAN_STORE && busy && !load && !cmd_sent;
    assign mm2s_sts_ready = CAN_LOAD && busy && load && cmd_sent && !status_seen;
    assign s2mm_sts_ready = CAN_STORE && busy && !load && cmd_sent && !status_seen;
    assign mm2s_ready = loading && (mm2s_valid && bad_stream || sram_wr_ready);
    assign sram_wr_valid = loading && mm2s_valid && !bad_stream;
    assign sram_wr_data = mm2s_data;
    assign sram_wr_mask = row_keep;
    assign sram_rd_valid = storing && remaining != 0 && response_has_room;
    assign s2mm_valid = storing && count != 0;
    assign s2mm_data = CAN_STORE ? fifo_data[head] : '0;
    assign s2mm_keep = CAN_STORE ? fifo_keep[head] : '0;
    assign s2mm_last = CAN_STORE && fifo_last[head];

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            busy <= 0;
            fault <= 0;
            done <= 0;
            error <= 0;
            cmd_sent <= 0;
            data_finished <= 0;
            status_seen <= 0;
            pending <= 0;
            head <= 0;
            tail <= 0;
            count <= 0;
        end else begin
            done <= 0;
            error <= 0;
            if (start) begin
                busy <= 1;
                load <= start_load;
                bank <= start_bank;
                sram_row <= start_row;
                remaining <= start_bytes;
                last_row <= (start_bytes <= ROW_BYTES);
                for(int j=0;j<ROW_BYTES;j++) row_keep[j] <= start_bytes > j;
                // PG022: 64-bit SADDR, tag 0, EOF, INCR, BTT.
                mover_cmd <= {8'h00, start_addr, 1'b0, 1'b1, 6'd0, 1'b1, start_bytes};
                cmd_sent <= 0;
                data_finished <= 0;
                status_seen <= 0;
                pending <= 0;
                head <= 0;
                tail <= 0;
                count <= 0;
            end else if (busy) begin
                if (cmd_fire) cmd_sent <= 1;
                if (status_fire) status_seen <= 1;
                if (read_taken || write_taken) begin
                    remaining <= last_row ? 0 : remaining - ROW_BYTES;
                    last_row <= (remaining <= 2*ROW_BYTES);
                    for(int j=0;j<ROW_BYTES;j++) row_keep[j] <= remaining > ROW_BYTES+j;
                    sram_row <= sram_row + 1'b1;
                end
                if (write_taken && last_row || pop && s2mm_last) data_finished <= 1;

                if (CAN_STORE) begin
                    pending <= read_taken;
                    if (read_taken) begin
                        pending_last <= last_row;
                        pending_keep <= row_keep;
                    end
                    if (push) begin
                        fifo_data[tail] <= sram_rsp_data;
                        fifo_keep[tail] <= pending_keep;
                        fifo_last[tail] <= pending_last;
                        tail <= ~tail;
                    end
                    if (pop) head <= ~head;
                    case ({push, pop})
                        2'b10: count <= count + 1'b1;
                        2'b01: count <= count - 1'b1;
                        default: ;
                    endcase
                end

                if (status_fire && bad_status || mm2s_valid && mm2s_ready && bad_stream) begin
                    // An errored transfer may have written a prefix. Quarantine
                    // the lane until the mover and its client are reset.
                    busy <= 0;
                    fault <= 1;
                    error <= 1;
                end else if (status_seen && data_finished) begin
                    busy <= 0;
                    done <= 1;
                end
            end
        end
    end
endmodule
