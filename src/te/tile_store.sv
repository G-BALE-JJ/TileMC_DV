// Drain the 64 result tiles to consecutive 512-bit SRAM lines. Each cu_core read
// returns one tile; reserve its buffer before issuing the next read.
module tile_store #(parameter integer ROW_BITS = 10) (
    input wire clk, rst_n, start,
    input wire [1:0] dst_bank,
    input wire [ROW_BITS-1:0] dst_row,
    output wire ready,
    output reg done, reject,
    output wire read_valid,
    output reg [5:0] read_tile,
    input wire result_valid,
    input wire [511:0] result_data,
    output wire wr_valid,
    input wire wr_ready,
    output reg [1:0] wr_bank,
    output reg [ROW_BITS-1:0] wr_row,
    output reg [511:0] wr_data
);
    localparam IDLE=2'd0, READ_TILE=2'd1, WAIT_DATA=2'd2, STORE=2'd3;
    reg [1:0] state;
    assign ready = rst_n && state == IDLE;
    assign read_valid = state == READ_TILE;
    assign wr_valid = state == STORE;
    always @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE;
            done <= 1'b0;
            reject <= 1'b0;
            read_tile <= 6'd0;
        end else begin
            done <= 1'b0;
            reject <= 1'b0;
            case (state)
                IDLE: if (start) begin
                    if (ROW_BITS < 6 || dst_row > {ROW_BITS{1'b1}} - 63)
                        reject <= 1'b1;
                    else begin
                        wr_bank <= dst_bank;
                        wr_row <= dst_row;
                        read_tile <= 6'd0;
                        state <= READ_TILE;
                    end
                end
                READ_TILE: state <= WAIT_DATA;
                WAIT_DATA: if (result_valid) begin
                    wr_data <= result_data;
                    state <= STORE;
                end
                STORE: if (wr_ready) begin
                    if (read_tile == 6'd63) begin
                        done <= 1'b1;
                        state <= IDLE;
                    end else begin
                        read_tile <= read_tile + 1'b1;
                        wr_row <= wr_row + 1'b1;
                        state <= READ_TILE;
                    end
                end
            endcase
        end
    end
endmodule
