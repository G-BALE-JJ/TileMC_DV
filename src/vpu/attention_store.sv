// Read the 4x4 TE tiles in producing order. In FP16 mode each 32-bit
// accumulator contains one FP16 result in bits 15:0.
module attention_store #(parameter integer ROW_BITS = 10) (
    input wire clk, rst_n, start,
    input wire [1:0] dst_bank,
    input wire [ROW_BITS-1:0] dst_row,
    input wire [15:0] row_count, row_stride,
    output wire ready, read_valid, wr_valid,
    output reg done, reject,
    output wire [5:0] read_tile,
    input wire result_valid,
    input wire [511:0] result_data,
    input wire wr_ready,
    output reg [1:0] wr_bank,
    output reg [ROW_BITS-1:0] wr_row,
    output wire [511:0] wr_data
);
    reg active;
    reg [6:0] issued,received,tile_count;
    reg [5:0] written,rows_total;
    reg [ROW_BITS-1:0] stride;
    // Only 1..32 rows are legal. Keep the independent full-width
    // range check below, and bound the multiply to 5 x 16 bits.
    wire [4:0] last_index=row_count[4:0]-5'd1;
    wire [20:0] last_offset=last_index*row_stride;
    wire [31:0] last_row=dst_row+{11'd0,last_offset};
    // Reserve the slot when issuing a tile, including all conversion latency.
    // Reuse a group only after the writer has drained all four rows.
    wire [4:0] next_group={1'b0,issued[6:3]};
    wire [4:0] free_limit={1'b0,written[5:2]}+5'd4;
    assign ready=rst_n && !active;
    assign read_valid=active && issued<tile_count && next_group<free_limit;
    assign read_tile=issued[5:0];
    // Prefetch only complete groups. A stalled line owns its ring slot
    // until accepted, so issued tiles can never overwrite unread data.
    reg [5:0] fetch;
    reg line_valid;
    reg [1:0] read_lane;
    wire [63:0] bank_out[0:7];
    wire load_line=active && (!line_valid || wr_ready) &&
                   fetch<rows_total && fetch[5:2]<received[6:3];
    assign wr_valid=active && line_valid;
    always @(posedge clk) begin
        if(!rst_n || !active) begin
            fetch<=0;
            line_valid<=0;
        end else if(load_line) begin
            read_lane<=fetch[1:0];
            fetch<=fetch+1'b1;
            line_valid<=1;
        end else if(wr_ready) line_valid<=0;
    end
    // Four independent 64-bit writes per tile. XOR the subrow into
    // the low column bits so every complete row reads all banks once.
    wire [63:0] packed_row[0:3];
    for(genvar r=0;r<4;r++) begin: gather_row
        for(genvar c=0;c<4;c++) begin: gather_column
            assign packed_row[r][16*c+:16]=result_data[32*(4*r+c)+:16];
        end
    end
    for(genvar b=0;b<8;b++) begin: banks
        localparam [2:0] ID=b;
        wire [1:0] lane=received[1:0]^ID[1:0];
        wire [3:0] address={received[4:3],lane};
        wire push=active && result_valid && received[2]==ID[2];
        wire [63:0] din=packed_row[lane];
        (* ram_style="block" *) reg [63:0] mem[0:15];
        reg [63:0] dout;
        always @(posedge clk) begin
            if(push) mem[address]<=din;
            if(load_line) dout<=mem[fetch[3:0]];
        end
        assign bank_out[b]=dout;
        assign wr_data[64*b+:64]=bank_out[{ID[2],ID[1:0]^read_lane}];
        `ifndef SYNTHESIS
        always @(posedge clk)
            if(rst_n && push && load_line && address==fetch[3:0])
                $fatal(1,"Gather read/write collision");
        `endif
    end
    always @(posedge clk) begin
        reject<=0;
        done<=0;
        if(!rst_n) active<=0;
        else if(ready && start) begin
            if(row_count==0 || row_count>32 || row_stride==0 || last_row>=(32'd1<<ROW_BITS)) reject<=1;
            else begin
                active<=1;
                wr_bank<=dst_bank;
                wr_row<=dst_row;
                stride<=row_stride[ROW_BITS-1:0];
                rows_total<=row_count[5:0];
                tile_count<=((row_count+3)>>2)<<3;
                issued<=0;
                received<=0;
                written<=0;
            end
        end else if(active) begin
            if(read_valid) issued<=issued+1'b1;
            if(result_valid) received<=received+1'b1;
            if(wr_valid && wr_ready) begin
                written<=written+1'b1;
                wr_row<=wr_row+stride;
                if(written+1'b1==rows_total) begin active<=0;done<=1;end
            end
        end
    end
endmodule
