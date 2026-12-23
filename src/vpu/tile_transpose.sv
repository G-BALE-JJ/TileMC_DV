// Transpose a 32x32 panel or move FP16 rows to or from the SFU's
// feature-pair interleave. Every scratchpad access is one 512-bit line.
module tile_transpose #(
    parameter integer ROW_BITS=10,
    parameter bit ENABLE_PACKED_SFU=1'b0,
    parameter bit PIPE_PACKED_SFU=1'b0,
    parameter integer PACKED_SFU_ROWS=4,
    parameter bit ENABLE_NATIVE_VPU_PACK=1'b0
) (
    input wire clk, rst_n, start,
    input wire [15:0] source, destination, pitch,
    input wire [1:0] layout,
    input wire [13:0] chunks,
    output wire ready, rd_valid, wr_valid,
    output reg done, reject,
    output reg [1:0] rd_bank, wr_bank,
    output reg [ROW_BITS-1:0] rd_row, wr_row,
    input wire rd_ready, rsp_valid, wr_ready,
    input wire [511:0] rsp_data,
    output wire [511:0] wr_data
);
    localparam [1:0] IDLE=0, READ_ROWS=1, WRITE_COLS=2, MOVE_PACKED=3;
    localparam [1:0] TRANSPOSE=0, PACK_SFU=1, UNPACK_SFU=2, MERGE_VPU=3;
    reg [1:0] state;
    reg [1:0] mode;
    reg [5:0] issued;
    reg strided_two;
    reg [4:0] received, column, read_last, write_last;
    reg [13:0] chunks_left;
    reg [15:0] packed_read_count, packed_write_count, packed_issued, packed_received, packed_written;
    reg [ROW_BITS-1:0] read_step, write_step, read_base, write_base;
    // Each panel word uses bank = row XOR column. Both a complete
    // row write and a complete column read hit every bank once.
    wire [31:0][15:0] panel_in[0:5],panel_out[0:5];
    assign panel_in[0]=rsp_data;
    // A fixed exchange at each bit avoids 32 independent 32:1 selectors.
    for(genvar k=0;k<5;k++) begin: permute
        for(genvar i=0;i<32;i++) begin: word
            localparam integer OTHER=i^(1<<k);
            assign panel_in[k+1][i]=received[k]?panel_in[k][OTHER]:panel_in[k][i];
            assign panel_out[k+1][i]=column[k]?panel_out[k][OTHER]:panel_out[k][i];
        end
    end
    wire [3:0][511:0] packed_lines;
    wire [1:0] requested_mode=ENABLE_PACKED_SFU ? layout : TRANSPOSE;
    wire vpu_pack_override=(ENABLE_NATIVE_VPU_PACK && requested_mode==PACK_SFU && pitch[15]) ||
        (ENABLE_PACKED_SFU && PACKED_SFU_ROWS==2 && pitch[15] &&
         (requested_mode==PACK_SFU || requested_mode==UNPACK_SFU));
    wire request_two=(PACKED_SFU_ROWS==2) && !vpu_pack_override;
    // Only layout 0 with pitch[15] set opts into consecutive 32x32 panels.
    wire batch = requested_mode==TRANSPOSE && pitch[15];
    wire [13:0] panels = batch ? chunks : 14'd1;
    wire [15:0] line_pitch=(batch || vpu_pack_override) ? {1'b0,pitch[14:0]} : pitch;
    wire [20:0] strided_last=((request_two && requested_mode!=MERGE_VPU) ? 21'd1 : 21'd3)
        *line_pitch+{7'b0,chunks}-21'd1;
    wire [20:0] packed_last={5'b0,chunks,2'b00}-21'd1;
    wire [20:0] source_end = {1'b0,source[ROW_BITS-1:0]} +
        (requested_mode==TRANSPOSE ? 21'd31*line_pitch+{7'b0,panels}-21'd1 :
         requested_mode==UNPACK_SFU ? packed_last : strided_last);
    wire [20:0] destination_end = {1'b0,destination[ROW_BITS-1:0]} +
        (requested_mode==TRANSPOSE ? {2'b0,panels,5'b0}-21'd1 :
         requested_mode==UNPACK_SFU ? strided_last : packed_last);
    wire legal = (!batch || (chunks!=0 && {2'b0,chunks}<=line_pitch)) && line_pitch != 0 && (source >> (ROW_BITS+2)) == 0 &&
                 (destination >> (ROW_BITS+2)) == 0 &&
                 source[ROW_BITS+:2] != destination[ROW_BITS+:2] &&
                 source_end < (1<<ROW_BITS) && destination_end < (1<<ROW_BITS) &&
                 (requested_mode==TRANSPOSE ||
                  ((requested_mode!=MERGE_VPU || ENABLE_NATIVE_VPU_PACK) &&
                   chunks!=0 && chunks<=line_pitch));
    assign ready = rst_n && state==IDLE;
    wire packed_move = PIPE_PACKED_SFU && state==MOVE_PACKED;
    wire read_two = strided_two && mode==PACK_SFU;
    wire write_two = strided_two && mode==UNPACK_SFU;
    wire [14:0] issued_group = read_two ? packed_issued[15:1] : {1'b0,packed_issued[15:2]};
    wire [14:0] received_group = read_two ? packed_received[15:1] : {1'b0,packed_received[15:2]};
    wire [14:0] written_group = write_two ? packed_written[15:1] : {1'b0,packed_written[15:2]};
    wire [14:0] packed_read_limit = written_group + 15'd4;
    assign rd_valid = (state==READ_ROWS && issued<={1'b0,read_last}) ||
        (packed_move && packed_issued<packed_read_count && issued_group<packed_read_limit);
    assign wr_valid = state==WRITE_COLS ||
        (packed_move && written_group<received_group);
    wire [511:0] transposed;
    wire [1:0] packed_column = packed_move ? (write_two ? {1'b0,packed_written[0]} : packed_written[1:0]) : column[1:0];
    wire [3:0] packed_slot_base = packed_move ? {written_group[1:0],2'b00} : 4'd0;
    wire [3:0] packed_read_slot = read_two ? {received_group[1:0],1'b0,packed_received[0]} : packed_received[3:0];
    wire packed_read_last = read_two ? packed_issued[0] : (&packed_issued[1:0]);
    wire packed_write_last = write_two ? packed_written[0] : (&packed_written[1:0]);
    wire [ROW_BITS-1:0] next_read_base=read_base+(mode==UNPACK_SFU ? 4 : 1);
    wire [ROW_BITS-1:0] next_write_base=write_base+(mode==TRANSPOSE ? 32 : mode==UNPACK_SFU ? 1 : 4);
    for(genvar b=0;b<32;b++) begin: panel
        (* ram_style="distributed" *) reg [15:0] memory [0:31];
        wire [4:0] row=b[4:0]^column;
        always @(posedge clk)
            if(rsp_valid && state==READ_ROWS && mode==TRANSPOSE)
                memory[received]<=panel_in[5][b];
        assign panel_out[0][b]=memory[row];
        assign transposed[16*b+:16]=panel_out[5][b];
    end
    if(ENABLE_PACKED_SFU) begin: packed_sfu
        // Four rolling groups of at most four rows. The producer waits
        // for the consumer before reusing a group.
        wire [3:0] slot=packed_move ? packed_read_slot : received[3:0];
        for(genvar p=0;p<4;p++) begin: buffer
            (* ram_style="distributed" *) reg [511:0] lines [0:3];
            always @(posedge clk)
                if(rsp_valid && mode!=TRANSPOSE &&
                    (state==READ_ROWS || packed_move) && slot[1:0]==p)
                    lines[slot[3:2]]<=rsp_data;
            assign packed_lines[p]=lines[packed_slot_base[3:2]];
        end
        for(genvar word=0; word<16; word++) begin: pairs
            // The original SFU retains its four-word stride. A two-row
            // command leaves the remaining two words in each group unused.
            wire [31:0] packed_pair=read_two && word%4 >= 2 ? 32'd0 :
                packed_lines[word%4][32*(4*packed_column+word/4)+:32];
            // One 128-bit slice holds one K pair for eight VPU rows.
            wire [31:0] merged_word=packed_lines[word/4][32*(4*packed_column+word%4)+:32];
            assign wr_data[32*word+:32]=mode==PACK_SFU ?
                packed_pair : mode==UNPACK_SFU ?
                packed_lines[word/4][32*(4*(word%4)+packed_column)+:32] :
                ENABLE_NATIVE_VPU_PACK && mode==MERGE_VPU ? merged_word : transposed[32*word+:32];
        end
    end else begin: transpose_only
        assign wr_data=transposed;
    end
    always @(posedge clk) begin
        done<=0;
        reject<=0;
        if(!rst_n) state<=IDLE;
        else case(state)
            IDLE: if(start) begin
                if(!legal) reject<=1;
                else begin
                    rd_bank<=source[ROW_BITS+:2]; rd_row<=source[ROW_BITS-1:0];
                    wr_bank<=destination[ROW_BITS+:2]; wr_row<=destination[ROW_BITS-1:0];
                    mode<=requested_mode;
                    strided_two<=request_two;
                    read_last<=requested_mode==TRANSPOSE ? 5'd31 :
                        request_two && requested_mode==PACK_SFU ? 5'd1 : 5'd3;
                    write_last<=requested_mode==TRANSPOSE ? 5'd31 :
                        request_two && requested_mode==UNPACK_SFU ? 5'd1 : 5'd3;
                    chunks_left<=requested_mode==TRANSPOSE ? panels : chunks;
                    read_step<=requested_mode==UNPACK_SFU ? 1 : line_pitch[ROW_BITS-1:0];
                    write_step<=requested_mode==UNPACK_SFU ? line_pitch[ROW_BITS-1:0] : 1;
                    read_base<=source[ROW_BITS-1:0]; write_base<=destination[ROW_BITS-1:0];
                    issued<=0; received<=0; column<=0;
                    if (PIPE_PACKED_SFU && requested_mode!=TRANSPOSE) begin
                        packed_read_count<=request_two && requested_mode==PACK_SFU ?
                            {1'b0,chunks,1'b0} : {chunks,2'b00};
                        packed_write_count<=request_two && requested_mode==UNPACK_SFU ?
                            {1'b0,chunks,1'b0} : {chunks,2'b00};
                        packed_issued<=0; packed_received<=0; packed_written<=0;
                        state<=MOVE_PACKED;
                    end else state<=READ_ROWS;
                end
            end
            READ_ROWS: begin
                if(rd_valid && rd_ready) begin issued<=issued+1'b1; rd_row<=rd_row+read_step; end
                if(rsp_valid) begin
                    received<=received+1'b1;
                    if(received==read_last) state<=WRITE_COLS;
                end
            end
            WRITE_COLS: if(wr_ready) begin
                if(column==write_last) begin
                    if(chunks_left==1) begin done<=1; state<=IDLE; end
                    else begin
                        chunks_left<=chunks_left-1'b1;
                        read_base<=next_read_base; rd_row<=next_read_base;
                        write_base<=next_write_base; wr_row<=next_write_base;
                        issued<=0; received<=0; column<=0; state<=READ_ROWS;
                    end
                end else begin column<=column+1'b1; wr_row<=wr_row+write_step; end
            end
            MOVE_PACKED: begin
                // Reserve each four-line slot until its last output commits.
                // Source and destination occupy distinct SRAM banks.
                if (rd_valid && rd_ready) begin
                    packed_issued<=packed_issued+1'b1;
                    if (packed_read_last) begin
                        read_base<=next_read_base;
                        rd_row<=next_read_base;
                    end else rd_row<=rd_row+read_step;
                end
                if (rsp_valid) packed_received<=packed_received+1'b1;
                if (wr_valid && wr_ready) begin
                    packed_written<=packed_written+1'b1;
                    if (packed_write_last) begin
                        write_base<=next_write_base;
                        wr_row<=next_write_base;
                        if (packed_written+16'd1==packed_write_count) begin
                            done<=1;
                            state<=IDLE;
                        end
                    end else wr_row<=wr_row+write_step;
                end
            end
            default: state<=IDLE;
        endcase
    end
    initial begin
        if (PACKED_SFU_ROWS != 2 && PACKED_SFU_ROWS != 4)
            $fatal(1,"Packed SFU requires two or four rows");
    end
endmodule
