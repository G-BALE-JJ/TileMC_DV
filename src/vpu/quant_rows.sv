// Per-token dynamic W8A8 quantization. Each row has its own FP32 scale;
// two 512-bit FP16 input lines produce one 512-bit INT8 output line.
module quant_rows #(parameter integer ROW_BITS=10) (
    input wire clk,rst_n,start,direct_operand,
    input wire [15:0] source,destination,scale_line,width,rows,
    output wire ready,rd_valid,wr_valid,
    output reg done,reject,
    output wire [1:0] rd_bank,wr_bank,
    output wire [ROW_BITS-1:0] rd_row,wr_row,
    input wire rd_ready,rsp_valid,wr_ready,
    input wire [511:0] rsp_data,
    output wire [511:0] wr_data,
    output wire format_valid, format_out_ready,
    output wire [511:0] format_data,
    output wire [31:0] format_scale,
    input wire format_ready, format_result_valid, format_error,
    input wire [255:0] format_result
);
    import quant_math_pkg::*;
    localparam [3:0] IDLE=0,WAIT_ROW=1,CONVERT=2,DRAIN=3,SAVE_SCALE=4,NEXT_ROW=5,WRITE_PACKED=6;
    reg [3:0] state;
    reg [15:0] scan_src,dst_cursor,scales_base,row_lines,offset,writes_left;
    reg [ROW_BITS:0] scan_issued,scan_received;
    reg [5:0] scan_row;
    reg [5:0] row_count;
    reg pad_scales;
    reg direct;
    wire single_operand = direct && row_count==1;
    reg [15:0] packed_read_col,packed_write_col,packed_cols;
    reg [4:0] packed_pair;
    reg pack_valid;
    reg [4:0] row;
    // In-order output pairs can retire several clocks after input row advances.
    reg [4:0] retire_row;
    wire stream_rows = direct && row_count==32;
    reg [14:0] maximum;
    reg [31:0] scale;
    reg [511:0] fp_line,scale_words,write_buffer;
    // Raw row-major format accepts a short token window whose individual
    // rows can be longer than the direct 32-token operand panel.
    localparam CACHE_BITS=ROW_BITS-2;
    (* ram_style="block" *) reg [511:0] row_cache[0:(2<<CACHE_BITS)-1];
    (* ram_style="block" *) reg [14:0] row_max[0:1];
    reg [255:0] partial;
    reg high_half;
    reg pending,failed;
    // One line per cycle. Keep cache write data and reduction valid in lockstep.
    wire [14:0] max_tree[1:63];
`ifdef QUANT_PIPE
    reg input_valid, scan_valid;
    reg [511:0] input_data,scan_data;
    reg [14:0] group_max[0:7];
    wire [511:0] max_data=input_data;
    always @(posedge clk) begin
        if(!rst_n || state==IDLE) begin
            input_valid<=0;
            scan_valid<=0;
        end else begin
            input_valid<=rsp_valid;
            scan_valid<=input_valid;
        end
        input_data<=rsp_data;
        scan_data<=input_data;
    end
    for(genvar g=0;g<8;g++) begin: max_groups
        always @(posedge clk)
            group_max[g]<=max_tree[16+2*g]>max_tree[17+2*g] ? max_tree[16+2*g] : max_tree[17+2*g];
        assign max_tree[8+g]=group_max[g];
    end
`else
    wire scan_valid=rsp_valid;
    wire [511:0] max_data=rsp_data,scan_data=rsp_data;
    for(genvar g=8;g<16;g++)
        assign max_tree[g]=max_tree[2*g]>max_tree[2*g+1] ? max_tree[2*g] : max_tree[2*g+1];
`endif
    for(genvar i=0;i<32;i++)
        assign max_tree[32+i]=max_data[16*i+:15];
    for(genvar node=16;node<32;node++)
        assign max_tree[node]=max_tree[2*node]>max_tree[2*node+1] ? max_tree[2*node] : max_tree[2*node+1];
    for(genvar node=1;node<8;node++)
        assign max_tree[node]=max_tree[2*node]>max_tree[2*node+1] ? max_tree[2*node] : max_tree[2*node+1];
    assign ready=rst_n && state==IDLE;
    assign rd_valid=state!=IDLE && scan_row<row_count && scan_row<{1'b0,row}+6'd2 && scan_issued<row_lines;
    assign rd_bank=scan_src[ROW_BITS+:2];
    assign rd_row=scan_src[ROW_BITS-1:0]+scan_issued[ROW_BITS-1:0];
    assign wr_valid=(!direct && pending) || state==SAVE_SCALE || (state==WRITE_PACKED && pack_valid);
    wire [15:0] write_address=state==SAVE_SCALE ? scales_base+(row[4] || pad_scales) :
        state==WRITE_PACKED ? dst_cursor+packed_write_col : dst_cursor;
    assign wr_bank=write_address[ROW_BITS+:2];
    assign wr_row=write_address[ROW_BITS-1:0];
    wire [511:0] packed_word;
    assign wr_data=state==SAVE_SCALE ? scale_words : state==WRITE_PACKED ? packed_word : write_buffer;
    assign format_valid=state==CONVERT;
    assign format_data=fp_line;
    assign format_scale=scale;
    wire drain_row_line=pending && (direct || wr_ready);
    assign format_out_ready=!pending || drain_row_line;
    localparam PACK_CACHE_BITS=ROW_BITS-6;
    wire [15:0] packed_word_addr=(row_lines>>1)-writes_left;
    wire [15:0] packed_read_addr=packed_read_col>>5;
    wire pack_load=state==WRITE_PACKED && (!pack_valid || wr_ready) && packed_read_col<packed_cols;
    // One write per bank: bank = retire_row XOR pair. On read use
    // token = bank XOR requested_pair. The registered pair only advances
    // when the read is accepted, including a final beat under backpressure.
    wire [511:0] bank_d,bank_q,unpacked;
    xor32_ram place_pairs(.a(write_buffer),.key(retire_row),.y(bank_d));
    xor32_ram place_tokens(.a(bank_q),.key(packed_pair),.y(unpacked));
    for(genvar bank=0;bank<32;bank++) begin: operand_pack
        localparam [4:0] ID=bank;
        (* ram_style="block" *) reg [15:0] words[0:(1<<(PACK_CACHE_BITS+5))-1];
        reg [15:0] data_q;
        wire [4:0] token=ID ^ packed_read_col[4:0];
        always @(posedge clk) begin
            if(drain_row_line && direct)
                words[{packed_word_addr[PACK_CACHE_BITS-1:0],retire_row}]<=bank_d[bank*16+:16];
            if(pack_load) data_q<=words[{packed_read_addr[PACK_CACHE_BITS-1:0],token}];
        end
        assign bank_q[bank*16+:16]=data_q;
        assign packed_word[16*bank+:16]=single_operand && bank!=0 ? 16'b0 : unpacked[16*bank+:16];
    end
    wire [14:0] scanned_max=max_tree[1]>maximum ? max_tree[1] : maximum;
    // Request the next row when the consumer moves. A scan completing
    // on this edge must forward the maximum to the very next WAIT_ROW.
    wire advance_row=state==NEXT_ROW || (state==CONVERT && format_ready &&
        offset+1==row_lines && stream_rows && row[3:0]!=15);
    wire max_addr=state==IDLE ? 1'b0 : row[0]^advance_row;
    wire max_we=rst_n && state!=IDLE && scan_valid && scan_received+1'b1==row_lines;
    reg [14:0] max_read,max_forward;
    reg max_collision;
    always @(posedge clk) begin
        max_read<=row_max[max_addr];
        max_collision<=max_we && scan_row[0]==max_addr;
        if(max_we)begin
            row_max[scan_row[0]]<=scanned_max;
            max_forward<=scanned_max;
        end
    end
    wire [31:0] row_scale=amax_scale({1'b0,max_collision ? max_forward : max_read});
    wire [CACHE_BITS-1:0] next_word=offset[CACHE_BITS-1:0]+1'b1;
    wire first_word=state==WAIT_ROW && scan_row>{1'b0,row};
    wire next_cache_word=state==CONVERT && format_ready && offset+1<row_lines;
    wire [CACHE_BITS:0] cache_addr={row[0],first_word ? {CACHE_BITS{1'b0}} : next_word};
    wire [16:0] capacity=17'd1<<ROW_BITS;
    wire [31:0] elements=rows*width;
    wire legal = rows!=0 && rows<=32 && (!direct_operand || ((rows==1 || rows==32) && width<=capacity)) &&
        width!=0 && width[5:0]==0 && (width>>5)<=(1<<CACHE_BITS) &&
        (source>>(ROW_BITS+2))==0 && (destination>>(ROW_BITS+2))==0 && (scale_line>>(ROW_BITS+2))==0 &&
        (direct_operand || source[ROW_BITS+:2]!=destination[ROW_BITS+:2]) &&
        scale_line[ROW_BITS+:2]!=source[ROW_BITS+:2] && scale_line[ROW_BITS+:2]!=destination[ROW_BITS+:2] &&
        {1'b0,source[ROW_BITS-1:0]}+(elements>>5)<=capacity &&
        {1'b0,destination[ROW_BITS-1:0]}+(direct_operand ? (width>>1) : (elements>>6))<=capacity &&
        ((!direct_operand && rows<=16) || !(&scale_line[ROW_BITS-1:0]));
    always @(posedge clk) begin
        done<=0; reject<=0;
        if(!rst_n) begin state<=IDLE;pending<=0;high_half<=0;pack_valid<=0;end
        else begin
            if(first_word || next_cache_word) fp_line<=row_cache[cache_addr];
            if(rd_valid && rd_ready) scan_issued<=scan_issued+1'b1;
            if(state!=IDLE && scan_valid) begin
                row_cache[{scan_row[0],scan_received[CACHE_BITS-1:0]}]<=scan_data;
                if(max_tree[1][14:10]==31) failed<=1;
                if(scan_received+1'b1==row_lines) begin

                    maximum<=0;
                    scan_received<=0;scan_issued<=0;
                    scan_row<=scan_row+1'b1;
                    scan_src<=scan_src+row_lines;
                end else begin
                    maximum<=scanned_max;
                    scan_received<=scan_received+1'b1;
                end
            end
            if(drain_row_line) begin
                pending<=0;
                if(direct && writes_left==1) begin
                    retire_row<=retire_row+1'b1;
                    writes_left<=row_lines>>1;
                end else writes_left<=writes_left-1'b1;
                if(!direct) dst_cursor<=dst_cursor+1'b1;
            end
            if(format_result_valid && format_out_ready) begin
                if(format_error) failed<=1;
                high_half<=!high_half;
                if(high_half) begin write_buffer<={format_result,partial}; pending<=1; end
                else partial<=format_result;
            end
            case(state)
                IDLE: if(start) begin
                    if(!legal) reject<=1;
                    else begin
                        scan_src<=source; dst_cursor<=destination; scales_base<=scale_line;
                        direct<=direct_operand;packed_read_col<=0;packed_write_col<=0;
                        packed_cols<=width>>1;pack_valid<=0;
                        row_count<=rows[5:0];pad_scales<=0;
                        scale_words<=direct_operand && rows==1 ? {16{32'h3f800000}} : 0;
                        row_lines<=width>>5; writes_left<=width>>6; row<=0; retire_row<=0; offset<=0;
                        scan_row<=0;scan_received<=0;scan_issued<=0;
                        maximum<=0; failed<=0; high_half<=0; state<=WAIT_ROW;
                    end
                end
                WAIT_ROW: if(scan_row>{1'b0,row}) begin
                    scale<=row_scale;
                    scale_words[32*row[3:0]+:32]<=row_scale;
                    state<=CONVERT;
                end
                CONVERT: if(format_ready) begin
                    offset<=offset+1'b1;
                    if(offset+1==row_lines) begin
                        // Save each 16-token scale line only after its last result retires.
                        if(stream_rows && row[3:0]!=15) begin
                            row<=row+1'b1;
                            offset<=0;
                            state<=WAIT_ROW;
                        end else state<=DRAIN;
                    end
                end
                DRAIN: if(drain_row_line && writes_left==1 && (!direct || retire_row==row))
                    state<=row[3:0]==15 || {1'b0,row}+6'd1==row_count ? SAVE_SCALE : NEXT_ROW;
                SAVE_SCALE: if(wr_ready) begin
                    // All lanes are dequantized. Padded tokens need a valid unit scale.
                    if(single_operand && !pad_scales) begin
                        pad_scales<=1;
                        scale_words<={16{32'h3f800000}};
                    end else state<=NEXT_ROW;
                end
                NEXT_ROW: if({1'b0,row}+6'd1==row_count) begin
                              if(direct && !failed) state<=WRITE_PACKED;
                              else begin done<=!failed; reject<=failed; state<=IDLE; end
                          end else begin
                              row<=row+1'b1;offset<=0;
                              writes_left<=row_lines>>1;state<=WAIT_ROW;
                          end
                WRITE_PACKED: begin
                    if(pack_load) begin
                        packed_pair<=packed_read_col[4:0];
                        packed_read_col<=packed_read_col+1'b1;
                        pack_valid<=1;
                    end else if(wr_ready) pack_valid<=0;
                    if(wr_valid && wr_ready) begin
                        packed_write_col<=packed_write_col+1'b1;
                        if(packed_write_col+1'b1==packed_cols) begin done<=1;state<=IDLE;end
                    end
                end
                default: state<=IDLE;
            endcase
        end
    end
    // synthesis translate_off
    always @(posedge clk) if(rst_n && state!=IDLE && stream_rows) begin
        if(drain_row_line && (retire_row>row || writes_left==0))
            $fatal(1,"Quant row retirement out of order");
        if(state==SAVE_SCALE && (retire_row!=row+5'd1 || high_half || pending))
            $fatal(1,"Incomplete quantization at scale boundary");
    end
    // synthesis translate_on
endmodule

module xor32_ram(input wire [511:0] a,input wire [4:0] key,output wire [511:0] y);
    wire [511:0] stage[0:5];
    assign stage[0]=a;
    for(genvar k=0;k<5;k++) begin: switches
        for(genvar j=0;j<32;j++) begin: lane
            assign stage[k+1][16*j+:16]=key[k] ?
                stage[k][16*(j^(1<<k))+:16] : stage[k][16*j+:16];
        end
    end
    assign y=stage[5];
endmodule
