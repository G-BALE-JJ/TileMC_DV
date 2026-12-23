`default_nettype none
// Serialized scalar memory front end; its four-stage arithmetic lane is
// independent of E203. Four-token TE packet layouts are explicit.
module format_engine #(
    parameter integer ADDR_W=18,parameter integer SPM_BYTES=132160,
    parameter integer DST_BYTES=129536,
    parameter integer ROW_INDEX=0,
    parameter integer NATIVE_ONLY=0,
    parameter integer PRODUCER_AMAX=0,
    parameter integer PARALLEL_DEQUANT_READ=0,
    parameter integer STREAM_DEQUANT_READ=0,
    parameter integer PIPELINED_DEQUANT=0,
    parameter integer PIPELINED_QUANT=0,
    parameter integer PIPELINED_STORE=0,
    parameter integer STREAM_QUANT_READ=0,
    parameter integer STREAM_QUANT_SCAN=0,
    parameter integer SRAM0_BYTES=608*64,
    parameter integer SRAM1_END=(608+360)*64
) (
    output wire [100:0] scalar_req,input wire [18:0] scalar_rsp,
    input wire clk,input wire rst_n,input wire start,
    input wire [1:0] mode,input wire dynamic_scale,
    input wire [1:0] src_layout,dst_layout,
    input wire strided,
    input wire parallel_row,
    input wire packed_split,
    input wire [15:0] source_stride,destination_stride,
    input wire [15:0] width,input wire [2:0] rows,
    input wire [2:0] row_index,
    input wire [ADDR_W-1:0] source,destination,row_scales,channel_scales,
    input wire producer_amax_requested,producer_amax_valid,
    input wire [14:0] producer_amax,
    output wire busy,output reg done,output reg error,
    output wire [4:0] debug_state,
    output reg req_valid,input wire req_ready,output reg req_write,
    output reg [ADDR_W-1:0] req_addr,output reg [31:0] req_wdata,output reg [3:0] req_wmask,
    input wire rsp_valid,input wire [31:0] rsp_data,
    output wire aux_valid,output wire [ADDR_W-1:0] aux_address,
    input wire aux_ready,aux_rsp_valid,input wire [31:0] aux_rsp_data,
    output wire store_valid,input wire store_ready,
    output wire [ADDR_W-1:0] store_address,
    output wire [31:0] store_data,output wire [3:0] store_mask
);
    import quant_math_pkg::*;
    localparam [4:0] IDLE=0,ROW_READ=1,ROW_WAIT=2,SCAN_READ=3,SCAN_WAIT=4,
        SCALE_WRITE=5,DATA_READ=6,DATA_WAIT=7,CHANNEL_READ=8,CHANNEL_WAIT=9,
        LANE_SEND=10,LANE_WAIT=11,DATA_WRITE=12,FINISH=13,
        BATCH_SEND=14,BATCH_DRAIN=15,BATCH_STORE_PREP=16,BATCH_STORE=17,
        SCALE_CALC=18, DUAL_READ=19, STREAM_READ=20, INITIALIZE=21, WAIT_STORE=22,
        SCAN_WORDS=23, ADDRESS=24;
    reg [4:0] after_address;
    reg [4:0] state;reg [1:0] mode_q;reg dynamic_q;
    assign debug_state=state;
    reg [1:0] src_layout_q,dst_layout_q;
    reg strided_q;
    reg parallel_row_q;
    reg packed_split_q;
    reg [15:0] source_stride_q,destination_stride_q;
    reg [15:0] width_q,column;reg [2:0] rows_q,row;
    reg [ADDR_W-1:0] src_q,dst_q,row_q,channel_q;
    reg producer_requested_q,producer_valid_q;
    reg [31:0] a_scale,b_scale,data_q;reg [15:0] maximum,result;
    reg [31:0] copy_word_data;
    reg source_word_valid;
    reg [31:0] source_word_data;
    reg [ADDR_W-1:0] source_word_address;
    // Six arithmetic stages can accept a new operand each cycle. Buffer a
    // bounded 16-element chunk so SRAM response latency does not drain them
    // after every scalar. Arrays are data-only and deliberately have no reset.
    localparam integer RESULT_AW=PIPELINED_STORE?5:4;
    reg [15:0] batch_first;
    reg [4:0] batch_count,load_index,send_index,receive_index,store_index,bad_index;
    reg dual_mode,data_issued,scale_issued,data_arrived,scale_arrived;
    reg stream_mode,quant_stream_mode;
    reg [4:0] raw_sent,raw_received,scales_sent,scales_received;
    reg result_buffer;
    reg writeback_buffer,writeback_busy;
    reg [4:0] writeback_index,writeback_limit;
    reg [ADDR_W-1:0] writeback_address;
    // Registered request addresses represent the SAME logical column/row as
    // the original combinational expressions. Counter lookahead is evaluated
    // on the existing accepting edge; request/response FSM cycles do not move.
    reg [31:0] source_byte, dest_byte;
    reg [ADDR_W-1:0] row_address_q, channel_address_q;
    wire dual_active=!NATIVE_ONLY && state==DUAL_READ;
    wire stream_active=state==STREAM_READ && stream_mode;
    wire quant_stream_active=state==STREAM_READ && quant_stream_mode;
    wire pipeline_stream=PIPELINED_DEQUANT && stream_mode;
    wire pipeline_store=PIPELINED_STORE && (quant_stream_mode ||
        (pipeline_stream && dst_layout_q==2'd0 && dst_q[1:0]==2'd0));
    wire start_store=pipeline_store && state==BATCH_STORE_PREP && !writeback_busy;
    wire store_pair=writeback_index+5'd1<writeback_limit;
    wire [4:0] writeback_step=store_pair?5'd2:5'd1;
    wire [RESULT_AW-1:0] store_first_index={writeback_buffer,writeback_index[3:0]};
    wire [RESULT_AW-1:0] store_second_index={writeback_buffer,writeback_index[3:0]+4'd1};
    wire [15:0] store_first_result, store_second_result;
    wire [15:0] quant_store_pack={store_pair?store_second_result[7:0]:8'd0,
                                 store_first_result[7:0]};
    wire [3:0] quant_store_mask=store_pair?4'b0011:4'b0001;
    assign store_valid=PIPELINED_STORE && writeback_busy;
    assign store_address=quant_stream_mode ? {writeback_address[ADDR_W-1:2],2'b0} : writeback_address;
    assign store_data=quant_stream_mode ?
        (writeback_address[1]?{quant_store_pack,16'd0}:{16'd0,quant_store_pack}) :
        {store_pair?store_second_result:16'd0,store_first_result};
    assign store_mask=quant_stream_mode ?
        (writeback_address[1]?quant_store_mask<<2:quant_store_mask) : (store_pair?4'b1111:4'b0011);
    wire pipeline_quant=PIPELINED_QUANT && mode_q==2'd1 && parallel_row_q && dst_layout_q[1];
    wire loading_quant=!NATIVE_ONLY && pipeline_quant && (state==DATA_READ || state==DATA_WAIT);
    wire [3:0] lane_source_index=quant_stream_mode ? {1'b0,send_index[3:1]} :
        pipeline_stream ? {send_index[2:0],send_index[3]} : send_index[3:0];
    wire [4:0] lane_destination_index=pipeline_stream ?
        {receive_index[4],receive_index[2:0],receive_index[3]} : receive_index;
    wire [RESULT_AW-1:0] lane_result_index={result_buffer,lane_destination_index[3:0]};
    // C responses arrive even columns first. The independent scale stream
    // is sequential, so issue each column as soon as both operands arrived.
    wire stream_can_send=send_index<raw_received &&
        {1'b0,lane_source_index}<scales_received;
    wire quant_stream_can_send=send_index<batch_count &&
        {2'b0,send_index[1],send_index[3:2]}<raw_received;
    wire lane_input_valid=(!NATIVE_ONLY && state==BATCH_SEND && send_index<batch_count) ||
        (stream_active && pipeline_stream && stream_can_send) ||
        (quant_stream_active && quant_stream_can_send) ||
        (loading_quant && send_index<load_index);
    wire lane_output_ready=(!NATIVE_ONLY && state==BATCH_SEND) || state==BATCH_DRAIN ||
        (stream_active && pipeline_stream) || quant_stream_active || loading_quant;
    wire dual_complete=dual_active && (data_arrived || rsp_valid) &&
        (scale_arrived || aux_rsp_valid);
    // Traverse the even columns then the odd columns. For banked C those
    // are two separate bank groups. Drain one group before changing banks
    // so that each port receives its responses in request order.
    wire stream_raw_issue=raw_sent<5'd16 &&
        (raw_sent!=5'd8 || raw_received==5'd8);
    wire quant_raw_issue=raw_sent<5'd8 &&
        (raw_sent!=5'd4 || raw_received==5'd4);
    wire [2:0] row_id=ROW_INDEX<0 ? row_index : ROW_INDEX[2:0];
`ifdef VPU_REGISTER_FORMAT_PAGES
    localparam bit USE_CHUNK_PAGES=NATIVE_ONLY && PIPELINED_STORE;
`else
    localparam bit USE_CHUNK_PAGES=1'b0;
`endif
    localparam integer PAGE_AW=ADDR_W-6;
    reg [ADDR_W-7:0] chunk_src_page,chunk_channel_page;
    wire [11:0] request_chunk=USE_CHUNK_PAGES ? 12'd0 : batch_first[15:4];
    wire [ADDR_W-7:0] active_src_page=
        USE_CHUNK_PAGES ? chunk_src_page : src_q[ADDR_W-1:6];
    wire [31:0] quant_source_bytes=
        {13'd0,request_chunk,raw_sent[1:0],raw_sent[2],row_id[1:0],2'b0};
    wire [ADDR_W-7:0] quant_source_page=active_src_page+quant_source_bytes[ADDR_W-1:6];
    wire [ADDR_W-1:0] quant_source={quant_source_page,quant_source_bytes[5:0]};
    wire stream_complete=(raw_received==5'd16 || (raw_received==5'd15 && rsp_valid)) &&
        (scales_received==5'd16 || (scales_received==5'd15 && aux_rsp_valid));
    // This stream only traverses aligned, full 16-column chunks. The
    // current word indices can replace the low bits directly.
    wire [15:0] raw_column={request_chunk,raw_sent[2:0],raw_sent[3]};
    wire [15:0] scale_column={request_chunk,scales_sent[3:0]};
    wire [5:0] raw_tile_index={src_layout_q[0],row_id[1:0],3'd0};
    wire [31:0] stream_source_index=
        {13'd0,raw_column[15:3],raw_tile_index[5],raw_column[2:0],raw_tile_index[4:3]};
    wire [31:0] stream_source_bytes=stream_source_index<<2;
    wire [31:0] stream_scale_bytes={16'd0,scale_column}<<2;
    wire [ADDR_W-7:0] stream_source_page=active_src_page+stream_source_bytes[ADDR_W-1:6];
    wire [ADDR_W-7:0] stream_scale_page=USE_CHUNK_PAGES ? chunk_channel_page :
        channel_q[ADDR_W-1:6]+stream_scale_bytes[ADDR_W-1:6];
    wire [ADDR_W-1:0] stream_source={stream_source_page,stream_source_bytes[5:0]};
    assign aux_valid=(dual_active && !scale_issued) || (stream_active && scales_sent<5'd16);
    assign aux_address=stream_active ? {stream_scale_page,stream_scale_bytes[5:0]} :
        channel_address_q;
    reg [15:0] column_next;
    reg [2:0] row_next;
    wire accepting_command=(state==IDLE)&&start;
    wire [2:0] logical_row_next=row_next+(parallel_row_q?row_id:3'd0);
    wire [2:0] layout_rows=parallel_row_q?3'd4:rows_q;
    // Commands accept rows=1 or rows=4 only. Invalid row counts finish
    // with error before issuing memory requests. Precompute the only
    // nontrivial row multiple on command acceptance, outside the response
    // -> next-address path. First-command coordinates are always (0,0).
    reg [17:0] three_width_q;
    reg [17:0] row_width_next;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)three_width_q<=18'd0;
        else if(accepting_command)
            three_width_q<={2'd0,width}+{1'd0,width,1'b0};
    end
    always @* begin
        case(row_next)
            3'd0:row_width_next=18'd0;
            3'd1:row_width_next={2'd0,width_q};
            3'd2:row_width_next={1'd0,width_q,1'b0};
            3'd3:row_width_next=three_width_q;
            default:row_width_next=18'd0;
        endcase
    end
    wire [31:0] wide_column={16'd0,column_next};
    wire [31:0] wide_row={29'd0,logical_row_next};
    function automatic [17:0] stride_multiple(input [2:0] r,input [15:0] stride);
        case(r)
            3'd0:stride_multiple=18'd0;
            3'd1:stride_multiple={2'd0,stride};
            3'd2:stride_multiple={1'd0,stride,1'b0};
            3'd3:stride_multiple={1'd0,stride,1'b0}+{2'd0,stride};
            default:stride_multiple=18'd0;
        endcase
    endfunction
    wire [17:0] logical_row_width=parallel_row_q?stride_multiple(logical_row_next,width_q):row_width_next;
    wire [17:0] source_row_width=strided_q?stride_multiple(logical_row_next,source_stride_q):logical_row_width;
    wire [17:0] destination_row_width=strided_q?stride_multiple(logical_row_next,destination_stride_q):logical_row_width;
    wire [31:0] source_linear={14'd0,source_row_width}+wide_column;
    wire [31:0] destination_linear={14'd0,destination_row_width}+wide_column;
    wire [31:0] source_split={14'd0,source_row_width}+(wide_column>>1)+
                         (column_next[0]?{17'd0,width_q[15:1]}:32'd0);
    wire [31:0] destination_split={14'd0,destination_row_width}+(wide_column>>1)+
                         (column_next[0]?{17'd0,width_q[15:1]}:32'd0);
    wire [31:0] index_tile=((wide_column>>2)<<4)+((wide_row>>1)<<3)+
                         ({30'd0,column_next[1:0]}<<1)+{31'd0,logical_row_next[0]};
    wire [31:0] index_packet4=((wide_column>>2)<<(layout_rows==3'd4 ? 4:2))+
                             (wide_row<<2)+{30'd0,column_next[1:0]};
    wire [31:0] index_packet2=((wide_column>>1)<<(layout_rows==3'd4 ? 3:1))+
                             (wide_row<<1)+{31'd0,column_next[0]};
    wire [31:0] split_column=(wide_column>>1)+(column_next[0]?{17'd0,width_q[15:1]}:32'd0);
    wire [31:0] index_packed_split=((split_column>>1)<<(layout_rows==3'd4 ? 3:1))+
                                 (wide_row<<1)+{31'd0,split_column[0]};
    // W4A8 uses two four-row format commands per eight-row TE tile.
    wire [31:0] native_a_index={12'd0,column_next[15:1],dst_layout_q[0],logical_row_next[1:0],column_next[0]};
    wire [31:0] native_c_index=
`ifdef VPU_W4_BANKED_C
        packed_split_q ?
            {13'd0,column_next[15:3],src_layout_q[0],column_next[2:0],logical_row_next[1:0]} :
`endif
        {13'd0,column_next[15:3],src_layout_q[0],logical_row_next[1:0],column_next[2:0]};
    wire [31:0] source_index_next=mode_q==2 && src_layout_q[1]?native_c_index:mode_q[1]?index_packet4:
        src_layout_q==1?source_linear:
        src_layout_q==2?(packed_split_q?index_packed_split:source_split):
        src_layout_q==3?index_tile:index_packet2;
    wire [31:0] destination_index_next=mode_q==1 && dst_layout_q[1]?native_a_index:mode_q==1?index_packet4:
        dst_layout_q==1?destination_linear:
        dst_layout_q==2?(packed_split_q?index_packed_split:destination_split):
        dst_layout_q==3?index_tile:index_packet2;
    // Native conversion streams have their own cursors. This address pair is for FP16 repack.
    wire [31:0] source_byte_next=NATIVE_ONLY ? src_q+(source_linear<<1) : src_q+(mode_q==2?(source_index_next<<2):mode_q==3?source_index_next:(source_index_next<<1));
    wire [31:0] dest_byte_next=NATIVE_ONLY ?
        dst_q+{13'd0,column_next[15:1],row_id[1:0],column_next[0],1'b0} : dst_q+(mode_q==1?destination_index_next:(destination_index_next<<1));
    wire [15:0] input_half=source_byte[1]?rsp_data[31:16]:rsp_data[15:0];
    wire [7:0] input_byte=rsp_data>>(source_byte[1:0]*8);
    wire [ADDR_W-1:0] aligned_source=source_byte[ADDR_W-1:0]&~{{(ADDR_W-2){1'b0}},2'b11};
    wire source_word_hit=source_word_valid && source_word_address==aligned_source;
    wire [15:0] cached_half=source_byte[1]?source_word_data[31:16]:source_word_data[15:0];
    wire [7:0] cached_byte=source_word_data>>(source_byte[1:0]*8);
    wire copy_pair=(mode_q==0)&&(src_layout_q<=1)&&(dst_layout_q<=1)&&
        !column[0]&&(source_byte[1:0]==0)&&(dest_byte[1:0]==0);
    wire native_int8_pair=mode_q==2'd1 && dst_layout_q[1] && !column[0] && !dest_byte[0];
    wire [4:0] store_step=(mode_q==1&&!dst_layout_q[1]&&column[1:0]==0&&dest_byte[1:0]==0&&store_index+5'd4<=bad_index)?5'd4:
        ((native_int8_pair || (mode_q!=1&&dst_layout_q<=1&&!column[0]&&dest_byte[1:0]==0)) &&
          store_index+5'd2<=bad_index)?5'd2:5'd1;
    wire [15:0] remaining_after_store=width_q-column-store_step;
    wire [4:0] next_batch_count=remaining_after_store<16 ?
        remaining_after_store[4:0] : 5'd16;
    wire scan_accept=(state==SCAN_READ&&source_word_hit)||(state==SCAN_WAIT&&rsp_valid);
    wire use_producer_amax = PRODUCER_AMAX && producer_requested_q;
    wire [15:0] scan_half_value=state==SCAN_READ?cached_half:input_half;
    wire lane_ready,lane_valid,lane_error;wire [15:0] lane_result;
    wire [31:0] elements=rows_q==3'd4 ? {14'd0,width_q,2'b00}:{16'd0,width_q};
    wire [31:0] source_span={14'd0,stride_multiple(rows_q==3'd4 ? 3'd3 : 3'd0,source_stride_q)}+{16'd0,width_q};
    wire [31:0] destination_span={14'd0,stride_multiple(rows_q==3'd4 ? 3'd3 : 3'd0,destination_stride_q)}+{16'd0,width_q};
    wire [31:0] input_bytes=NATIVE_ONLY ? (mode_q==2 ? elements<<3 : elements<<1) :
        strided_q&&(src_layout_q==1||src_layout_q==2)?source_span<<1:
        (mode_q==2 && src_layout_q[1])?(elements<<3):mode_q==2?(elements<<2):mode_q==3?elements:(elements<<1);
    wire [31:0] output_bytes=NATIVE_ONLY ? elements<<1 : strided_q&&(dst_layout_q==1||dst_layout_q==2)?destination_span<<1:
        (mode_q==1 && dst_layout_q[1])?(elements<<1):mode_q==1?elements:(elements<<1);
    wire [31:0] source_end=src_q+input_bytes,dest_end=dst_q+output_bytes;
    wire quant_source_single_group=src_q<SRAM0_BYTES ? source_end<=SRAM0_BYTES :
        src_q<SRAM1_END ? source_end<=SRAM1_END : source_end<=DST_BYTES;
    wire quant_stream_eligible=STREAM_QUANT_READ && PIPELINED_QUANT && PIPELINED_STORE &&
        mode_q==2'd1 && dynamic_q && parallel_row_q && src_layout_q==2'd0 && dst_layout_q[1] &&
        (use_producer_amax || STREAM_QUANT_SCAN) && width_q[3:0]==4'd0 &&
        src_q[5:0]==6'd0 && dst_q[5:0]==6'd0 && quant_source_single_group;
    wire dequant_stream_eligible=STREAM_DEQUANT_READ && mode_q==2'd2 && src_layout_q[1] &&
        parallel_row_q && packed_split_q && width_q[3:0]==4'd0 &&
        src_q[5:0]==6'd0 && channel_q[5:0]==6'd0 &&
        source_end<=DST_BYTES && channel_q>=DST_BYTES;
    wire native_command_ok=parallel_row_q && rows_q==3'd4 && !strided_q &&
        ((mode_q==2'd0 && src_layout_q==2'd1 && dst_layout_q==2'd0 && !packed_split_q) ||
         (quant_stream_eligible && !packed_split_q) ||
         (dequant_stream_eligible && PIPELINED_DEQUANT && PIPELINED_STORE &&
          dst_layout_q==2'd0 && dst_q[1:0]==2'd0));
    wire invalid_scan_pair=rsp_data[14:10]==5'd31 || rsp_data[30:26]==5'd31;
    if(USE_CHUNK_PAGES)begin:g_chunk_pages
        // An aligned 16-column panel uses 2 pages for FP16 activation
        // input or 8 for INT32 accumulators. Channel scales use 1 page.
        always @(posedge clk) begin
            if(accepting_command)begin
                chunk_src_page<=source[ADDR_W-1:6];
                chunk_channel_page<=channel_scales[ADDR_W-1:6];
            end else if(state==SCAN_WORDS && rsp_valid && !error &&
                        !invalid_scan_pair && raw_received==5'd7)begin
                if(batch_first+16'd16==width_q)
                    chunk_src_page<=src_q[ADDR_W-1:6];
                else
                    chunk_src_page<=chunk_src_page+PAGE_AW'(2);
            end else if(start_store)begin
                chunk_src_page<=chunk_src_page+PAGE_AW'(quant_stream_mode?2:8);
                chunk_channel_page<=chunk_channel_page+1'b1;
            end
        end
    end
    wire [14:0] scan_pair_maximum=rsp_data[14:0]>rsp_data[30:16] ?
        rsp_data[14:0] : rsp_data[30:16];
    wire [31:0] row_end=row_q+({29'd0,rows_q}<<2);
    wire [31:0] channel_end=channel_q+({16'd0,width_q}<<2);
    wire bounds_ok=(!NATIVE_ONLY || native_command_ok) && width_q!=0&&width_q[1:0]==0&&(rows_q==1||rows_q==4)&&
        source_end<=SPM_BYTES&&dest_end<=DST_BYTES&&
        !(src_q<dest_end&&dst_q<source_end)&&
        (mode_q==0||(row_end<=SPM_BYTES&&
         !(row_q<dest_end&&dst_q<row_end)&&!(row_q<source_end&&src_q<row_end)))&&
        (mode_q!=2||(channel_end<=SPM_BYTES&&!(channel_q<dest_end&&dst_q<channel_end)))&&
        (!dynamic_q||mode_q==1)&&
        (!mode_q[1]||src_layout_q==0||(mode_q==2&&src_layout_q[1]&&rows_q==4&&width_q[2:0]==0))&&
        (mode_q!=1||dst_layout_q==0||(dst_layout_q[1]&&rows_q==4))&&
        ((src_layout_q!=3&&dst_layout_q!=3)||rows_q==4)&&
        (!strided_q || (mode_q==0 && source_stride_q>=width_q && destination_stride_q>=width_q) ||
         (mode_q==2 && src_layout_q==0 && dst_layout_q==1 && parallel_row_q &&
          rows_q==4 && !packed_split_q && destination_stride_q>=width_q))&&
        (!parallel_row_q||rows_q==3'd4)&&
        (!use_producer_amax || (producer_valid_q && mode_q==2'd1 && dynamic_q && parallel_row_q)) &&
        (!packed_split_q||(mode_q==0&&!strided_q)
`ifdef VPU_W4_BANKED_C
         ||(mode_q==2 && src_layout_q[1] && parallel_row_q && !strided_q)
`endif
        );
    // Form a successor unconditionally in read states. The hit or response
    // controls the enable, not a chain of layout and bank calculations.
    // SCALE_CALC rebases column zero after the last scan element.
    logic address_enable;
    always @* begin
        row_next=row;
        column_next=column;
        address_enable=state!=IDLE && state!=BATCH_STORE && state!=DATA_WRITE;
        case(state)
            SCAN_READ,SCAN_WAIT:begin
                column_next=column+16'd1;
                address_enable=!NATIVE_ONLY && scan_accept;
            end
            DATA_READ,DATA_WAIT:begin
                column_next=column+16'd1;
                address_enable=!NATIVE_ONLY && mode_q!=0 && mode_q!=2 &&
                    load_index!=batch_count-5'd1 && (state==DATA_READ ? source_word_hit : rsp_valid);
            end
            CHANNEL_WAIT,DUAL_READ:begin
                column_next=column+16'd1;
                address_enable=load_index!=batch_count-5'd1 &&
                    (state==DUAL_READ ? dual_complete : (!NATIVE_ONLY && rsp_valid));
            end
            BATCH_STORE_PREP:if(!NATIVE_ONLY)column_next=batch_first;
            default:;
        endcase
    end
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin source_byte<=0;dest_byte<=0;row_address_q<=0;channel_address_q<=0;end
        // Initialize from captured command fields before issuing any request.
        else if(address_enable)begin
            source_byte<=source_byte_next;
            dest_byte<=dest_byte_next;
            row_address_q<=row_q+logical_row_next*4;
            channel_address_q<=channel_q+column_next*4;
        end
    end
    // Each 16-entry scratch array has one synchronous write port.
    wire cached_element = state==DATA_READ && source_word_hit;
    wire returned_element = state==DATA_WAIT && rsp_valid;
    wire [31:0] load_word = cached_element ? source_word_data : rsp_data;
    wire [15:0] load_half = source_byte[1] ? load_word[31:16] : load_word[15:0];
    wire [7:0] load_byte = source_byte[0] ? load_half[15:8] : load_half[7:0];
    // Look ahead one issue. Non-stream batches restart at slot zero.
    wire [3:0] send_next=(state==BATCH_SEND || pipeline_quant || pipeline_stream || quant_stream_mode)
        ? send_index[3:0]+(lane_input_valid && lane_ready) : 4'd0;
    wire [3:0] fetch_index=quant_stream_mode ? {1'b0,send_next[3:1]} :
        pipeline_stream ? {send_next[2:0],send_next[3]} : send_next;
    wire data_we=rst_n && (((quant_stream_active || stream_active) && rsp_valid) ||
        (!NATIVE_ONLY && mode_q!=0 && (cached_element || returned_element || (dual_active && rsp_valid))));
    wire [3:0] data_slot=quant_stream_active ? {1'b0,raw_received[1:0],raw_received[2]} :
        stream_active ? {raw_received[2:0],raw_received[3]} : load_index[3:0];
    wire [31:0] data_value=quant_stream_active || stream_active || dual_active ? rsp_data :
        mode_q==2 ? load_word : mode_q==3 ? {24'b0,load_byte} : {16'b0,load_half};
    wire channel_we=rst_n && ((stream_active && aux_rsp_valid) ||
        (!NATIVE_ONLY && ((state==CHANNEL_WAIT && rsp_valid) || (dual_active && aux_rsp_valid))));
    wire [31:0] lane_word,lane_channel;
    batch_ram #(.AW(4),.W(32)) data_ram(.clk,.we(data_we),.wa(data_slot),.din(data_value),.ra(fetch_index),.q(lane_word));
    batch_ram #(.AW(4),.W(32)) channel_ram(.clk,.we(channel_we),
       .wa(stream_active ? scales_received[3:0] : load_index[3:0]),
       .din(state==CHANNEL_WAIT ? rsp_data : aux_rsp_data),.ra(fetch_index),.q(lane_channel));
    // The dequantizer can gather its next chunk while this port writes the
    // previous chunk. Each bank remains owned until the last accepted write.
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin
            writeback_busy<=1'b0;writeback_buffer<=1'b0;
            writeback_index<=0;writeback_limit<=0;writeback_address<=0;
        end else if(start_store)begin
            writeback_busy<=bad_index!=0;
            writeback_buffer<=result_buffer;
            writeback_index<=0;writeback_limit<=bad_index;
            writeback_address<=dst_q+({{(ADDR_W-16){1'b0}},batch_first}<<3)+
                (quant_stream_mode ? {dst_layout_q[0],row_id[1:0],1'b0} : {row_id,2'b0});
        end else if(store_valid && store_ready)begin
            if(writeback_index+writeback_step==writeback_limit)writeback_busy<=1'b0;
            else begin
                writeback_index<=writeback_index+writeback_step;
                writeback_address<=writeback_address+16;
            end
        end
    end

    // Four interleaved banks supply the largest possible store. For a
    // nonzero starting offset the wrapped banks read the following group.
    wire [3:0] stream_head=writeback_index[3:0]+((store_valid && store_ready)?writeback_step[3:0]:4'd0);
    wire [3:0] batch_head=state==BATCH_STORE_PREP ? 0 :
        store_index[3:0]+((state==BATCH_STORE && req_ready)?store_step[3:0]:4'd0);
    wire [RESULT_AW-1:0] next_head=start_store ? {result_buffer,4'd0} :
        writeback_busy ? {writeback_buffer,stream_head} : {1'b0,batch_head};
    reg [1:0] offset_q;
    always @(posedge clk) offset_q<=next_head[1:0];
    wire [15:0] bank_data[0:3];
    for(genvar k=0;k<4;k++)begin: results

        wire [1:0] group_id=next_head[3:2]+(next_head[1:0]>k);
        wire [RESULT_AW-3:0] addr;
        if(RESULT_AW==5)assign addr={next_head[4],group_id};
        else assign addr=group_id;
        batch_ram #(.AW(RESULT_AW-2),.W(16)) result_ram(.clk,
          .we(rst_n && lane_output_ready && lane_valid && lane_result_index[1:0]==k),
          .wa(lane_result_index[RESULT_AW-1:2]),.din(lane_result),.ra(addr),.q(bank_data[k]));
    end
    assign store_first_result=bank_data[offset_q];
    assign store_second_result=bank_data[offset_q+2'd1];
    wire [15:0] store_third=bank_data[offset_q+2'd2],store_fourth=bank_data[offset_q+2'd3];
    wire [15:0] first_word=state==BATCH_STORE ? store_first_result : result;
    assign busy=state!=IDLE;
    wire [31:0] lane_data=quant_stream_mode ?
        {16'd0,send_index[0]?lane_word[31:16]:lane_word[15:0]} : lane_word;
    // Scalar layout conversion keeps its address generator. The one
    // outstanding instruction owns VPU 0, lane 0 until its last result.
    assign scalar_req={busy,lane_input_valid,lane_output_ready,mode_q,lane_data,
                       a_scale,mode_q==2 ? lane_channel : 32'h3f800000};
    assign {lane_ready,lane_valid,lane_error,lane_result}=scalar_rsp;
    always @* begin
        req_valid=1'b0;req_write=1'b0;req_addr={ADDR_W{1'b0}};req_wdata=32'd0;req_wmask=4'd0;
        case(state)
            ROW_READ:begin req_valid=1'b1;req_addr=row_address_q;end
            SCAN_READ,DATA_READ:begin req_valid=!source_word_hit;req_addr=aligned_source;end
            CHANNEL_READ:begin req_valid=1'b1;req_addr=channel_address_q;end
            DUAL_READ:begin req_valid=!data_issued;req_addr=aligned_source;end
            STREAM_READ:begin
                req_valid=quant_stream_mode ? quant_raw_issue : stream_raw_issue;
                req_addr=quant_stream_mode ? quant_source : stream_source;
            end
            SCAN_WORDS:begin req_valid=!error && quant_raw_issue;req_addr=quant_source;end
            SCALE_WRITE:begin req_valid=1'b1;req_write=1'b1;req_addr=row_address_q;req_wdata=a_scale;req_wmask=4'hf;end
            DATA_WRITE,BATCH_STORE:begin
                req_valid=1'b1;req_write=1'b1;req_addr=dest_byte[ADDR_W-1:0]&~{{(ADDR_W-2){1'b0}},2'b11};
                req_wdata={16'd0,first_word}<<(dest_byte[1:0]*8);
                req_wmask=(mode_q==1?4'b0001:4'b0011)<<dest_byte[1:0];
                if(state==DATA_WRITE&&copy_pair)begin req_wdata=copy_word_data;req_wmask=4'hf;end
                if(state==BATCH_STORE&&store_step==5'd2)begin
                    if(mode_q==2'd1)begin
                        req_wdata={16'd0,store_second_result[7:0],first_word[7:0]}
                            <<(dest_byte[1:0]*8);
                        req_wmask=4'b0011<<dest_byte[1:0];
                    end else begin
                        req_wdata={store_second_result,first_word};
                        req_wmask=4'hf;
                    end
                end
                if(state==BATCH_STORE&&store_step==5'd4)begin
                    req_wdata={store_fourth[7:0],store_third[7:0],
                               store_second_result[7:0],first_word[7:0]};req_wmask=4'hf;
                end
            end
            default:begin end
        endcase
    end
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin
            state<=IDLE;done<=0;error<=0;mode_q<=0;dynamic_q<=0;src_layout_q<=0;dst_layout_q<=0;width_q<=0;column<=0;rows_q<=0;row<=0;
            strided_q<=1'b0;source_stride_q<=16'd0;destination_stride_q<=16'd0;
            parallel_row_q<=1'b0;
            packed_split_q<=1'b0;
            producer_requested_q<=0;producer_valid_q<=0;
            src_q<=0;dst_q<=0;row_q<=0;channel_q<=0;a_scale<=32'h3f800000;b_scale<=32'h3f800000;data_q<=0;maximum<=0;result<=0;
            source_word_valid<=1'b0;source_word_data<=32'd0;source_word_address<={ADDR_W{1'b0}};
            copy_word_data<=32'd0;
            batch_first<=16'd0;batch_count<=5'd0;load_index<=5'd0;send_index<=5'd0;
            receive_index<=5'd0;store_index<=5'd0;bad_index<=5'd0;
            result_buffer<=1'b0;
            dual_mode<=1'b0; data_issued<=1'b0; scale_issued<=1'b0;
            data_arrived<=1'b0; scale_arrived<=1'b0;
            stream_mode<=1'b0; quant_stream_mode<=1'b0; raw_sent<=5'd0; raw_received<=5'd0;
            scales_sent<=5'd0; scales_received<=5'd0;
        end else begin
            done<=1'b0;
            if(!NATIVE_ONLY && scan_accept)begin
                if(scan_half_value[14:10]==31)begin error<=1'b1;state<=FINISH;end
                else begin
                    if(scan_half_value[14:0]>maximum)maximum<=scan_half_value[14:0];
                    if(column==width_q-1)begin
                        // maximum is updated on this edge. Compute its scale
                        // on the next edge to cut the SRAM-to-divide path.
                        column<=0;state<=SCALE_CALC;
                    end else begin column<=column+1'b1;state<=SCAN_READ;end
                end
            end
            if(lane_output_ready&&lane_valid)begin
                if(lane_error && lane_destination_index<bad_index)bad_index<=lane_destination_index;
                receive_index<=receive_index+5'd1;
            end
            if(loading_quant && lane_input_valid && lane_ready)send_index<=send_index+5'd1;
            case(state)
                IDLE:if(start)begin
                    raw_sent<=5'd0; raw_received<=5'd0; scales_sent<=5'd0; scales_received<=5'd0;
                    data_issued<=1'b0; scale_issued<=1'b0;
                    data_arrived<=1'b0; scale_arrived<=1'b0;
                    source_word_valid<=1'b0;
                    batch_first<=16'd0;batch_count<=width<16?width[4:0]:5'd16;
                    load_index<=5'd0;send_index<=5'd0;receive_index<=5'd0;
                    bad_index<=width<16?width[4:0]:5'd16;
                    result_buffer<=1'b0;
                    error<=0;mode_q<=mode;dynamic_q<=dynamic_scale;width_q<=width;rows_q<=rows;
                    parallel_row_q<=parallel_row;
                    packed_split_q<=packed_split;
                    src_layout_q<=src_layout;dst_layout_q<=dst_layout;
                    strided_q<=strided;source_stride_q<=source_stride;destination_stride_q<=destination_stride;
                    src_q<=source;dst_q<=destination;row_q<=row_scales;channel_q<=channel_scales;
                    column<=0;row<=0;
                    producer_requested_q<=producer_amax_requested;
                    producer_valid_q<=producer_amax_valid;
                    maximum<=PRODUCER_AMAX && producer_amax_requested ? {1'b0,producer_amax} : 16'd0;
                    a_scale<=32'h3f800000;b_scale<=32'h3f800000;
                    state<=INITIALIZE;
                end
                INITIALIZE:begin
                    // The native C tile and FP32 scales use separate banks.
                    // Aliasing layouts continue to use ordered reads.
                    dual_mode<=!NATIVE_ONLY && PARALLEL_DEQUANT_READ && mode_q==2'd2 && src_layout_q[1] &&
                        parallel_row_q && source_end<=DST_BYTES && channel_q>=DST_BYTES;
                    stream_mode<=dequant_stream_eligible;
                    // Each parity subgroup has a fixed physical bank. Drain
                    // it before the next subgroup can change the port's tag.
                    quant_stream_mode<=quant_stream_eligible;
                    if(parallel_row_q)rows_q<=3'd1;
                    error<=!bounds_ok;
                    state<=!bounds_ok?FINISH:mode_q==0?DATA_READ:use_producer_amax?SCALE_CALC:
                        (NATIVE_ONLY ? mode_q==2'd1 : quant_stream_eligible)?SCAN_WORDS:dynamic_q?SCAN_READ:ROW_READ;
                end
                ROW_READ:if(req_ready)state<=ROW_WAIT;
                ROW_WAIT:if(rsp_valid)begin
                    a_scale<=rsp_data;
                    state<=(NATIVE_ONLY || stream_mode)?STREAM_READ:dual_mode?DUAL_READ:DATA_READ;
                end
                SCAN_READ:if(!source_word_hit&&req_ready)state<=SCAN_WAIT;
                SCAN_WAIT:if(rsp_valid)begin
                    source_word_valid<=1'b1;source_word_data<=rsp_data;source_word_address<=aligned_source;
                end
                SCAN_WORDS:begin
                    if(req_valid && req_ready)raw_sent<=raw_sent+5'd1;
                    if(rsp_valid)raw_received<=raw_received+5'd1;
                    if(error)begin
                        // Finish only after every accepted read returned.
                        if(raw_received==raw_sent)state<=FINISH;
                    end else if(rsp_valid)begin
                        if(invalid_scan_pair)error<=1'b1;
                        else begin
                            if(scan_pair_maximum>maximum[14:0])maximum<={1'b0,scan_pair_maximum};
                            if(raw_received==5'd7)begin
                                raw_sent<=0;raw_received<=0;
                                if(batch_first+16'd16==width_q)begin
                                    batch_first<=0;
                                    state<=SCALE_CALC;
                                end else batch_first<=batch_first+16'd16;
                            end
                        end
                    end
                end
                SCALE_CALC:begin a_scale<=amax_scale(maximum);state<=SCALE_WRITE;end
                SCALE_WRITE:if(req_ready)state<=(NATIVE_ONLY || quant_stream_mode)?STREAM_READ:DATA_READ;
                DATA_READ:if(source_word_hit)begin
                    copy_word_data<=source_word_data;
                    data_q<=mode_q==2?source_word_data:mode_q==3?{24'd0,cached_byte}:{16'd0,cached_half};
                    if(NATIVE_ONLY || mode_q==0)begin result<=cached_half;state<=DATA_WRITE;end
                    else begin

                        if(mode_q==2)state<=CHANNEL_READ;
                        else if(load_index==batch_count-5'd1)begin
                            state<=BATCH_SEND;
                            if(!pipeline_quant)begin send_index<=5'd0;receive_index<=5'd0;bad_index<=batch_count;end
                        end else begin load_index<=load_index+5'd1;column<=column+16'd1;state<=DATA_READ;end
                    end
                end else if(req_ready)state<=DATA_WAIT;
                DATA_WAIT:if(rsp_valid)begin
                    copy_word_data<=rsp_data;
                    source_word_valid<=1'b1;source_word_data<=rsp_data;source_word_address<=aligned_source;
                    data_q<=mode_q==2?rsp_data:mode_q==3?{24'd0,input_byte}:{16'd0,input_half};
                    // Pure FP16 layout copies preserve every bit, including
                    // signed zero and NaN payloads; no arithmetic lane needed.
                    if(NATIVE_ONLY || mode_q==0)begin result<=input_half;state<=DATA_WRITE;end
                    else begin

                        if(mode_q==2)state<=CHANNEL_READ;
                        else if(load_index==batch_count-5'd1)begin
                            state<=BATCH_SEND;
                            if(!pipeline_quant)begin send_index<=5'd0;receive_index<=5'd0;bad_index<=batch_count;end
                        end else begin load_index<=load_index+5'd1;column<=column+16'd1;state<=DATA_READ;end
                    end
                end
                CHANNEL_READ:if(req_ready)state<=CHANNEL_WAIT;
                CHANNEL_WAIT:if(rsp_valid)begin

                    if(load_index==batch_count-5'd1)begin
                        state<=BATCH_SEND;send_index<=5'd0;receive_index<=5'd0;bad_index<=batch_count;
                    end else begin load_index<=load_index+5'd1;column<=column+16'd1;state<=DATA_READ;end
                end
                DUAL_READ:begin
                    if(dual_complete)begin
                        data_issued<=1'b0; scale_issued<=1'b0;
                        data_arrived<=1'b0; scale_arrived<=1'b0;
                        if(load_index==batch_count-5'd1)begin
                            state<=BATCH_SEND;send_index<=5'd0;receive_index<=5'd0;bad_index<=batch_count;
                        end else begin
                            load_index<=load_index+5'd1;
                            column<=column+16'd1;
                        end
                    end else begin
                        if(req_valid && req_ready)data_issued<=1'b1;
                        if(aux_valid && aux_ready)scale_issued<=1'b1;
                        if(rsp_valid)data_arrived<=1'b1;
                        if(aux_rsp_valid)scale_arrived<=1'b1;
                    end
                end
                STREAM_READ:begin
                    if((pipeline_stream || quant_stream_mode) && lane_input_valid && lane_ready &&
                       send_index==batch_count-5'd1)begin
                        raw_sent<=5'd0;raw_received<=5'd0;scales_sent<=5'd0;scales_received<=5'd0;
                        send_index<=send_index+5'd1;
                        state<=BATCH_DRAIN;
                    end else if(!NATIVE_ONLY && !pipeline_stream && !quant_stream_mode && stream_complete)begin
                        raw_sent<=5'd0; raw_received<=5'd0; scales_sent<=5'd0; scales_received<=5'd0;
                        send_index<=5'd0; receive_index<=5'd0; bad_index<=batch_count;
                        state<=BATCH_SEND;
                    end else begin
                        if((pipeline_stream || quant_stream_mode) && lane_input_valid && lane_ready)
                            send_index<=send_index+5'd1;
                        if(req_valid && req_ready)raw_sent<=raw_sent+5'd1;
                        if(aux_valid && aux_ready)scales_sent<=scales_sent+5'd1;
                        if(rsp_valid)raw_received<=raw_received+5'd1;
                        if(aux_rsp_valid)scales_received<=scales_received+5'd1;
                    end
                end
                BATCH_SEND:if(lane_ready)begin
                    send_index<=send_index+5'd1;
                    if(send_index==batch_count-5'd1)state<=BATCH_DRAIN;
                end
                BATCH_DRAIN:if(lane_valid&&receive_index==batch_count-5'd1)state<=BATCH_STORE_PREP;
                BATCH_STORE_PREP:begin
                    if(NATIVE_ONLY || pipeline_store)begin
                        if(start_store)begin
                            if(bad_index<batch_count || batch_first+16'd16==width_q)begin
                                error<=bad_index<batch_count;
                                state<=WAIT_STORE;
                            end else begin
                                batch_first<=batch_first+16'd16;
                                send_index<=0;receive_index<=0;bad_index<=5'd16;
                                result_buffer<=!result_buffer;
                                state<=STREAM_READ;
                            end
                        end
                    end else begin
                        column<=batch_first;store_index<=5'd0;
                        if(bad_index==5'd0)begin error<=1'b1;state<=FINISH;end
                        else state<=BATCH_STORE;
                    end
                end
                WAIT_STORE:if(!writeback_busy)state<=FINISH;
                BATCH_STORE:if(!NATIVE_ONLY && req_ready)begin
                    state<=ADDRESS; after_address<=BATCH_STORE;
                    if(store_index+store_step==bad_index&&bad_index<batch_count)begin error<=1'b1;after_address<=FINISH;end
                    else if(store_index+store_step==batch_count)begin
                        load_index<=5'd0;
                        if(column+store_step==width_q)begin
                            column<=16'd0;batch_first<=16'd0;maximum<=16'd0;
                            batch_count<=width_q<16?width_q[4:0]:5'd16;
                            if(row==rows_q-3'd1)after_address<=FINISH;
                            else begin row<=row+3'd1;after_address<=dynamic_q?SCAN_READ:ROW_READ;end
                        end else begin
                            column<=column+store_step;batch_first<=column+store_step;
                            batch_count<=next_batch_count;
                            if(pipeline_stream || pipeline_quant)begin
                                send_index<=5'd0;receive_index<=5'd0;bad_index<=next_batch_count;
                            end
                            after_address<=(NATIVE_ONLY || stream_mode)?STREAM_READ:dual_mode?DUAL_READ:DATA_READ;
                        end
                    end else begin
                        column<=column+store_step;store_index<=store_index+store_step;
                        
                    end
                end
                LANE_SEND:if(lane_ready)state<=LANE_WAIT;
                LANE_WAIT:if(lane_valid)begin
                    result<=lane_result;
                    if(lane_error)begin error<=1'b1;state<=FINISH;end else state<=DATA_WRITE;
                end
                DATA_WRITE:if(req_ready)begin
                    state<=ADDRESS; after_address<=BATCH_STORE;
                    if(column+(copy_pair?16'd2:16'd1)==width_q)begin
                        column<=0;maximum<=0;
                        if(NATIVE_ONLY || row==rows_q-1)after_address<=FINISH;
                        else begin row<=row+1'b1;after_address<=mode_q==0?DATA_READ:dynamic_q?SCAN_READ:ROW_READ;end
                    end else begin column<=column+(copy_pair?16'd2:16'd1);after_address<=DATA_READ;end
                end
                ADDRESS:state<=after_address;
                FINISH:begin done<=1'b1;state<=IDLE;end
                default:begin error<=1'b1;state<=FINISH;end
            endcase
        end
    end
`ifndef SYNTHESIS
    always @(posedge clk)if(rst_n)begin
        if((stream_active || quant_stream_active) && batch_first[3:0]!=4'd0)
            $fatal(1,"Unaligned VPU stream chunk");
        if(state==INITIALIZE&&!bounds_ok)$display("FORMAT_REJECT_BOUNDS mode=%0d width=%0d rows=%0d src=%h dst=%h gamma=%h beta=%h",mode_q,width_q,rows_q,src_q,dst_q,row_q,channel_q);
        if(state==SCAN_WAIT&&rsp_valid&&input_half[14:10]==31)$display("FORMAT_NONFINITE_INPUT row=%0d col=%0d addr=%h half=%h",row,column,source_byte,input_half);
        if(state==LANE_WAIT&&lane_valid&&lane_error)$display("FORMAT_BAD_OPERAND mode=%0d row=%0d col=%0d data=%h scale=%h channel=%h",mode_q,row,column,data_q,a_scale,b_scale);
    end
`endif
endmodule

// Four row lanes share the existing 32-bit SRAM request port. Independent
// outstanding reads hide SRAM latency without widening the memory interface.
// Legacy commands execute exclusively in lane zero, retaining error prefixes.
module format_frontend #(
    parameter integer ADDR_W=18, SPM_BYTES=132160, DST_BYTES=129536,
    parameter integer UNITS=1
) (
    input wire clk,rst_n,start,
    input wire [1:0] mode,src_layout,dst_layout,
    input wire dynamic_scale,strided,parallel_row,packed_split,
    input wire [15:0] source_stride,destination_stride,width,
    input wire [2:0] rows,
    input wire [ADDR_W-1:0] source,destination,row_scales,channel_scales,
    output wire busy,done,error,
    output wire req_valid,req_write,
    input wire req_ready,
    output wire [ADDR_W-1:0] req_addr,
    output wire [31:0] req_wdata,
    output wire [3:0] req_wmask,
    input wire rsp_valid,
    input wire [31:0] rsp_data
);
    wire [4:0] state;
    generate if(UNITS==1) begin:g_serial
        format_engine #(.ADDR_W(ADDR_W),.SPM_BYTES(SPM_BYTES),.DST_BYTES(DST_BYTES)) u_core(
            .clk(clk),.rst_n(rst_n),.start(start),.mode(mode),.dynamic_scale(dynamic_scale),
            .src_layout(src_layout),.dst_layout(dst_layout),.strided(strided),.parallel_row(1'b0),
            .packed_split(packed_split),
            .source_stride(source_stride),.destination_stride(destination_stride),
            .width(width),.rows(parallel_row?3'd0:rows),.source(source),.destination(destination),
            .row_scales(row_scales),.channel_scales(channel_scales),.busy(busy),.done(done),.error(error),
            .req_valid(req_valid),.req_ready(req_ready),.req_write(req_write),.req_addr(req_addr),
            .req_wdata(req_wdata),.req_wmask(req_wmask),.rsp_valid(rsp_valid),.rsp_data(rsp_data),.debug_state(state));
    end else if(UNITS==4) begin:g_parallel
        wire [3:0] lane_valid,lane_write,lane_ready,lane_done,lane_error;
        wire [4*ADDR_W-1:0] lane_addr;
        wire [127:0] lane_data;
        wire [15:0] lane_mask;
        reg active,done_q,error_q;
        reg [3:0] active_mask,done_seen;
        reg [1:0] priority_q,selected,held_owner;
        reg held,found;
        reg [1:0] read_owners[0:3];
        reg [1:0] read_head,read_tail;
        reg [2:0] read_count;
        integer offset,candidate;
        wire accepted=req_valid&&req_ready;
        wire read_accepted=accepted&&!req_write;
        wire response_accepted=rsp_valid&&(read_count!=0);
        assign busy=active;
        assign done=done_q;
        assign error=error_q;
        always @* begin
            selected=held_owner;
            found=held;
            if(!held)begin
                for(offset=0;offset<4;offset=offset+1)begin
                    candidate=(priority_q+offset)&3;
                    if(!found && lane_valid[candidate])begin
                        selected=candidate[1:0];
                        found=1'b1;
                    end
                end
            end
        end
        assign req_valid=found;
        assign req_write=lane_write[selected];
        assign req_addr=lane_addr[selected*ADDR_W+:ADDR_W];
        assign req_wdata=lane_data[selected*32+:32];
        assign req_wmask=lane_mask[selected*4+:4];
        for(genvar u=0;u<4;u=u+1)begin:g_row
            wire [4:0] lane_state;
            if(u==0)assign state=lane_state;
            assign lane_ready[u]=found && selected==u && req_ready;
            format_engine #(.ADDR_W(ADDR_W),.SPM_BYTES(SPM_BYTES),.DST_BYTES(DST_BYTES),.ROW_INDEX(u)) u_core(
                .clk(clk),.rst_n(rst_n),.start(start&&!active&&(u==0||parallel_row)),
                .row_index(3'd0),
                .mode(mode),.dynamic_scale(dynamic_scale),.src_layout(src_layout),.dst_layout(dst_layout),
                .strided(strided),.parallel_row(parallel_row),
                .packed_split(packed_split),
                .source_stride(source_stride),.destination_stride(destination_stride),.width(width),.rows(rows),
                .source(source),.destination(destination),.row_scales(row_scales),.channel_scales(channel_scales),
                .busy(),.done(lane_done[u]),.error(lane_error[u]),.debug_state(lane_state),
                .req_valid(lane_valid[u]),.req_ready(lane_ready[u]),.req_write(lane_write[u]),
                .req_addr(lane_addr[u*ADDR_W+:ADDR_W]),.req_wdata(lane_data[u*32+:32]),.req_wmask(lane_mask[u*4+:4]),
                .rsp_valid(response_accepted&&read_owners[read_head]==u),.rsp_data(rsp_data));
        end
        // Tags have no reset requirement: read_count owns their validity.
        always @(posedge clk)if(rst_n&&read_accepted)read_owners[read_tail]<=selected;
        always @(posedge clk or negedge rst_n)begin
            if(!rst_n)begin
                active<=1'b0;done_q<=1'b0;error_q<=1'b0;
                active_mask<=4'd0;done_seen<=4'd0;
                priority_q<=2'd0;held_owner<=2'd0;held<=1'b0;
                read_head<=2'd0;read_tail<=2'd0;read_count<=3'd0;
            end else begin
                done_q<=1'b0;
                if(start&&!active)begin
                    active<=1'b1;error_q<=1'b0;done_seen<=4'd0;
                    active_mask<=parallel_row?4'b1111:4'b0001;
                end else if(active)begin
                    done_seen<=done_seen|lane_done;
                    error_q<=error_q|(|(lane_error&active_mask));
                    if((&(done_seen|lane_done|~active_mask)) && read_count==0)begin
                        active<=1'b0;done_q<=1'b1;
                    end
                end
                if(req_valid&&!req_ready)begin held<=1'b1;held_owner<=selected;end
                else if(accepted)begin held<=1'b0;priority_q<=selected+2'd1;end
                if(read_accepted)read_tail<=read_tail+2'd1;
                if(response_accepted)read_head<=read_head+2'd1;
                case({read_accepted,response_accepted})
                    2'b10:read_count<=read_count+3'd1;
                    2'b01:read_count<=read_count-3'd1;
                    default:read_count<=read_count;
                endcase
            end
        end
`ifndef SYNTHESIS
        always @(posedge clk)if(rst_n)begin
            if(rsp_valid&&read_count==0)$fatal(1,"FORMAT_RESPONSE_WITHOUT_OWNER");
            if(read_accepted&&read_count==4&&!response_accepted)$fatal(1,"FORMAT_OWNER_QUEUE_OVERFLOW");
            if(start&&active)$fatal(1,"FORMAT_COMMAND_WHILE_ACTIVE");
        end
`endif
    end else begin:g_bad_units
        ACCEL_FORMAT_UNITS_MUST_BE_ONE_OR_FOUR invalid_configuration();
    end endgenerate
endmodule
`default_nettype wire

module batch_ram #(parameter AW=4,W=32)(
 input wire clk,we,input wire [AW-1:0] wa,ra,input wire [W-1:0] din,output wire [W-1:0] q);
 (* ram_style="block" *) reg [W-1:0] mem[0:(1<<AW)-1];
 reg [W-1:0] read_q,bypass_q;
 reg collision;
 always @(posedge clk)begin
    if(we)mem[wa]<=din;
    read_q<=mem[ra];
    collision<=we && wa==ra;
    if(we)bypass_q<=din;
 end
 assign q=collision ? bypass_q : read_q;
endmodule
