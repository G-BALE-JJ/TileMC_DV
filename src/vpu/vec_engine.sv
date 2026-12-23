// U50 fixed SFU/VPU interface. Four row units, 32-bit words.
// FP16 vector row unit using the scratchpad's canonical 25-bank map.
// SRAM0-2 each stripe 32-bit words across their own eight-bank group; SRAM3
// uses bank 24 linearly. This matches the line adapter's bank and row mapping.
`default_nettype none
import fp16_utils_pkg::*;

module vec_engine #(
    parameter integer SPM_LINES = 2065,
    parameter integer AW = 11,
    parameter integer BYTE_AW = $clog2(SPM_LINES*64),
    parameter integer LANES = 8,
    parameter integer BANKS = 25,
    parameter integer ROW_UNIT = -1,
    parameter integer DYNAMIC_ROW = 0,
    parameter integer COMPACT_WRITE = 0,
    parameter integer SRAM0_LINES = 608,
    parameter integer SRAM1_LINES = 360,
    parameter integer SRAM2_LINES = 1056,
    parameter integer FORMAT_ENABLE = 0
) (
    output wire [100:0] scalar_req,input wire [18:0] scalar_rsp,
    output wire [31:0] add_left,add_right, output wire add_enable,
    input wire [31:0] add_return,
    input  wire logic        clk,
    input  wire logic        rst_n,
    input  wire logic        cmd_valid,
    output logic             cmd_ready,
    input  wire logic [1:0]  opcode,
    input  wire logic [15:0] length,
    input  wire logic [BYTE_AW-1:0] src0_base,
    input  wire logic [BYTE_AW-1:0] src1_base,
    input  wire logic [BYTE_AW-1:0] dst_base,
    input  wire logic [15:0] scale_fp16,
    input  wire logic        copy2d_mode,
    input  wire logic [15:0] cmd_M,
    input  wire logic [15:0] cmd_K,
    input  wire logic [15:0] cmd_imm,
    input  wire logic [15:0] cmd_src0_offset,
    input  wire logic [15:0] cmd_dst_offset,
    // 3=tiled-to-rows raw copy (K=tile pitch, scale=tile halfword width).
    // 0=row-major COPY2D, 1=matrix transpose, 2=pack each feature pair
    // across eight token rows for conflict-free parallel scalar SFUs.
    input  wire logic [1:0]  cmd_transpose,
    input  wire logic        row_interleaved,
    input wire logic eight_rows,
    input wire logic [2:0] row_index,

    output logic [BANKS-1:0]             spm_valid,
    input  wire logic [BANKS-1:0]        spm_ready,
    input  wire logic                    spm_write_credit,
    output logic [BANKS-1:0]             spm_write,
    output wire [3*AW-1:0] spm_rows,
    output wire [2*BANKS-1:0] spm_select,
    output wire [31:0] spm_wdata,
    output wire [3:0] spm_wmask,
    input  wire logic [BANKS-1:0]        spm_rvalid,
    input wire [127:0] spm_rdata,
    output wire [9:0] spm_read_tags,

    input wire logic format_select,
    input wire logic [15:0] format_control,
    input wire logic producer_amax_valid,
    input wire logic [14:0] producer_amax,
    input wire logic [BYTE_AW-1:0] format_row_scales, format_channel_scales,
    output wire format_error,
    output wire mul_sample_valid,
    output wire [14:0] mul_sample_low,mul_sample_high,
    input wire scalar_mul_valid,
    input wire [15:0] scalar_mul_a,scalar_mul_b,
    output wire [15:0] scalar_mul_result,

    output logic             busy,
    output logic             done
);
    localparam integer WDATA_WIDTH = (COMPACT_WRITE ? 1 : BANKS)*32;
    localparam integer SHARE_READ_PORTS=LANES==1 && COMPACT_WRITE && FORMAT_ENABLE;
    wire fmt_primary_read,fmt_aux_read;
    wire [4:0] fmt_primary_bank,fmt_aux_bank;
    wire [4:0] shared_primary_bank,shared_aux_bank;
    wire [31:0] shared_primary_word,shared_aux_word;
    wire fp_cmd_ready, fp_busy, fp_done;
    wire fp_cmd_valid = cmd_valid && !(FORMAT_ENABLE && format_select);
    wire write_credit=!COMPACT_WRITE || spm_write_credit;
    logic [BANKS-1:0] fp_spm_valid, fp_spm_write;
    logic [2*BANKS-1:0] fp_select;
    logic [31:0] fp_spm_wdata;
    logic [3:0] fp_spm_wmask;

    localparam logic [1:0] OP_ADD = 2'd0, OP_MUL = 2'd1,
                           OP_SCALE = 2'd2, OP_CLAMP = 2'd3;
    localparam integer ROW_UNIT_ID = (ROW_UNIT < 0) ? 0 : ROW_UNIT;
    wire [2:0] row_id = DYNAMIC_ROW ? row_index : ROW_UNIT_ID[2:0];
    localparam logic [31:0] SRAM1_BASE_BYTES = SRAM0_LINES * 64;
    localparam logic [31:0] SRAM2_BASE_BYTES = (SRAM0_LINES + SRAM1_LINES) * 64;
    localparam logic [31:0] SRAM3_BASE_BYTES =
        (SRAM0_LINES + SRAM1_LINES + SRAM2_LINES) * 64;
    localparam logic [3:0] ST_IDLE = 4'd0, ST_PREP_A = 4'd1,
                           ST_ISSUE_A = 4'd2, ST_WAIT_A = 4'd3,
                           ST_PREP_B = 4'd4, ST_ISSUE_B = 4'd5,
                           ST_WAIT_B = 4'd6, ST_CALC = 4'd7,
                           ST_CALC_HIGH = 4'd8, ST_ISSUE_W = 4'd9,
                           ST_DONE = 4'd11, ST_ADDR_CALC = 4'd12, ST_STREAM_ADD=4'd13, ST_ADD_FIN=4'd14;

    generate
        if ((COMPACT_WRITE && (ROW_UNIT<0 || LANES!=1)) ||
            ((ROW_UNIT < 0) && (LANES != 8)) ||
            ((ROW_UNIT >= 0) && (LANES != 2) && (LANES != 1)) ||
            ((ROW_UNIT >= 0) && (ROW_UNIT > 7)) ||
            (BANKS != 25) || (SRAM0_LINES <= 0 || SRAM1_LINES <= 0 || SRAM2_LINES <= 0 ||
             SPM_LINES <= SRAM0_LINES + SRAM1_LINES + SRAM2_LINES ||
             AW < $clog2(2*SRAM0_LINES) || AW < $clog2(2*SRAM1_LINES) ||
             AW < $clog2(2*SRAM2_LINES) ||
             AW < $clog2(16*(SPM_LINES-SRAM0_LINES-SRAM1_LINES-SRAM2_LINES)) ||
             BYTE_AW < $clog2(64*SPM_LINES))) begin : g_bad_vector_geometry
            ACCEL_VEC_REQUIRES_8_LANES_OR_ROW_UNIT_AND_25_BANKS invalid_configuration();
        end
    endgenerate

    logic [3:0] state;
    logic [1:0] r_opcode;
    logic r_copy2d;
    logic [15:0] r_length;
    logic [BYTE_AW-1:0] r_src0_base, r_src1_base, r_dst_base;
    logic [15:0] r_scale, r_rows, r_src_stride, r_dst_stride;
    logic [15:0] r_src0_offset, r_dst_offset;
    logic [1:0] r_transpose;
    logic r_row_interleaved;
    logic [15:0] r_index, r_row_index, r_col_index;
    logic [3:0] r_chunk_count;
    logic r_dual_read;
    logic [3:0] next_chunk_count;
    logic last_chunk;
    logic [BANKS-1:0] pending_q, seen_q;
    logic [15:0] operand_a_q [0:LANES-1];
    logic [15:0] operand_b_q [0:LANES-1];
    logic [LANES*16-1:0] result_q;
    wire copy_pair_allowed = LANES==1 && copy2d_mode && cmd_transpose!=1 &&
        (cmd_transpose!=3 || tile_shift(scale_fp16)!=0) &&
        !src0_base[1] && !dst_base[1] && !cmd_src0_offset[0] && !cmd_dst_offset[0] &&
        !cmd_K[0] && !cmd_imm[0];
    reg allow_word_pair_q;
    reg [15:0] copy_high_data;
    reg [15:0] b_high_data;
    wire aligned_element_pair=LANES==1 && !copy2d_mode &&
        !(src0_base[1] || src1_base[1] || dst_base[1]);
    wire allow_pair=copy_pair_allowed || aligned_element_pair;
    wire upper_operands=LANES==1 && r_chunk_count==2 && !r_copy2d && state==ST_CALC;
    reg [15:0] high_result;
    wire pair_word=LANES==1 && r_chunk_count==2;
    wire [31:0] single_write_data=pair_word ? {r_copy2d?copy_high_data:high_result,result_q[15:0]} :
                                         {2{result_q[15:0]}};

    // For elementwise commands, distribute dense 32-bit words over units.
    wire [31:0] element_index = r_row_interleaved ?
        (({16'd0, r_index[15:1]} << (eight_rows ? 4 : 3)) + (row_id * 2) +
         ((LANES == 1) ? {31'd0,r_index[0]} : 32'd0)) :
        {16'd0, r_index};
    wire binary_op = !r_copy2d && ((r_opcode == OP_ADD) || (r_opcode == OP_MUL));
    wire chain_vector = LANES==1 && r_row_interleaved && binary_op &&
        allow_word_pair_q && !r_length[0];
    // The high-half ALU cycle exposes the next pair's indices. Its read
    // descriptors can replace the write descriptor once that write commits.
    wire chain_next = chain_vector && state==ST_ISSUE_W && !last_chunk &&
        write_credit && ((pending_q & ~spm_ready)=='0);
    wire prepare_a = state==ST_PREP_A || chain_next;
    // Mode 3 preserves raw halfwords. Scale encodes tile width only in
    // this explicit mode; the existing numerical SCALE operation is unchanged.
    logic [2:0] r_tile_shift;
    function automatic [2:0] tile_shift(input logic [15:0] width);
        case(width)
            16'd1:tile_shift=3'd0;16'd2:tile_shift=3'd1;
            16'd4:tile_shift=3'd2;16'd8:tile_shift=3'd3;
            16'd16:tile_shift=3'd4;default:tile_shift=3'd0;
        endcase
    endfunction
    function automatic [3:0] copy_chunk(input logic [31:0] remaining,
        input logic [15:0] column,input logic [1:0] mode,input logic [2:0] shift,input logic linear_bank,
        input logic allow_pair);
        logic [31:0] count,until_tile;
        begin
            count=(remaining>=LANES)?LANES:remaining;
            if(allow_pair && !column[0] && remaining>=2)count=2;
            until_tile=(32'd1<<shift)-({16'd0,column}&((32'd1<<shift)-32'd1));
            if(mode==2'd1 || linear_bank)count=32'd1;
            else if(mode==2'd2 && count>(32'd2-{31'd0,column[0]}))count=32'd2-{31'd0,column[0]};
            else if(mode==2'd3 && count>until_tile)count=until_tile;
            else count=count;
            copy_chunk=count[3:0];
        end
    endfunction
    // Row/tile bases advance only when the corresponding chunk commits.
    // Mode 1 advances a strided source for every column; in mode 3 contiguous
    // subchunks share a source base until the next tile boundary.
    reg [31:0] src_major_base, dst_row_base;
    wire [15:0] next_col = r_col_index + r_chunk_count;
    wire [15:0] tile_mask = (16'd1 << r_tile_shift) - 16'd1;
    wire [31:0] source_minor=(r_transpose==2'd1)?{16'd0,r_row_index}:
        (r_transpose==2'd3)?(({16'd0,r_row_index}<<r_tile_shift)+
        ({16'd0,r_col_index}&((32'd1<<r_tile_shift)-32'd1))):{16'd0,r_col_index};
    wire [31:0] src0_linear_next = r_copy2d ?
        (src_major_base + source_minor) :
         element_index;
    wire [31:0] src1_linear_next = element_index;
    // Element offsets belong to COPY2D addressing. Config is persistent across
    // vector commands, so applying a previous COPY2D offset to a later ADD/MUL
    // silently shifts its source and destination ranges.
    wire [15:0] src0_offset_active = r_copy2d ? r_src0_offset : 16'd0;
    wire [15:0] dst_offset_active = r_copy2d ? r_dst_offset : 16'd0;
    wire [31:0] dst_linear_next = r_copy2d ?
        ((r_transpose == 2'd2) ?
         (({16'd0, r_col_index[15:1]} << (eight_rows ? 4 : 3)) + (row_id * 2) +
          {31'd0, r_col_index[0]}) :
         (dst_row_base + {16'd0, r_col_index})) :
         element_index;

    // Address multiplication/addition and physical bank mapping are separate
    // pipeline stages. This state performs real per-chunk index arithmetic.
    reg [31:0] src0_linear, src1_linear, dst_linear;
    always_ff @(posedge clk) begin
        if (state == ST_ADDR_CALC || state==ST_ISSUE_W ||
            (chain_vector && state==ST_CALC_HIGH)) begin
            src0_linear <= src0_linear_next;
            src1_linear <= src1_linear_next;
            dst_linear <= dst_linear_next;
        end
    end

    logic [BANKS-1:0] src0_mask, src1_mask, dst_mask;
    logic [BANKS*AW-1:0] src0_addr_map, src1_addr_map, dst_addr_map;

    logic [BANKS*AW-1:0] source_union_addr_map;
    logic [31:0] src0_elem_addr, src1_elem_addr, dst_elem_addr;
    integer map_lane;
    integer map_bank;

    function automatic logic [4:0] physical_bank(input logic [31:0] byte_addr);
        if (byte_addr < SRAM1_BASE_BYTES)
            physical_bank = (byte_addr >> 2) & 5'd7;
        else if (byte_addr < SRAM2_BASE_BYTES)
            physical_bank = 5'd8 + (((byte_addr - SRAM1_BASE_BYTES) >> 2) & 5'd7);
        else if (byte_addr < SRAM3_BASE_BYTES)
            physical_bank = 5'd16 + (((byte_addr - SRAM2_BASE_BYTES) >> 2) & 5'd7);
        else
            physical_bank = 5'd24;
    endfunction

    function automatic logic [AW-1:0] physical_row(
        input logic [31:0] byte_addr);
        logic [31:0] local_addr;
        begin
            if (byte_addr < SRAM1_BASE_BYTES)
                local_addr = byte_addr;
            else if (byte_addr < SRAM2_BASE_BYTES)
                local_addr = byte_addr - SRAM1_BASE_BYTES;
            else if (byte_addr < SRAM3_BASE_BYTES)
                local_addr = byte_addr - SRAM2_BASE_BYTES;
            else
                local_addr = byte_addr - SRAM3_BASE_BYTES;
            if (byte_addr < SRAM3_BASE_BYTES)
                physical_row = local_addr >> 5;
            else
                physical_row = local_addr >> 2;
        end
    endfunction

    // Eligible four-row words alternate between the lower/upper bank of
    // each unit's lane. Two in-flight pairs therefore need no response tags.
    logic eight_at_issue;
    wire [31:0] command_bytes={13'd0,r_length,3'b0};
    wire [31:0] command_a_end={{(32-BYTE_AW){1'b0}},r_src0_base}+command_bytes;
    wire [31:0] command_b_end={{(32-BYTE_AW){1'b0}},r_src1_base}+command_bytes;
    wire [31:0] command_d_end={{(32-BYTE_AW){1'b0}},r_dst_base}+command_bytes;
    wire [4:0] command_a_bank=physical_bank(r_src0_base);
    wire [4:0] command_b_bank=physical_bank(r_src1_base);
    wire [4:0] command_d_bank=physical_bank(r_dst_base);
    wire [4:0] command_a_last=physical_bank(command_a_end-1'b1);
    wire [4:0] command_b_last=physical_bank(command_b_end-1'b1);
    wire [4:0] command_d_last=physical_bank(command_d_end-1'b1);
    wire word_stream_command=LANES==1 && COMPACT_WRITE && ROW_UNIT>=0 && ROW_UNIT<4 &&
        r_row_interleaved && !eight_at_issue &&
        r_opcode==OP_ADD && !r_copy2d && r_length!=0 && !r_length[0] &&
        !(|{r_src0_base[5:0],r_src1_base[5:0],r_dst_base[5:0]}) &&
        command_a_bank[4:3]!=command_b_bank[4:3] &&
        command_a_bank!=5'd24 && command_b_bank!=5'd24 && command_d_bank!=5'd24 &&
        command_a_bank[4:3]==command_a_last[4:3] &&
        command_b_bank[4:3]==command_b_last[4:3] &&
        command_d_bank[4:3]==command_d_last[4:3] &&
        (r_dst_base==r_src0_base || command_d_end<=r_src0_base || command_a_end<=r_dst_base) &&
        (r_dst_base==r_src1_base || command_d_end<=r_src1_base || command_b_end<=r_dst_base);
    wire stream_requested=word_stream_command;
    reg [4:0] stream_a_bank,stream_b_bank,stream_d_bank;
    reg [AW-1:0] stream_a_row,stream_b_row,stream_d_row;
    reg [15:0] stream_fetch,stream_head,stream_store;
    reg [1:0] stream_a_buffered,stream_b_buffered;
    reg stream_a_sent,stream_b_sent,stream_high,stream_write_valid;
    reg [31:0] stream_a_words[0:1],stream_b_words[0:1];
    reg [31:0] stream_write_data;

    wire [15:0] stream_words={1'b0,r_length[15:1]};
    wire [4:0] stream_read_a_bank=stream_a_bank+{2'd0,stream_fetch[0],2'b00};
    wire [4:0] stream_read_b_bank=stream_b_bank+{2'd0,stream_fetch[0],2'b00};
    wire [4:0] stream_write_bank=stream_d_bank+{2'd0,stream_store[0],2'b00};
    wire stream_prefetch_room=stream_fetch<stream_words && (stream_fetch-stream_head)<16'd2;
    wire stream_issue_a=stream_prefetch_room && !stream_a_sent &&
        !(stream_write_valid && stream_read_a_bank==stream_write_bank);
    wire stream_issue_b=stream_prefetch_room && !stream_b_sent &&
        !(stream_write_valid && stream_read_b_bank==stream_write_bank);
    wire stream_accept_a=stream_issue_a && spm_ready[stream_read_a_bank];
    wire stream_accept_b=stream_issue_b && spm_ready[stream_read_b_bank];
    wire stream_accept_store=stream_write_valid && write_credit && spm_ready[stream_write_bank];
    wire stream_finish_pair=stream_high && (!stream_write_valid || stream_accept_store);
    wire stream_done=stream_accept_store && stream_store+16'd1==stream_words;
    reg stream_pair_available;
    reg [31:0] stream_left,stream_right;
    wire stream_next_slot=stream_head[0] ^ stream_finish_pair;
    // Prepare the next packed word while the current high half is retiring.
    // An unaccepted store holds both operands and the low-half result.
    wire stream_load_operands=(!stream_pair_available || stream_finish_pair) &&
        (!stream_finish_pair || stream_head+16'd1<stream_words) &&
        stream_a_buffered[stream_next_slot] && stream_b_buffered[stream_next_slot];

    wire [31:0] stream_in_a[0:1],stream_in_b[0:1];
    wire [1:0] stream_has_a,stream_has_b;
    // Slots 0 and 1 are independent. Both can complete in the same cycle.
    for(genvar slot=0;slot<2;slot++) begin: g_stream_inputs
        assign stream_in_a[slot]=spm_rdata[64*slot+:32];
        assign stream_in_b[slot]=spm_rdata[64*slot+32+:32];
        assign stream_has_a[slot]=spm_rvalid[stream_a_bank+4*slot];
        assign stream_has_b[slot]=spm_rvalid[stream_b_bank+4*slot];
    end
    always_ff @(posedge clk)begin
        if(state==ST_IDLE && fp_cmd_valid)eight_at_issue<=eight_rows;
        if(state==ST_ADDR_CALC && stream_requested)begin
            stream_a_bank<=physical_bank(r_src0_base)+row_id;
            stream_b_bank<=physical_bank(r_src1_base)+row_id;
            stream_d_bank<=physical_bank(r_dst_base)+row_id;
            stream_a_row<=physical_row(r_src0_base);
            stream_b_row<=physical_row(r_src1_base);
            stream_d_row<=physical_row(r_dst_base);
            stream_fetch<=0;stream_head<=0;stream_store<=0;
            stream_a_buffered<=0;stream_b_buffered<=0;
            stream_a_sent<=0;stream_b_sent<=0;
            stream_high<=0;stream_write_valid<=0;
            stream_pair_available<=1'b0;
        end else if(state==ST_STREAM_ADD)begin
            if(stream_load_operands)begin
                stream_left<=stream_a_words[stream_next_slot];
                stream_right<=stream_b_words[stream_next_slot];
                stream_pair_available<=1'b1;
            end else if(stream_finish_pair)begin
                stream_pair_available<=1'b0;
            end
            if((stream_a_sent || stream_accept_a) && (stream_b_sent || stream_accept_b))begin
                stream_fetch<=stream_fetch+16'd1;
                stream_a_sent<=1'b0;stream_b_sent<=1'b0;
            end else begin
                if(stream_accept_a)stream_a_sent<=1'b1;
                if(stream_accept_b)stream_b_sent<=1'b1;
            end
            if(stream_accept_store)begin
                stream_store<=stream_store+16'd1;
                stream_write_valid<=1'b0;
            end
            if(!stream_high && stream_pair_available)begin
                stream_high<=1'b1;
            end
            if(stream_finish_pair)begin
                stream_write_data<=add_return;
                stream_write_valid<=1'b1;
                stream_head<=stream_head+16'd1;
                stream_high<=1'b0;
            end
            for(integer slot=0;slot<2;slot=slot+1)begin
                if(stream_has_a[slot])begin
                    stream_a_words[slot]<=stream_in_a[slot];
                    stream_a_buffered[slot]<=1'b1;
                end else if(stream_finish_pair && stream_head[0]==slot)stream_a_buffered[slot]<=1'b0;
                if(stream_has_b[slot])begin
                    stream_b_words[slot]<=stream_in_b[slot];
                    stream_b_buffered[slot]<=1'b1;
                end else if(stream_finish_pair && stream_head[0]==slot)stream_b_buffered[slot]<=1'b0;
            end
        end
    end

    // Groups 0..2 stripe 32-bit words across eight banks with group-local rows;
    // Bank24 stores the parameter window linearly. Repeated halfwords in a
    // 32-bit word are coalesced into one request.
    always_comb begin
        src0_mask = {BANKS{1'b0}};
        src1_mask = {BANKS{1'b0}};
        dst_mask = {BANKS{1'b0}};
        src0_addr_map = {(BANKS*AW){1'b0}};
        src1_addr_map = {(BANKS*AW){1'b0}};
        dst_addr_map = {(BANKS*AW){1'b0}};
        source_union_addr_map = {(BANKS*AW){1'b0}};
        src0_elem_addr = 32'd0;
        src1_elem_addr = 32'd0;
        dst_elem_addr = 32'd0;
        map_bank = 0;
        // The bank index is constant after unrolling: no wide insertion mux.
        for (map_bank = 0; map_bank < BANKS; map_bank = map_bank + 1) begin
        for (map_lane = 0; map_lane < LANES; map_lane = map_lane + 1) begin
            if (map_lane < r_chunk_count) begin
                src0_elem_addr = {{(32-BYTE_AW){1'b0}}, r_src0_base} +
                                 (({16'd0, src0_offset_active} + src0_linear +
                                   ((r_copy2d && (r_transpose == 2'd1)) ?
                                    (map_lane * r_src_stride) : map_lane)) << 1);
                src1_elem_addr = {{(32-BYTE_AW){1'b0}}, r_src1_base} + ((src1_linear + map_lane) << 1);
                dst_elem_addr = {{(32-BYTE_AW){1'b0}}, r_dst_base} +
                                (({16'd0, dst_offset_active} + dst_linear + map_lane) << 1);
                if (physical_bank(src0_elem_addr) == map_bank) begin
                    src0_mask[map_bank] = 1'b1;
                    src0_addr_map[map_bank*AW +: AW] = physical_row(src0_elem_addr);
                end
                if (physical_bank(src1_elem_addr) == map_bank) begin
                    src1_mask[map_bank] = 1'b1;
                    src1_addr_map[map_bank*AW +: AW] = physical_row(src1_elem_addr);
                end
                if (physical_bank(dst_elem_addr) == map_bank) begin
                dst_mask[map_bank] = 1'b1;
                dst_addr_map[map_bank*AW +: AW] = physical_row(dst_elem_addr);
                end
            end
        end
        end
        for (map_lane = 0; map_lane < BANKS; map_lane = map_lane + 1) begin
            if (src0_mask[map_lane])
                source_union_addr_map[map_lane*AW +: AW] = src0_addr_map[map_lane*AW +: AW];
            else if (src1_mask[map_lane])
                source_union_addr_map[map_lane*AW +: AW] = src1_addr_map[map_lane*AW +: AW];
        end
    end

    // PREP states already precede each request phase. Registering their
    // prepared maps separates address arithmetic from ready/valid feedback.
    wire [AW-1:0] primary_row, secondary_row;
    wire [4:0] secondary_bank;
    if (!SHARE_READ_PORTS || DYNAMIC_ROW || ROW_UNIT<0 || ROW_UNIT>=4 || BANKS!=25 || AW!=16)
        initial $fatal(1,"U50 VPU requires single-lane word requests");
    reg [BANKS-1:0] read_a_mask_q, read_b_mask_q;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            read_a_mask_q <= '0;
            read_b_mask_q <= '0;
        end else if (prepare_a) begin
            read_a_mask_q <= (binary_op && ((src0_mask & src1_mask) == '0)) ?
                             (src0_mask | src1_mask) : src0_mask;
            read_b_mask_q <= src1_mask;
        end
    end
    generate if(LANES==1)begin:g_compact_request
        // One arithmetic lane issues at most two reads (A/B) or one write.
        // Register two row/tag descriptors instead of 25 mostly-zero rows.
        // PREP and ISSUE edges, per-bank acceptance and response tracking stay
        // unchanged; only the representation of the prepared address changes.
        wire [31:0] address_a={{(32-BYTE_AW){1'b0}},r_src0_base}+
            (({16'd0,src0_offset_active}+src0_linear)<<1);
        wire [31:0] address_b={{(32-BYTE_AW){1'b0}},r_src1_base}+(src1_linear<<1);
        wire [31:0] address_d={{(32-BYTE_AW){1'b0}},r_dst_base}+
            (({16'd0,dst_offset_active}+dst_linear)<<1);
        reg [AW-1:0] row0,row1;
        reg [4:0] bank0,bank1;
        reg second_valid;
        always_ff @(posedge clk)begin
            if(prepare_a)begin
                row0<=physical_row(address_a);bank0<=physical_bank(address_a);
                row1<=physical_row(address_b);bank1<=physical_bank(address_b);
                second_valid<=binary_op&&((src0_mask&src1_mask)=='0);
            end else if(state==ST_PREP_B)begin
                row0<=physical_row(address_b);bank0<=physical_bank(address_b);
                second_valid<=1'b0;
            end else if(state==ST_CALC)begin
                row0<=physical_row(address_d);bank0<=physical_bank(address_d);
                second_valid<=1'b0;
            end
        end
        assign primary_row=row0;
        assign secondary_row=row1;
        assign secondary_bank=(second_valid || (chain_vector && state==ST_ISSUE_B)) ? bank1:5'd31;
    end endgenerate

    reg [LANES*6-1:0] dst_select_q;
    for (genvar lane = 0; lane < LANES; lane = lane + 1) begin : g_write_select
        wire [31:0] address = r_dst_base +
            (({16'd0, dst_offset_active} + dst_linear + lane) << 1);
        always_ff @(posedge clk) begin
            if (state == ST_CALC)
                dst_select_q[lane*6 +: 6] <= {physical_bank(address),address[1]};
        end
    end
    function automatic logic [15:0] fp16_add_fast(input logic [15:0] a, input logic [15:0] b);
        logic        a_sign, b_sign;
        logic [4:0]  a_exp,  b_exp;
        logic [9:0]  a_mant, b_mant;
        logic        a_is_nan, b_is_nan;
        logic        a_is_inf, b_is_inf;
        logic        a_is_zero, b_is_zero;

        // Working variables
        logic        lg_sign, sm_sign;       // larger / smaller operand signs
        logic [4:0]  lg_exp,  sm_exp;        // larger / smaller exponents
        logic [13:0] lg_mant, sm_mant;       // 14-bit working mantissa: {1, mant[9:0], 3'b000}
        logic [4:0]  exp_diff;
        logic        swap;

        logic [14:0] sum_mant;               // 15-bit to capture carry
        logic        res_sign;
        logic signed [6:0] res_exp;          // signed to detect underflow
        logic [13:0] norm_mant;
        logic [9:0]  final_mant;
        logic [4:0]  final_exp;
        logic [15:0] result;

        logic        do_sub;
        logic        sticky;
        logic [3:0]  normalize_shift;

        integer i;

        // Extract fields
        a_sign = a[15];
        a_exp  = a[14:10];
        a_mant = a[9:0];
        b_sign = b[15];
        b_exp  = b[14:10];
        b_mant = b[9:0];

        // Special value detection
        a_is_nan  = (a_exp == 5'h1F) && (a_mant != 10'h0);
        b_is_nan  = (b_exp == 5'h1F) && (b_mant != 10'h0);
        a_is_inf  = (a_exp == 5'h1F) && (a_mant == 10'h0);
        b_is_inf  = (b_exp == 5'h1F) && (b_mant == 10'h0);
        a_is_zero = (a_exp == 5'h00) && (a_mant == 10'h0);
        b_is_zero = (b_exp == 5'h00) && (b_mant == 10'h0);

        // NaN propagation
        if (a_is_nan || b_is_nan) begin
            result = 16'h7FFF; // canonical NaN
            return result;
        end

        // Infinity handling
        if (a_is_inf && b_is_inf) begin
            if (a_sign != b_sign) begin
                result = 16'h7FFF; // inf - inf = NaN
            end else begin
                result = {a_sign, 5'h1F, 10'h0}; // inf + inf = inf (same sign)
            end
            return result;
        end
        if (a_is_inf) begin
            result = a;
            return result;
        end
        if (b_is_inf) begin
            result = b;
            return result;
        end

        // Zero handling
        if (a_is_zero && b_is_zero) begin
            // +0 + -0 = +0 (IEEE rule)
            result = {a_sign & b_sign, 15'h0};
            return result;
        end
        if (a_is_zero) begin
            result = b;
            return result;
        end
        if (b_is_zero) begin
            result = a;
            return result;
        end

        // Flush denormals to zero
        if (a_exp == 5'h00) begin
            result = b;
            return result;
        end
        if (b_exp == 5'h00) begin
            result = a;
            return result;
        end

        // Determine which operand is larger (by exponent, then mantissa)
        if (a_exp > b_exp || (a_exp == b_exp && a_mant >= b_mant)) begin
            swap = 1'b0;
        end else begin
            swap = 1'b1;
        end

        if (swap) begin
            lg_sign = b_sign; lg_exp = b_exp; lg_mant = {1'b1, b_mant, 3'b000};
            sm_sign = a_sign; sm_exp = a_exp; sm_mant = {1'b1, a_mant, 3'b000};
        end else begin
            lg_sign = a_sign; lg_exp = a_exp; lg_mant = {1'b1, a_mant, 3'b000};
            sm_sign = b_sign; sm_exp = b_exp; sm_mant = {1'b1, b_mant, 3'b000};
        end

        exp_diff = lg_exp - sm_exp;

        // Shift smaller mantissa right, collect sticky bits
        // Preserve the OR of every discarded bit in bit zero at each
        // stage. Each barrel stage shifts a fixed distance.
        if(exp_diff[0]) sm_mant={1'b0,sm_mant[13:2],|sm_mant[1:0]};
        if(exp_diff[1]) sm_mant={2'b0,sm_mant[13:3],|sm_mant[2:0]};
        if(exp_diff[2]) sm_mant={4'b0,sm_mant[13:5],|sm_mant[4:0]};
        if(exp_diff[3]) sm_mant={8'b0,sm_mant[13:9],|sm_mant[8:0]};
        if(exp_diff[4]) sm_mant={13'd0,|sm_mant};

        // Effective operation
        do_sub = (lg_sign != sm_sign);

        if (do_sub) begin
            sum_mant = {1'b0, lg_mant} - {1'b0, sm_mant};
        end else begin
            sum_mant = {1'b0, lg_mant} + {1'b0, sm_mant};
        end

        res_sign = lg_sign;
        res_exp  = {2'b00, lg_exp};

        // Result is zero
        if (sum_mant == 15'h0) begin
            result = 16'h0000; // +0
            return result;
        end

        // Normalize
        if (sum_mant[14]) begin
            // Overflow: shift right by 1
            sticky = sum_mant[0];
            sum_mant = {1'b0, sum_mant[14:1]};
            sum_mant[0] = sum_mant[0] | sticky;
            res_exp = res_exp + 7'sd1;
        end else begin
            // Priority encode the leading one, then shift once. Cap at the
            // minimum normal exponent, exactly as the old iterative loop did.
            casez(sum_mant[13:0])
                14'b1?????????????:normalize_shift=4'd0;
                14'b01????????????:normalize_shift=4'd1;
                14'b001???????????:normalize_shift=4'd2;
                14'b0001??????????:normalize_shift=4'd3;
                14'b00001?????????:normalize_shift=4'd4;
                14'b000001????????:normalize_shift=4'd5;
                14'b0000001???????:normalize_shift=4'd6;
                14'b00000001??????:normalize_shift=4'd7;
                14'b000000001?????:normalize_shift=4'd8;
                14'b0000000001????:normalize_shift=4'd9;
                14'b00000000001???:normalize_shift=4'd10;
                14'b000000000001??:normalize_shift=4'd11;
                14'b0000000000001?:normalize_shift=4'd12;
                14'b00000000000001:normalize_shift=4'd13;
                default:normalize_shift=4'd0;
            endcase
            // A capped shift cannot reach bit 13, and the original
            // function flushes that result. Decide FTZ directly instead of
            // feeding an exponent-dependent cap into the mantissa shifter.
            if ({3'd0,normalize_shift} >= res_exp)
                return {res_sign,15'd0};
            sum_mant = sum_mant << normalize_shift;
            res_exp = res_exp - $signed({3'd0, normalize_shift});
        end

        // This datapath flushes subnormal results to zero.
        if (!sum_mant[13]) begin
            result = {res_sign, 15'h0};
            return result;
        end
        norm_mant = sum_mant[13:0];

        // Rounding (round-to-nearest-even)
        // GRS bits are norm_mant[2:0]
        // Guard = norm_mant[2], Round = norm_mant[1], Sticky = norm_mant[0]
        begin
            logic guard, round_bit, sticky_bit;
            logic round_up;
            logic [10:0] rounded_fraction;
            guard     = norm_mant[2];
            round_bit = norm_mant[1];
            sticky_bit = norm_mant[0];

            // Round to nearest even
            round_up = guard & (round_bit | sticky_bit | norm_mant[3]);

            rounded_fraction={1'b0,norm_mant[12:3]}+{10'd0,round_up};
            final_mant=rounded_fraction[9:0];
            res_exp=res_exp+$signed({6'd0,rounded_fraction[10]});
        end

        // Overflow to infinity
        if (res_exp >= 7'sd31) begin
            result = {res_sign, 5'h1F, 10'h0};
            return result;
        end

        // Underflow to zero
        if (res_exp <= 7'sd0) begin
            result = {res_sign, 15'h0};
            return result;
        end

        final_exp = res_exp[4:0];
        result = {res_sign, final_exp, final_mant};
        return result;
    endfunction

    function automatic logic [15:0] fp16_mul_product(input logic [15:0] a, input logic [15:0] b,input logic [21:0] raw_product);
        logic        a_sign, b_sign, res_sign;
        logic [4:0]  a_exp,  b_exp;
        logic [9:0]  a_mant, b_mant;
        logic        a_is_nan, b_is_nan;
        logic        a_is_inf, b_is_inf;
        logic        a_is_zero, b_is_zero;

        logic [10:0] a_full, b_full;        // 11-bit mantissa with implicit 1
        logic [21:0] product;               // 22-bit product
        logic signed [6:0] res_exp;
        logic [9:0]  final_mant;
        logic [4:0]  final_exp;
        logic [15:0] result;

        // Extract fields
        a_sign = a[15];
        a_exp  = a[14:10];
        a_mant = a[9:0];
        b_sign = b[15];
        b_exp  = b[14:10];
        b_mant = b[9:0];

        res_sign = a_sign ^ b_sign;

        // Special value detection
        a_is_nan  = (a_exp == 5'h1F) && (a_mant != 10'h0);
        b_is_nan  = (b_exp == 5'h1F) && (b_mant != 10'h0);
        a_is_inf  = (a_exp == 5'h1F) && (a_mant == 10'h0);
        b_is_inf  = (b_exp == 5'h1F) && (b_mant == 10'h0);
        a_is_zero = (a_exp == 5'h00);  // includes denormals flushed to zero
        b_is_zero = (b_exp == 5'h00);

        // NaN propagation
        if (a_is_nan || b_is_nan) begin
            result = 16'h7FFF;
            return result;
        end

        // inf * 0 = NaN
        if ((a_is_inf && b_is_zero) || (b_is_inf && a_is_zero)) begin
            result = 16'h7FFF;
            return result;
        end

        // Infinity
        if (a_is_inf || b_is_inf) begin
            result = {res_sign, 5'h1F, 10'h0};
            return result;
        end

        // Zero
        if (a_is_zero || b_is_zero) begin
            result = {res_sign, 15'h0};
            return result;
        end

        // Normal multiplication
        a_full = {1'b1, a_mant};
        b_full = {1'b1, b_mant};
        product = raw_product; // 22-bit result: range [1.0, ~4.0) in Q1.21 or Q2.20

        // Compute raw exponent: ea + eb - bias
        res_exp = {2'b00, a_exp} + {2'b00, b_exp} - 7'sd15;

        // Select normalized mantissa/GRS before rounding, sharing one
        // incrementer between products in [1,2) and [2,4).
        begin
            logic [9:0] fraction;
            logic guard, round_bit, sticky_bit, round_up;
            logic [10:0] rounded;
            fraction = product[21] ? product[20:11] : product[19:10];
            guard = product[21] ? product[10] : product[9];
            round_bit = product[21] ? product[9] : product[8];
            sticky_bit = product[21] ? (|product[8:0]) : (|product[7:0]);
            round_up = guard & (round_bit | sticky_bit | fraction[0]);
            rounded = {1'b0, fraction} + {10'd0, round_up};
            final_mant = rounded[9:0];
            res_exp = res_exp + $signed({6'd0, product[21]}) +
                                $signed({6'd0, (guard && (&fraction))});
        end

        // Overflow
        if (res_exp >= 7'sd31) begin
            result = {res_sign, 5'h1F, 10'h0};
            return result;
        end

        // Underflow
        if (res_exp <= 7'sd0) begin
            result = {res_sign, 15'h0};
            return result;
        end

        final_exp = res_exp[4:0];
        result = {res_sign, final_exp, final_mant};
        return result;
    endfunction
    localparam integer NATIVE_DSP_INPUTS=(LANES==1 && ROW_UNIT>=0);
    wire [21:0] dsp_raw_product [0:LANES-1];
    wire [15:0] multiply_values [0:LANES-1];
    wire [15:0] add_values [0:LANES-1];

    wire scalar_capture=NATIVE_DSP_INPUTS && state==ST_IDLE && scalar_mul_valid;
    assign scalar_mul_result=multiply_values[0];
    logic [LANES*16-1:0] computed_values;
    generate if(LANES==1)begin:g_generic_operands
    for (genvar lane = 0; lane < LANES; lane = lane + 1) begin : g_operand
        wire [31:0] a_addr = r_src0_base +
            ((src0_offset_active + src0_linear +
              ((r_copy2d && (r_transpose == 2'd1)) ? lane * r_src_stride : lane)) << 1);
        wire [31:0] b_addr = r_src1_base + ((src1_linear + lane) << 1);
        reg [4:0] a_bank, b_bank;
        reg a_half, b_half;
        always_ff @(posedge clk) begin
            if (SHARE_READ_PORTS && format_select) begin
                if (fmt_primary_read) a_bank <= fmt_primary_bank;
                if (fmt_aux_read) b_bank <= fmt_aux_bank;
            end else if (state==ST_ADDR_CALC && stream_requested) begin
                a_bank<=physical_bank(r_src0_base)+row_id;
                b_bank<=physical_bank(r_src1_base)+row_id;
            end else if (prepare_a) begin
                a_bank <= physical_bank(a_addr);
                b_bank <= physical_bank(b_addr);
                a_half <= a_addr[1];
                b_half <= b_addr[1];
            end
        end
        assign spm_read_tags={b_bank,a_bank};
        wire [31:0] a_word = spm_rdata[31:0];
        wire [31:0] b_word = spm_rdata[63:32];
        if (SHARE_READ_PORTS) begin : g_shared_read_words
            assign shared_primary_bank=a_bank;
            assign shared_aux_bank=b_bank;
            assign shared_primary_word=a_word;
            assign shared_aux_word=b_word;
        end
        wire reading_a = (state == ST_ISSUE_A) || (state == ST_WAIT_A);
        wire reading_b = (state == ST_ISSUE_B) || (state == ST_WAIT_B);
        if (LANES==1) begin : capture_copy_pair
            always @(posedge clk) begin
                if(reading_a && spm_rvalid[a_bank]) copy_high_data<=a_word[31:16];
                if((reading_b || (reading_a && r_dual_read)) && spm_rvalid[b_bank]) b_high_data<=b_word[31:16];
            end
        end

        if(NATIVE_DSP_INPUTS)begin:g_multiply_input_registers
            wire [15:0] a_value=a_half?a_word[31:16]:a_word[15:0];
            wire [15:0] b_value=b_half?b_word[31:16]:b_word[15:0];
            wire capture_a=rst_n&&(
                scalar_capture ||
                upper_operands || (lane<r_chunk_count&&reading_a&&spm_rvalid[a_bank]));
            wire capture_b=rst_n&&(
                scalar_capture ||
                (upper_operands && r_opcode!=OP_SCALE) || (state==ST_IDLE&&fp_cmd_valid)||
                (lane<r_chunk_count&&(reading_b||(reading_a&&r_dual_read))&&spm_rvalid[b_bank]));
            wire [10:0] b_input=
                scalar_capture?{1'b1,scalar_mul_b[9:0]}:
                (state==ST_IDLE)?{1'b1,scale_fp16[9:0]}:
                                {1'b1,upper_operands?b_high_data[9:0]:b_value[9:0]};
            wire [9:0] a_mantissa=
                scalar_capture?scalar_mul_a[9:0]:
                upper_operands?copy_high_data[9:0]:a_value[9:0];
            wire [47:0] primitive_product;
            wire [21:0] product=primitive_product[21:0];
            DSP48E2 #(.AREG(1),.BREG(1),.ACASCREG(1),.BCASCREG(1),
                .ADREG(0),.ALUMODEREG(0),.CARRYINREG(0),.CARRYINSELREG(0),
                .CREG(0),.DREG(0),.INMODEREG(0),.MREG(0),.OPMODEREG(0),.PREG(0),
                .A_INPUT("DIRECT"),.B_INPUT("DIRECT"),.AMULTSEL("A"),.BMULTSEL("B"),
                .USE_MULT("MULTIPLY"),.USE_SIMD("ONE48")) u_product (
                .CLK(clk),.A({19'd0,1'b1,a_mantissa}),.B({7'd0,b_input}),
                .CEA1(capture_a),.CEA2(capture_a),.CEB1(capture_b),.CEB2(capture_b),
                .C(48'd0),.D(27'd0),.ACIN(30'd0),.BCIN(18'd0),.PCIN(48'd0),
                .OPMODE(9'b000000101),.ALUMODE(4'd0),.INMODE(5'd0),
                .CARRYINSEL(3'd0),.CARRYIN(1'b0),.CARRYCASCIN(1'b0),.MULTSIGNIN(1'b0),
                .CEAD(1'b0),.CEALUMODE(1'b0),.CEC(1'b0),.CECARRYIN(1'b0),
                .CECTRL(1'b0),.CED(1'b0),.CEINMODE(1'b0),.CEM(1'b0),.CEP(1'b0),
                .RSTA(1'b0),.RSTB(1'b0),.RSTC(1'b0),.RSTD(1'b0),.RSTCTRL(1'b0),
                .RSTALUMODE(1'b0),.RSTINMODE(1'b0),.RSTM(1'b0),.RSTP(1'b0),.RSTALLCARRYIN(1'b0),
                .P(primitive_product),.ACOUT(),.BCOUT(),.PCOUT(),.CARRYOUT(),
                .CARRYCASCOUT(),.MULTSIGNOUT(),.OVERFLOW(),.UNDERFLOW(),
                .PATTERNDETECT(),.PATTERNBDETECT(),.XOROUT());
            assign dsp_raw_product[lane]=product;
    // synthesis translate_off
            wire [15:0] effective_b=(r_opcode==OP_SCALE)?r_scale:operand_b_q[lane];
            wire [21:0] expected_product={1'b1,operand_a_q[lane][9:0]}*{1'b1,effective_b[9:0]};
            always @(posedge clk)if(rst_n&&(state==ST_CALC || state==ST_CALC_HIGH)&&!r_copy2d&&
                (r_opcode==OP_MUL||r_opcode==OP_SCALE)&&r_chunk_count!=0)
                if(product!==expected_product)$fatal(1,"VECTOR_DSP_INPUT_CAPTURE_MISMATCH");
    // synthesis translate_on
        end else begin:g_original_multiply
            assign dsp_raw_product[lane]=22'd0;
        end
        // Each lane captures its halfword when its bank responds. A word
        // shared by two lanes supplies both halfwords on the same edge.
        always_ff @(posedge clk) begin
            if (rst_n && scalar_capture) begin
                operand_a_q[lane] <= scalar_mul_a;
                operand_b_q[lane] <= scalar_mul_b;
            end else
            if (rst_n && lane < r_chunk_count) begin
                if (reading_a && spm_rvalid[a_bank])
                    operand_a_q[lane] <= a_half ? a_word[31:16] : a_word[15:0];
                if ((reading_b || (reading_a && r_dual_read)) && spm_rvalid[b_bank])
                    operand_b_q[lane] <= b_half ? b_word[31:16] : b_word[15:0];
                if(upper_operands)begin
                    operand_a_q[lane]<=copy_high_data;
                    operand_b_q[lane]<=b_high_data;
                end
            end
        end
    end

    end endgenerate

    for (genvar lane=0; lane<LANES; lane=lane+1) begin:g_multiplication
        wire scale_operand=(r_opcode==OP_SCALE)
            && state!=ST_IDLE
            ;
        wire [15:0] multiplier_b=scale_operand ? r_scale : operand_b_q[lane];
        assign multiply_values[lane]=NATIVE_DSP_INPUTS ?
            fp16_mul_product(operand_a_q[lane],multiplier_b,dsp_raw_product[lane]) :
            fp16_mul(operand_a_q[lane],multiplier_b);
        assign add_values[lane]=add_return[16*lane+:16];
    end
    // One legacy element or one streaming pair per VPU slice. Preserve
    // the pair during a stalled stream store, as in the original queue.
    assign add_left=state==ST_STREAM_ADD ? stream_left : {16'd0,operand_a_q[0]};
    assign add_right=state==ST_STREAM_ADD ? stream_right : {16'd0,operand_b_q[0]};
    assign add_enable=state==ST_STREAM_ADD ? (!stream_high && stream_pair_available) :
                      (state==ST_CALC || state==ST_CALC_HIGH) && r_opcode==OP_ADD;
    initial if(LANES!=1) $error("Shared VPU requires one legacy element per row unit");
    always_comb begin
        computed_values = '0;
        for (integer calc_lane = 0; calc_lane < LANES; calc_lane = calc_lane + 1) begin
            if (calc_lane < r_chunk_count) begin
                if (r_copy2d) begin
                    computed_values[calc_lane*16 +: 16] = operand_a_q[calc_lane];
                end else case (r_opcode)
                    OP_ADD:   computed_values[calc_lane*16 +: 16] = add_values[calc_lane];
                    // Select the operand before the multiplier so MUL and
                    // SCALE share one FP16 datapath in each physical lane.
                    OP_MUL, OP_SCALE: computed_values[calc_lane*16 +: 16] = multiply_values[calc_lane];
                    OP_CLAMP: computed_values[calc_lane*16 +: 16] = operand_a_q[calc_lane][15] ? 16'h0000 : operand_a_q[calc_lane];
                    default:  computed_values[calc_lane*16 +: 16] = 16'h0000;
                endcase
            end
        end
    end

    wire active_is_b = (state == ST_ISSUE_B) || (state == ST_WAIT_B);
    wire [BANKS-1:0] source_union_mask = src0_mask | src1_mask;
    wire [BANKS-1:0] read_a_required_mask = read_a_mask_q;
    wire [BANKS-1:0] active_read_mask = active_is_b ? read_b_mask_q : read_a_mask_q;
    // Each request slot stores the selected row at the original accept edge.
    // Row indices 0, 1 and 2 represent primary, secondary and store.
    wire [3*AW-1:0] fp_rows=state==ST_STREAM_ADD ?
        {AW'(stream_d_row+AW'(stream_store>>1)),AW'(stream_b_row+AW'(stream_fetch>>1)),
         AW'(stream_a_row+AW'(stream_fetch>>1))} : {{AW{1'b0}},secondary_row,primary_row};
    wire [BANKS-1:0] accepted_mask =
        (state==ST_ISSUE_W && !write_credit) ? {BANKS{1'b0}} : (pending_q & spm_ready);
    assign mul_sample_valid=COMPACT_WRITE && state==ST_ISSUE_W && !r_copy2d &&
        r_opcode==OP_MUL && r_chunk_count!=0 && ((pending_q & ~accepted_mask)=='0);
    assign mul_sample_low=result_q[14:0];
    assign mul_sample_high=pair_word ? high_result[14:0] : 15'd0;
    wire [BANKS-1:0] response_mask = spm_rvalid & active_read_mask;
    wire read_a_complete = ((seen_q | response_mask) & read_a_required_mask) == read_a_required_mask;
    wire read_b_complete = ((seen_q | response_mask) & read_b_mask_q) == read_b_mask_q;
    wire [31:0] current_progress = r_copy2d ?
        ({16'd0, r_col_index} + r_chunk_count) : ({16'd0, r_index} + r_chunk_count);
    wire chunk_at_row_end = current_progress >= {16'd0, r_length};
    always @(posedge clk) begin
        if (state == ST_IDLE && fp_cmd_valid) begin
            src_major_base <= 0;
            dst_row_base <= 0;
        end else if (state == ST_CALC && r_copy2d) begin
            if (chunk_at_row_end) begin
                dst_row_base <= dst_row_base + r_dst_stride;
                if (r_transpose == 1 || r_transpose == 3)
                    src_major_base <= 0;
                else
                    src_major_base <= src_major_base + r_src_stride;
            end else if (r_transpose == 1 || (r_transpose == 3 && (next_col & tile_mask) == 0))
                src_major_base <= src_major_base + r_src_stride;
        end
    end

    wire [31:0] remaining_after_chunk = {16'd0, r_length} - current_progress;

    always_comb begin
        fp_spm_valid = {BANKS{1'b0}};
        fp_spm_write = {BANKS{1'b0}};
        fp_select = '0;
        fp_spm_wdata = '0;
        fp_spm_wmask = 4'b0;
        case (state)
            ST_STREAM_ADD: begin
                if(stream_issue_a)begin
                    fp_spm_valid[stream_read_a_bank]=1'b1;
                    fp_select[stream_read_a_bank*2+:2]=2'd0;
                end
                if(stream_issue_b)begin
                    fp_spm_valid[stream_read_b_bank]=1'b1;
                    fp_select[stream_read_b_bank*2+:2]=2'd1;
                end
                if(stream_write_valid && write_credit)begin
                    fp_spm_valid[stream_write_bank]=1'b1;
                    fp_spm_write[stream_write_bank]=1'b1;
                    fp_select[stream_write_bank*2+:2]=2'd2;
                    fp_spm_wdata=stream_write_data;
                    fp_spm_wmask=4'hf;
                end
            end
            ST_ISSUE_A, ST_ISSUE_B: begin
                fp_spm_valid = pending_q;
                for(int b=0;b<BANKS;b++) fp_select[2*b+:2]=(secondary_bank==b)?2'd1:2'd0;
            end
            ST_ISSUE_W: begin
                fp_spm_valid = write_credit ? pending_q : {BANKS{1'b0}};
                fp_spm_write = pending_q;
                fp_spm_wdata = single_write_data;
                fp_spm_wmask = pair_word ? 4'hf : (dst_select_q[0] ? 4'hc : 4'h3);
            end
            default: begin end
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= ST_IDLE;
            r_opcode <= OP_ADD;
            r_copy2d <= 1'b0;
            r_length <= 16'd0;
            r_src0_base <= 16'd0;
            r_src1_base <= 16'd0;
            r_dst_base <= 16'd0;
            r_scale <= 16'h3c00;
            r_rows <= 16'd0;
            r_src_stride <= 16'd0;
            r_dst_stride <= 16'd0;
            r_src0_offset <= 16'd0;
            r_dst_offset <= 16'd0;
            r_transpose <= 2'd0;
            r_tile_shift <= 3'd0;
            r_row_interleaved <= 1'b0;
            r_index <= 16'd0;
            r_row_index <= 16'd0;
            r_col_index <= 16'd0;
            r_chunk_count <= 4'd0;
            allow_word_pair_q<=0;
            r_dual_read <= 1'b0;
            pending_q <= {BANKS{1'b0}};
            seen_q <= {BANKS{1'b0}};
            result_q <= {(LANES*16){1'b0}};
        end else begin
            case (state)
                ST_IDLE: begin
                    if (fp_cmd_valid) begin
                        r_opcode <= opcode;
                        r_copy2d <= copy2d_mode;
                        allow_word_pair_q<=allow_pair;
                        r_length <= length;
                        r_src0_base <= src0_base;
                        r_src1_base <= src1_base;
                        r_dst_base <= dst_base;
                        r_scale <= scale_fp16;
                        r_rows <= cmd_M;
                        r_src_stride <= cmd_K;
                        r_dst_stride <= cmd_imm;
                        r_src0_offset <= cmd_src0_offset;
                        r_dst_offset <= cmd_dst_offset;
                        r_transpose <= cmd_transpose;
                        r_tile_shift <= tile_shift(scale_fp16);
                        r_row_interleaved <= (ROW_UNIT >= 0) && row_interleaved && !copy2d_mode;
                        r_index <= 16'd0;
                        r_row_index <= 16'd0;
                        r_col_index <= 16'd0;
                        r_chunk_count <= copy_chunk({16'd0,length},16'd0,
                            copy2d_mode?cmd_transpose:2'd0,tile_shift(scale_fp16),
                            copy2d_mode && ((src0_base>=SRAM3_BASE_BYTES)||(dst_base>=SRAM3_BASE_BYTES)),allow_pair);
                        if ((length == 16'd0) || (copy2d_mode && (cmd_M == 16'd0)))
                            state <= ST_DONE;
                        else
                            state <= ST_ADDR_CALC;
                    end
                end
                ST_ADDR_CALC: begin
                    state <=
                        stream_requested ? ST_STREAM_ADD :
                        ST_PREP_A;
                end
                ST_STREAM_ADD: if(stream_done)state<=ST_DONE;
                ST_PREP_A: begin
                    r_dual_read <= binary_op && ((src0_mask & src1_mask) == {BANKS{1'b0}});
                    pending_q <= (binary_op && ((src0_mask & src1_mask) == {BANKS{1'b0}})) ?
                                 source_union_mask : src0_mask;
                    seen_q <= {BANKS{1'b0}};
                    state <= ST_ISSUE_A;
                end
                ST_ISSUE_A: begin
                    pending_q <= pending_q & ~accepted_mask;
                    seen_q <= seen_q | response_mask;
                    if ((pending_q & ~accepted_mask) == {BANKS{1'b0}})
                        state <= ST_WAIT_A;
                end
                ST_WAIT_A: begin
                    seen_q <= seen_q | response_mask;
                    if (read_a_complete) begin
                        if (binary_op && !r_dual_read) begin
                            if (chain_vector) begin
                                pending_q <= read_b_mask_q;
                                seen_q <= '0;
                                state <= ST_ISSUE_B;
                            end else state <= ST_PREP_B;
                        end else state <= ST_CALC;
                    end
                end
                ST_PREP_B: begin
                    pending_q <= src1_mask;
                    seen_q <= {BANKS{1'b0}};
                    state <= ST_ISSUE_B;
                end
                ST_ISSUE_B: begin
                    pending_q <= pending_q & ~accepted_mask;
                    seen_q <= seen_q | response_mask;
                    if ((pending_q & ~accepted_mask) == {BANKS{1'b0}})
                        state <= ST_WAIT_B;
                end
                ST_WAIT_B: begin
                    seen_q <= seen_q | response_mask;
                    if (read_b_complete) state <= ST_CALC;
                end
                ST_CALC: begin
                    // Advance indices while this chunk's write metadata is captured.
                    // Its word count stays live until all addressed banks accept the write.
                    last_chunk <= chunk_at_row_end && (!r_copy2d || r_row_index==r_rows-16'd1);
                    if(r_copy2d) begin
                        if(chunk_at_row_end) begin
                            r_row_index<=r_row_index+1'b1;
                            r_col_index<=0;
                            next_chunk_count<=copy_chunk({16'd0,r_length},0,r_transpose,r_tile_shift,
                                (r_src0_base>=SRAM3_BASE_BYTES)||(r_dst_base>=SRAM3_BASE_BYTES),allow_word_pair_q);
                        end else begin
                            r_col_index<=r_col_index+r_chunk_count;
                            next_chunk_count<=copy_chunk(remaining_after_chunk,r_col_index+{12'd0,r_chunk_count},
                                r_transpose,r_tile_shift,
                                (r_src0_base>=SRAM3_BASE_BYTES)||(r_dst_base>=SRAM3_BASE_BYTES),allow_word_pair_q);
                        end
                    end else begin
                        r_index<=r_index+r_chunk_count;
                        next_chunk_count <= (LANES==1 && allow_word_pair_q && remaining_after_chunk>=2) ? 2 :
                                            (remaining_after_chunk>=LANES ? LANES : remaining_after_chunk[3:0]);
                    end
                    result_q <= computed_values;
                    pending_q <= dst_mask;
                    state <= (pair_word && !r_copy2d) ? ST_CALC_HIGH :
                        ((!r_copy2d && r_opcode==OP_ADD) ? ST_ADD_FIN : ST_ISSUE_W);
                end
                ST_CALC_HIGH: begin
                    if(r_opcode==OP_ADD) begin
                        result_q<=computed_values;
                        state<=ST_ADD_FIN;
                    end else begin
                        high_result<=computed_values[15:0];
                        state<=ST_ISSUE_W;
                    end
                end
                ST_ADD_FIN: begin
                    if(pair_word) high_result<=computed_values[15:0];
                    else result_q<=computed_values;
                    state<=ST_ISSUE_W;
                end
                ST_ISSUE_W: begin
                    pending_q <= pending_q & ~accepted_mask;
                    if ((pending_q & ~accepted_mask) == {BANKS{1'b0}})begin
                        r_chunk_count<=next_chunk_count;
                        if (chain_next) begin
                            r_dual_read <= ((src0_mask & src1_mask)=='0);
                            pending_q <= ((src0_mask & src1_mask)=='0) ?
                                source_union_mask : src0_mask;
                            seen_q <= '0;
                            state <= ST_ISSUE_A;
                        end else state<=last_chunk ? ST_DONE : ST_PREP_A;
                    end
                end
                ST_DONE: state <= ST_IDLE;
                default: state <= ST_IDLE;
            endcase
        end
    end

    assign fp_cmd_ready = (state == ST_IDLE);
    assign fp_busy = (state != ST_IDLE);
    assign fp_done = (state == ST_DONE);

    generate if (FORMAT_ENABLE != 0 && ROW_UNIT_ID==0) begin : g_conversion
        wire fmt_busy, fmt_done, fmt_valid, fmt_write;
        wire [BYTE_AW-1:0] fmt_address;
        wire [31:0] fmt_data;
        wire [3:0] fmt_mask;
        wire old_busy,old_done,old_valid,old_write,old_error;
        wire [BYTE_AW-1:0] old_address;
        wire [31:0] old_data;
        wire [3:0] old_mask;
        wire [1:0] kv_operation=format_control[14:13];
        wire [31:0] byte_address = {{(32-BYTE_AW){1'b0}}, fmt_address};
        wire [4:0] bank = physical_bank(byte_address);
        wire [AW-1:0] bank_row = physical_row(byte_address);
        wire aux_valid;
        wire [BYTE_AW-1:0] aux_address;
        wire [31:0] aux_byte_address={{(32-BYTE_AW){1'b0}},aux_address};
        wire [4:0] aux_bank=physical_bank(aux_byte_address);
        wire [AW-1:0] aux_row=physical_row(aux_byte_address);
        wire aux_active=format_select && kv_operation==2'd0 && aux_valid;
        wire aux_ready=aux_active && spm_ready[aux_bank] &&
            !(fmt_valid && bank==aux_bank);
        wire store_valid;
        wire [BYTE_AW-1:0] store_address;
        wire [31:0] store_data;
        wire [3:0] store_mask;
        wire [31:0] store_byte_address={{(32-BYTE_AW){1'b0}},store_address};
        wire [4:0] store_bank=physical_bank(store_byte_address);
        wire [AW-1:0] store_row=physical_row(store_byte_address);
        wire format_primary_allowed=!fmt_write || write_credit;
        wire store_routed=format_select && kv_operation==2'd0 && store_valid && write_credit &&
            !(fmt_valid && bank==store_bank) && !(aux_active && aux_bank==store_bank);
        wire store_ready=store_routed && spm_ready[store_bank];
        reg [2:0] aux_pending;
        wire [4:0] aux_response_bank;
        wire aux_response_valid=(aux_pending!=3'd0) && spm_rvalid[aux_response_bank];
        reg [2:0] pending_read;
        wire [4:0] response_bank;
        wire accept_request = format_select && fmt_valid && format_primary_allowed && spm_ready[bank];
        wire response_valid = (pending_read!=3'd0) && spm_rvalid[response_bank];
        wire accept_read=accept_request && !fmt_write;

        // Vector and format commands own the unit in separate intervals.
        // Capture the active bank when its read is issued, then reuse the
        // same SRAM return multiplexer without adding a response cycle.
        if (SHARE_READ_PORTS) begin : g_shared_response
            assign fmt_primary_read=accept_read;
            assign fmt_aux_read=aux_ready;
            assign fmt_primary_bank=bank;
            assign fmt_aux_bank=aux_bank;
            assign response_bank=shared_primary_bank;
            assign aux_response_bank=shared_aux_bank;
        end else begin : g_format_response_tags
            reg [4:0] primary_q,aux_q;
            always @(posedge clk or negedge rst_n) begin
                if(!rst_n) begin primary_q<=0;aux_q<=0;end
                else begin
                    if(accept_read)primary_q<=bank;
                    if(aux_ready)aux_q<=aux_bank;
                end
            end
            assign response_bank=primary_q;
            assign aux_response_bank=aux_q;
        end
        wire [31:0] format_rsp_word=shared_primary_word;
        wire [31:0] format_aux_word=shared_aux_word;
        wire format_response_valid, format_aux_valid;
        wire [31:0] format_response_data, format_aux_data;
        if (SHARE_READ_PORTS) begin : g_response_pipe
            reg primary_valid_q,aux_valid_q;
            reg [31:0] primary_data_q,aux_data_q;
            // Credits track the scratchpad handshake. The consumer sees the
            // same response order with one extra stage on each return port.
            always @(posedge clk or negedge rst_n) begin
                if(!rst_n)begin primary_valid_q<=1'b0;aux_valid_q<=1'b0;end
                else begin primary_valid_q<=response_valid;aux_valid_q<=aux_response_valid;end
            end
            always @(posedge clk) begin
                if(response_valid)primary_data_q<=format_rsp_word;
                if(aux_response_valid)aux_data_q<=format_aux_word;
            end
            assign format_response_valid=primary_valid_q;
            assign format_aux_valid=aux_valid_q;
            assign format_response_data=primary_data_q;
            assign format_aux_data=aux_data_q;
        end else
        begin : g_response_direct
            assign format_response_valid=response_valid;
            assign format_aux_valid=aux_response_valid;
            assign format_response_data=format_rsp_word;
            assign format_aux_data=format_aux_word;
        end

        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                pending_read <= 3'd0;
            end else begin
                case({accept_read,response_valid})
                    2'b10: pending_read<=pending_read+3'd1;
                    2'b01: pending_read<=pending_read-3'd1;
                    default: pending_read<=pending_read;
                endcase
            end
        end
        always @(posedge clk or negedge rst_n) begin
            if(!rst_n)begin
                aux_pending<=3'd0;
            end else begin
                case({aux_ready,aux_response_valid})
                    2'b10: aux_pending<=aux_pending+3'd1;
                    2'b01: aux_pending<=aux_pending-3'd1;
                    default: aux_pending<=aux_pending;
                endcase
            end
        end
    // synthesis translate_off
        always @(posedge clk) if(rst_n) begin
            if(accept_read && pending_read!=3'd0 && response_bank!=bank)
                $fatal(1,"VPU format changed banks with outstanding data reads");
            if(aux_ready && aux_pending!=3'd0 && aux_response_bank!=aux_bank)
                $fatal(1,"VPU format changed banks with outstanding scale reads");
            if((accept_read && pending_read==3'd7 && !response_valid) ||
               (aux_ready && aux_pending==3'd7 && !aux_response_valid))
                $fatal(1,"VPU format read credit overflow");
            if(store_routed && fmt_valid && fmt_write)
                $fatal(1,"VPU dispatched two write payloads");
        end
    // synthesis translate_on

        format_engine #(
            .ADDR_W(BYTE_AW), .SPM_BYTES(SPM_LINES*64),
            .DST_BYTES(SRAM3_BASE_BYTES), .ROW_INDEX(-1)
            ,.PRODUCER_AMAX(1)
            ,.PARALLEL_DEQUANT_READ(1)
            ,.STREAM_DEQUANT_READ(1)
            ,.PIPELINED_DEQUANT(1)
            ,.PIPELINED_QUANT(1)
            ,.PIPELINED_STORE(1)
            ,.STREAM_QUANT_READ(1),.SRAM0_BYTES(SRAM1_BASE_BYTES),.SRAM1_END(SRAM2_BASE_BYTES)
            ,.STREAM_QUANT_SCAN(1)
        ) u_conversion (.scalar_req,.scalar_rsp,
            .clk(clk), .rst_n(rst_n),
            .row_index(row_index),
            .start(cmd_valid && format_select && !fmt_busy && kv_operation==2'd0),
            .mode(format_control[4:3]), .dynamic_scale(format_control[5]),
            .src_layout(format_control[7:6]), .dst_layout(format_control[9:8]),
            .strided(format_control[10]), .parallel_row(format_control[11]),
            .packed_split(format_control[12]),
            .source_stride(cmd_K), .destination_stride(cmd_imm),
            .width(length), .rows(format_control[2:0]),
            .source(src0_base), .destination(dst_base),
            .row_scales(format_row_scales), .channel_scales(format_channel_scales),
            .producer_amax_requested(format_control[15]),
            .producer_amax_valid(producer_amax_valid), .producer_amax(producer_amax),
            .busy(old_busy), .done(old_done), .error(old_error), .debug_state(),
            .req_valid(old_valid), .req_ready(format_select && kv_operation==2'd0 &&
                format_primary_allowed && spm_ready[bank]),
            .req_write(old_write), .req_addr(old_address), .req_wdata(old_data),
            .req_wmask(old_mask), .rsp_valid(format_response_valid && kv_operation==2'd0),
            .rsp_data(format_response_data),
            .aux_valid(aux_valid), .aux_address(aux_address), .aux_ready(aux_ready),
            .aux_rsp_valid(format_aux_valid), .aux_rsp_data(format_aux_data),
            .store_valid(store_valid),.store_ready(store_ready),.store_address(store_address),
            .store_data(store_data),.store_mask(store_mask)
        );

        assign {fmt_busy,fmt_done,fmt_valid,fmt_write,format_error,fmt_address,fmt_data,fmt_mask} =
            {old_busy,old_done,old_valid,old_write,old_error,old_address,old_data,old_mask};

        assign cmd_ready = format_select ? !fmt_busy : fp_cmd_ready;
        assign busy = format_select ? fmt_busy : fp_busy;
        assign done = format_select ? fmt_done : fp_done;
        for (genvar b = 0; b < BANKS; b = b + 1) begin : g_bank
            wire selected = fmt_valid && format_primary_allowed && bank == b;
            wire aux_selected = aux_active && aux_bank == b;
            wire writeback_selected=store_routed && store_bank==b;
            assign spm_valid[b] = format_select ? selected || aux_selected || writeback_selected : fp_spm_valid[b];
            assign spm_write[b] = format_select ? (fmt_write && selected) || writeback_selected : fp_spm_write[b];
            assign spm_select[2*b+:2] = format_select ?
                (selected ? 2'd0 : aux_selected ? 2'd1 : 2'd2) : fp_select[2*b+:2];
        end
        assign spm_rows = format_select ? {store_row,aux_row,bank_row} : fp_rows;
        assign spm_wdata = format_select ? (store_routed ? store_data : fmt_data) : fp_spm_wdata;
        assign spm_wmask = format_select ? (store_routed ? store_mask : fmt_mask) : fp_spm_wmask;
    // synthesis translate_off
        always @(posedge clk) if(rst_n && !$onehot0(spm_valid & spm_write))
            $fatal(1,"Multiple payloads from one VPU");
    // synthesis translate_on
    end else begin : g_fp16_only
        assign scalar_req=0;
        assign fmt_primary_read=0;
        assign fmt_aux_read=0;
        assign fmt_primary_bank=0;
        assign fmt_aux_bank=0;
        assign cmd_ready = fp_cmd_ready;
        assign busy = fp_busy;
        assign done = fp_done;
        assign spm_valid = fp_spm_valid;
        assign spm_write = fp_spm_write;
        assign spm_rows = fp_rows;
        assign spm_select = fp_select;
        assign spm_wdata = fp_spm_wdata;
        assign spm_wmask = fp_spm_wmask;
        assign format_error = 1'b0;
    end endgenerate

endmodule

`default_nettype wire
