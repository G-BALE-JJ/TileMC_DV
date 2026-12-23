// U50 fixed SFU/VPU interface. Four row units, 32-bit words.
`include "accel_defs.vh"
// Tiny-NPU operator wrapper. The SRAM ports below are logical access ports;
// this module contains no storage and does not create a private SFU memory.
`default_nettype none

module sfu_unit #(
    parameter integer SPM_LINES = 2065,
    parameter integer SPM_AW = $clog2(SPM_LINES),
    parameter integer SPM_BYTE_AW = $clog2(SPM_LINES*64),
    parameter integer SPM_BANKS = 25,
    parameter integer SPM_BANK_AW = 12,
    parameter integer SRAM0_LINES = 608,
    parameter integer SRAM1_LINES = 360,
    parameter integer SRAM2_LINES = 1056,
    parameter integer ROW_UNIT = -1,
    parameter integer DYNAMIC_ROW = 0,
    parameter integer SCALAR_ENABLE = 1,
    parameter integer LUT256_ENABLE = 0,
    parameter integer VEC_ROW_LANES = 2,
    parameter integer COMPACT_WRITE = 0,
    parameter integer COPY2D_ENABLE = 1,
    parameter integer SRAM_READ_EXTRA_CYCLE=0,
    parameter integer FORMAT_ENABLE=0
) (
    output wire [100:0] scalar_req,input wire [18:0] scalar_rsp,
    output wire [31:0] add_left,add_right, output wire add_enable,
    input wire [31:0] add_return,
    input wire logic        clk,
    input wire logic        rst_n,

    input wire logic        cmd_valid,
    output logic        cmd_ready,
    input wire logic [2:0]  cmd_op,
    input wire logic [15:0] cmd_length,
    input wire logic [SPM_BYTE_AW-1:0] cmd_src0_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_src1_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_dst_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_gamma_base,
    input wire logic [15:0] cmd_format_control,
    input wire logic cmd_rope_split_half,
    input wire logic cmd_silu_mul,
    output wire format_error,
    input wire logic cmd_rms_accurate,
    input wire logic cmd_lut_accurate,
    output wire [15:0] precise_address, input wire [15:0] precise_word,
    input wire logic [SPM_BYTE_AW-1:0] cmd_beta_base,
    input wire logic [15:0] cmd_scale_factor, // IEEE-754 binary16
    input wire logic        cmd_causal_mask_en,
    input wire logic [15:0] cmd_causal_limit,
    input wire logic        cmd_row_interleaved,
    input wire logic [2:0]  cmd_row_index,
    input wire logic        cmd_serial_rows,
    input wire logic        consume_amax,
    input wire logic        shared_amax_valid,
    input wire logic [14:0] shared_amax,
    output wire [3:0]       row_amax_valid,
    output wire [59:0]      row_amax,
    input wire logic        eight_rows,
    input wire logic [1:0]  cmd_vec_opcode,
    input wire logic [15:0] cmd_vec_scale_fp16, // IEEE-754 binary16 scalar
    input wire logic [15:0] cmd_vec_M,
    input wire logic [15:0] cmd_vec_K,
    input wire logic [15:0] cmd_vec_imm,
    input wire logic [15:0] cmd_vec_src0_offset,
    input wire logic [15:0] cmd_vec_dst_offset,
    input wire logic [1:0]  cmd_vec_transpose,

    input wire logic [15:0] cmd_rope_num_rows,
    input wire logic [15:0] cmd_rope_head_dim,
    input wire logic [15:0] cmd_rope_pos_offset,
    input wire logic [SPM_BYTE_AW-1:0] cmd_rope_sin_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_rope_cos_base,

    output logic        busy,
    output logic        done,

    // SRAM addresses remain byte addresses (FP16 elements are two bytes apart),
    // while each read/write data transaction carries one complete FP16 word.
    // The two read ports address independent banks/ports.
    output logic        sram_rd0_en,
    output logic [SPM_BYTE_AW-1:0] sram_rd0_addr,
    input wire sram_rd0_upper,
    output logic        sram_rd1_en,
    output logic [SPM_BYTE_AW-1:0] sram_rd1_addr,
    input wire sram_rd1_upper,
    output logic        sram_wr_en,
    output logic [SPM_BYTE_AW-1:0] sram_wr_addr,
    output wire [31:0] sram_wr_word,
    input wire [31:0] sram_rd0_word,sram_rd1_word,
    output logic sram_wr_pair,

    // Physical SPM boundary: one independent request/data/address slice per
    // original 32-bit bank. No 512-bit line interface leaves this SFU top.
    output logic [SPM_BANKS-1:0]            spm_bank_valid,
    input  wire logic [SPM_BANKS-1:0]       spm_bank_ready,
    input  wire logic                       spm_write_credit,
    output logic [SPM_BANKS-1:0]            spm_bank_write,
    output wire [3*SPM_BANK_AW-1:0] spm_rows,
    output wire [2*SPM_BANKS-1:0] spm_select,
    output wire [31:0] spm_bank_wdata,
    output wire [3:0] spm_bank_wmask,
    input  wire logic [SPM_BANKS-1:0]       spm_bank_rvalid,
    input wire [127:0] spm_bank_rdata,
    output wire [9:0] spm_read_tags
);
    // Both scalar and packed operations consume the same selected word.
    // The selector follows the response tag, including stalled reads.
    wire [15:0] sram_rd0_data = sram_rd0_upper ? sram_rd0_word[31:16] : sram_rd0_word[15:0];
    wire [15:0] sram_rd1_data = sram_rd1_upper ? sram_rd1_word[31:16] : sram_rd1_word[15:0];
    logic [15:0] sram_wr_data, sram_wr_high;
    assign sram_wr_word = {sram_wr_high,sram_wr_data};


    localparam logic [2:0] OP_SOFTMAX  = 3'd0;
    localparam logic [2:0] OP_RMSNORM  = 3'd2;
    localparam logic [2:0] OP_SILU     = 3'd4;
    localparam logic [2:0] OP_ROPE     = 3'd5;
    localparam logic [2:0] OP_VECTOR   = 3'd6;

    localparam logic [2:0] OP_FORMAT = 3'd7;
    wire vector_command = cmd_op == OP_VECTOR || (FORMAT_ENABLE && cmd_op == OP_FORMAT);

    logic       active;
    logic [2:0] active_op;
    logic       selected_ready;

    logic softmax_ready, softmax_busy, softmax_done;
    logic softmax_rd_en, softmax_wr_en;
    logic [SPM_BYTE_AW-1:0] softmax_rd_addr, softmax_wr_addr;
    logic [15:0] softmax_wr_data;


    logic rmsnorm_ready, rmsnorm_busy, rmsnorm_done;
    logic rmsnorm_rd0_en, rmsnorm_rd1_en, rmsnorm_wr_en;
    logic [SPM_BYTE_AW-1:0] rmsnorm_rd0_addr, rmsnorm_rd1_addr, rmsnorm_wr_addr;
    logic [15:0] rmsnorm_wr_data;
    wire rmsnorm_wr_pair;
    wire [15:0] rmsnorm_wr_high;

    logic silu_ready, silu_busy, silu_done;
    logic silu_rd_en, silu_wr_en;
    logic [SPM_BYTE_AW-1:0] silu_rd_addr, silu_wr_addr;
    logic [15:0] silu_wr_data;
    wire silu_wr_pair;
    wire [15:0] silu_wr_high;
    wire silu_rd1_en,silu_mul_valid;
    wire [SPM_BYTE_AW-1:0] silu_rd1_addr;
    wire [15:0] silu_mul_a,silu_mul_b,silu_mul_result;

    logic rope_ready, rope_busy, rope_done;
    logic rope_rd0_en, rope_rd1_en, rope_wr_en;
    logic [SPM_BYTE_AW-1:0] rope_rd0_addr, rope_rd1_addr, rope_wr_addr;
    logic [15:0] rope_wr_data;
    wire rope_wr_pair;
    wire [15:0] rope_wr_high;

    logic vec_ready, vec_busy, vec_done;

    always_comb begin
        selected_ready = 1'b0;
        case (cmd_op)
            OP_SOFTMAX:   selected_ready = softmax_ready;
            OP_RMSNORM:   selected_ready = rmsnorm_ready;
            OP_SILU:      selected_ready = silu_ready;
            OP_ROPE:      selected_ready = rope_ready;
            OP_VECTOR:    selected_ready = vec_ready;
            OP_FORMAT:    selected_ready = FORMAT_ENABLE && vec_ready;
            default:      selected_ready = 1'b0;
        endcase
    end

    assign cmd_ready = !active && selected_ready;
    assign busy = active;

    always_comb begin
        done = 1'b0;
        case (active_op)
            OP_SOFTMAX:   done = softmax_done;
            OP_RMSNORM:   done = rmsnorm_done;
            OP_SILU:      done = silu_done;
            OP_ROPE:      done = rope_done;
            OP_VECTOR:    done = vec_done;
            OP_FORMAT:    done = FORMAT_ENABLE && vec_done;
            default:      done = 1'b0;
        endcase
        done = done && active;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active    <= 1'b0;
            active_op <= OP_SOFTMAX;
        end else if (cmd_valid && cmd_ready) begin
            active    <= 1'b1;
            active_op <= cmd_op;
        end else if (done) begin
            active <= 1'b0;
        end
    end

    generate
        if (1) begin : g_no_scalar_engines
            assign precise_address=16'd0;
            assign softmax_ready = 1'b1;
            assign softmax_busy = 1'b0;
            assign softmax_done = 1'b0;
            assign softmax_rd_en = 1'b0;
            assign softmax_rd_addr = '0;
            assign softmax_wr_en = 1'b0;
            assign softmax_wr_addr = '0;
            assign softmax_wr_data = '0;


            assign rmsnorm_ready = 1'b1;
            assign rmsnorm_busy = 1'b0;
            assign rmsnorm_done = 1'b0;
            assign rmsnorm_rd0_en = 1'b0;
            assign rmsnorm_rd0_addr = '0;
            assign rmsnorm_rd1_en = 1'b0;
            assign rmsnorm_rd1_addr = '0;
            assign rmsnorm_wr_en = 1'b0;
            assign rmsnorm_wr_addr = '0;
            assign rmsnorm_wr_data = '0;
            assign rmsnorm_wr_pair = 1'b0;
            assign rmsnorm_wr_high = '0;

            assign silu_ready = 1'b1;
            assign silu_busy = 1'b0;
            assign silu_done = 1'b0;
            assign silu_rd_en = 1'b0;
            assign silu_rd_addr = '0;
            assign silu_wr_en = 1'b0;
            assign silu_wr_addr = '0;
            assign silu_wr_data = '0;
            assign silu_wr_pair=1'b0;
            assign silu_wr_high='0;
            assign silu_rd1_en=1'b0;
            assign silu_rd1_addr='0;
            assign silu_mul_valid=1'b0;
            assign silu_mul_a='0;
            assign silu_mul_b='0;

            assign rope_ready = 1'b1;
            assign rope_busy = 1'b0;
            assign rope_done = 1'b0;
            assign rope_rd0_en = 1'b0;
            assign rope_rd0_addr = '0;
            assign rope_rd1_en = 1'b0;
            assign rope_rd1_addr = '0;
            assign rope_wr_en = 1'b0;
            assign rope_wr_addr = '0;
            assign rope_wr_data = '0;
            assign rope_wr_pair=1'b0;
            assign rope_wr_high='0;
        end
    endgenerate

    wire producer_amax_valid;
    wire [14:0] producer_amax;
    wire mul_sample_valid;
    wire [14:0] mul_sample_low,mul_sample_high;
    if (FORMAT_ENABLE && COMPACT_WRITE) begin : g_producer_amax
        localparam integer AMAX_ROWS = DYNAMIC_ROW ? 4 : 1;
        wire [1:0] amax_row = DYNAMIC_ROW ? cmd_row_index[1:0] : 2'd0;
        reg producing, nonfinite;
        reg [AMAX_ROWS-1:0] available;
        reg sample_valid_q;
        reg [14:0] sample_low_q,sample_high_q;
        reg [14:0] maximum [0:AMAX_ROWS-1];
        reg [SPM_BYTE_AW-1:0] produced_base [0:AMAX_ROWS-1];
        reg [15:0] produced_width [0:AMAX_ROWS-1];
        wire command_fire=cmd_valid && cmd_ready;
        wire scalar_producer_start=cmd_op==OP_RMSNORM
            || (cmd_op==OP_SILU && cmd_silu_mul)
            ;
        wire multiply_start=cmd_op==OP_VECTOR && cmd_vec_opcode==2'd1;
        wire scalar_sample=active && (
            (active_op==OP_RMSNORM && rmsnorm_wr_en)
            || (active_op==OP_SILU && silu_wr_en)
            );
        wire vec_sample=active && active_op==OP_VECTOR && mul_sample_valid;
        wire [14:0] scalar_mag=active_op==OP_RMSNORM ? rmsnorm_wr_data[14:0] : silu_wr_data[14:0];
        wire [14:0] pair_max=sample_low_q>sample_high_q ? sample_low_q : sample_high_q;
        wire sample_nonfinite=pair_max[14:10]==5'd31;
        always_ff @(posedge clk) begin
            sample_low_q<=active_op==OP_VECTOR ? mul_sample_low : scalar_mag;
            sample_high_q<=active_op==OP_VECTOR ? mul_sample_high :
                ((active_op==OP_RMSNORM && rmsnorm_wr_pair) ? rmsnorm_wr_high[14:0] :
                ((active_op==OP_SILU && silu_wr_pair) ? silu_wr_high[14:0] : 15'd0)
                )
                ;
        end

        assign producer_amax_valid=available[amax_row] &&
            produced_base[amax_row]==cmd_src0_base && produced_width[amax_row]==cmd_length;
        assign producer_amax=maximum[amax_row];
        for (genvar row=0; row<4; row=row+1) begin : g_export_amax
            if (row<AMAX_ROWS) begin
                assign row_amax_valid[row]=available[row] &&
                    produced_base[row]==cmd_src0_base && produced_width[row]==cmd_length;
                assign row_amax[row*15+:15]=maximum[row];
            end else begin
                assign row_amax_valid[row]=1'b0;
                assign row_amax[row*15+:15]=15'd0;
            end
        end
        always @(posedge clk or negedge rst_n) begin
            if(!rst_n)begin
                producing<=1'b0; available<='0; nonfinite<=1'b0;
                sample_valid_q<=1'b0;
                for (integer row=0; row<AMAX_ROWS; row=row+1) begin
                    maximum[row]<=15'd0; produced_base[row]<='0; produced_width[row]<=16'd0;
                end
            end else if(consume_amax)begin
                // The shared engine latches this row's maximum on this edge.
                available<=0;
            end else if(command_fire)begin
                producing<=(scalar_producer_start || multiply_start) && cmd_row_interleaved && !eight_rows;
                // A parallel command consumes or invalidates all cached rows.
                if (DYNAMIC_ROW && !cmd_serial_rows) available<='0;
                else available[amax_row]<=1'b0;
                nonfinite<=1'b0; maximum[amax_row]<=15'd0;
                sample_valid_q<=1'b0;
                produced_base[amax_row]<=cmd_dst_base; produced_width[amax_row]<=cmd_length;
            end else if(producing)begin
                sample_valid_q<=scalar_sample || vec_sample;
                if(sample_valid_q)begin
                    if(pair_max>maximum[amax_row])maximum[amax_row]<=pair_max;
                    if(sample_nonfinite)nonfinite<=1'b1;
                end
                if(done)begin
                    available[amax_row]<=!nonfinite && !(sample_valid_q && sample_nonfinite);
                    producing<=1'b0;
                end
            end
        end
    end else begin : g_no_producer_amax
        assign producer_amax_valid=1'b0;
        assign producer_amax=15'd0;
        assign row_amax_valid='0;
        assign row_amax='0;
    end

    // Every SFU Unit contains its own VPU engine. In the eight-row top each
    // unit owns one result bank and processes one row (two FP16 values/word).
    vec_engine #(.SPM_LINES(SPM_LINES), .AW(SPM_BANK_AW),
                 .BYTE_AW(SPM_BYTE_AW),
                 .LANES((ROW_UNIT < 0) ? 8 : VEC_ROW_LANES), .BANKS(SPM_BANKS), .COMPACT_WRITE(COMPACT_WRITE),
                 .FORMAT_ENABLE(FORMAT_ENABLE),
                 .ROW_UNIT(ROW_UNIT), .DYNAMIC_ROW(DYNAMIC_ROW), .SRAM0_LINES(SRAM0_LINES),
                 .SRAM1_LINES(SRAM1_LINES), .SRAM2_LINES(SRAM2_LINES)) u_vec (.scalar_req,.scalar_rsp,.add_left,.add_right,.add_enable,.add_return,
        .clk(clk), .rst_n(rst_n),
        .cmd_valid(cmd_valid && !active && vector_command),
        .format_select(cmd_op == OP_FORMAT), .format_control(cmd_format_control),
        .producer_amax_valid(shared_amax_valid),
        .producer_amax(shared_amax),
        .format_row_scales(cmd_gamma_base), .format_channel_scales(cmd_beta_base),
        .format_error(format_error),
        .mul_sample_valid(mul_sample_valid),.mul_sample_low(mul_sample_low),.mul_sample_high(mul_sample_high),
        .cmd_ready(vec_ready), .opcode(cmd_vec_opcode), .length(cmd_length),
        .src0_base(cmd_src0_base), .src1_base(cmd_src1_base), .dst_base(cmd_dst_base),
        .scale_fp16(cmd_vec_scale_fp16),
        .copy2d_mode(COPY2D_ENABLE && cmd_vec_opcode == `ACCEL_FP16_VEC_COPY2D), .cmd_M(cmd_vec_M),
        .cmd_K(cmd_vec_K), .cmd_imm(cmd_vec_imm),
        .cmd_src0_offset(cmd_vec_src0_offset),
        .cmd_dst_offset(cmd_vec_dst_offset), .cmd_transpose(cmd_vec_transpose),
        .eight_rows(eight_rows), .row_interleaved(cmd_row_interleaved), .row_index(cmd_row_index),
        .spm_valid(spm_bank_valid), .spm_ready(spm_bank_ready),
        .spm_write_credit(spm_write_credit),
        .spm_write(spm_bank_write), .spm_rows,.spm_select,
        .spm_wdata(spm_bank_wdata), .spm_wmask(spm_bank_wmask),
        .spm_rvalid(spm_bank_rvalid), .spm_rdata(spm_bank_rdata),.spm_read_tags,
        .scalar_mul_valid(silu_mul_valid), .scalar_mul_a(silu_mul_a), .scalar_mul_b(silu_mul_b),
        .scalar_mul_result(silu_mul_result),
        .busy(vec_busy), .done(vec_done)
    );

    always_comb begin
        sram_rd0_en      = 1'b0;
        sram_rd0_addr    = 16'd0;
        sram_rd1_en      = 1'b0;
        sram_rd1_addr    = 16'd0;
        sram_wr_en       = 1'b0;
        sram_wr_addr     = 16'd0;
        sram_wr_data     = 16'd0;
        sram_wr_pair     = 1'b0;
        sram_wr_high     = 16'd0;
        if (active) begin
            case (active_op)
                OP_SOFTMAX: begin
                    sram_rd0_en     = softmax_rd_en;
                    sram_rd0_addr   = softmax_rd_addr;
                    sram_wr_en      = softmax_wr_en;
                    sram_wr_addr    = softmax_wr_addr;
                    sram_wr_data    = softmax_wr_data;
                end
                OP_RMSNORM: begin
                    sram_rd0_en   = rmsnorm_rd0_en;
                    sram_rd0_addr = rmsnorm_rd0_addr;
                    sram_rd1_en   = rmsnorm_rd1_en;
                    sram_rd1_addr = rmsnorm_rd1_addr;
                    sram_wr_en    = rmsnorm_wr_en;
                    sram_wr_addr  = rmsnorm_wr_addr;
                    sram_wr_data  = rmsnorm_wr_data;
                    sram_wr_pair = rmsnorm_wr_pair;
                    sram_wr_high = rmsnorm_wr_high;
                end
                OP_SILU: begin
                    sram_rd0_en   = silu_rd_en;
                    sram_rd0_addr = silu_rd_addr;
                    sram_rd1_en   = silu_rd1_en;
                    sram_rd1_addr = silu_rd1_addr;
                    sram_wr_en    = silu_wr_en;
                    sram_wr_addr  = silu_wr_addr;
                    sram_wr_data  = silu_wr_data;
                    sram_wr_pair  = silu_wr_pair;
                    sram_wr_high  = silu_wr_high;
                end
                OP_ROPE: begin
                    sram_rd0_en   = rope_rd0_en;
                    sram_rd0_addr = rope_rd0_addr;
                    sram_rd1_en   = rope_rd1_en;
                    sram_rd1_addr = rope_rd1_addr;
                    sram_wr_en    = rope_wr_en;
                    sram_wr_addr  = rope_wr_addr;
                    sram_wr_data  = rope_wr_data;
                    sram_wr_pair=rope_wr_pair;
                    sram_wr_high=rope_wr_high;
                end
                OP_VECTOR: begin
                    // VEC accesses the full SPM line port directly.
                end
                default: begin end
            endcase
        end
    end


endmodule

// Eight row units each contain a VPU datapath. Scalar operator sets are
// instantiated only for the first SCALAR_UNITS rows; integrated wrappers that
// issue scalar operations one row at a time can share one set. VPU bank
// requests are arbitrated per physical bank, with identical reads multicast
// to all requesting units.
module sfu_top #(
    parameter integer SPM_LINES = 2065,
    parameter integer SPM_AW = $clog2(SPM_LINES),
    parameter integer SPM_BYTE_AW = $clog2(SPM_LINES*64),
    parameter integer SPM_BANKS = 25,
    parameter integer SPM_BANK_AW = 12,
    parameter integer SRAM0_LINES = 608,
    parameter integer SRAM1_LINES = 360,
    parameter integer SRAM2_LINES = 1056,
    parameter integer SFU_UNITS = 8,
    parameter integer SCALAR_UNITS = SFU_UNITS,
    parameter integer DELEGATE_GROUP_ARBITRATION = 0,
    parameter integer SRAM_GROUP_LANES = 8,
    parameter integer LUT256_ENABLE = 0,
    parameter integer VEC_ROW_LANES = 2,
    parameter integer SRAM_READ_EXTRA_CYCLE=0,
    parameter integer VEC_QUEUE_DEPTH=2,
    parameter integer FORMAT_ENABLE=0
) (
    output wire [100:0] scalar_req,input wire [18:0] scalar_rsp,
    output wire [127:0] add_left,add_right, output wire [3:0] add_enable,
    input wire [127:0] add_return,
    input wire logic clk, input wire logic rst_n,
    input wire logic cmd_valid, output logic cmd_ready,
    input wire logic [2:0] cmd_op, input wire logic [15:0] cmd_length,
    input wire logic [3:0] cmd_rows,
    input wire logic [SPM_BYTE_AW-1:0] cmd_src0_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_src1_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_dst_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_gamma_base,
    input wire logic [15:0] cmd_format_control,
    input wire logic cmd_rope_split_half,
    input wire logic cmd_silu_mul,
    output wire format_error,
    input wire logic cmd_rms_accurate,
    input wire logic [SPM_BYTE_AW-1:0] cmd_beta_base,
    input wire logic cmd_lut_accurate,
    input wire logic [15:0] cmd_scale_factor,
    input wire logic cmd_causal_mask_en, input wire logic [15:0] cmd_causal_limit,
    input wire logic [1:0] cmd_vec_opcode,
    input wire logic [15:0] cmd_vec_scale_fp16,
    input wire logic [15:0] cmd_vec_M, input wire logic [15:0] cmd_vec_K,
    input wire logic [15:0] cmd_vec_imm,
    input wire logic [15:0] cmd_vec_src0_offset,
    input wire logic [15:0] cmd_vec_dst_offset,
    input wire logic [1:0] cmd_vec_transpose,
    input wire logic [15:0] cmd_rope_num_rows, input wire logic [15:0] cmd_rope_head_dim,
    input wire logic [15:0] cmd_rope_pos_offset,
    input wire logic [SPM_BYTE_AW-1:0] cmd_rope_sin_base,
    input wire logic [SPM_BYTE_AW-1:0] cmd_rope_cos_base,
    output logic busy, output logic done,

    output logic [SFU_UNITS-1:0] sram_rd0_en,
    output logic [SFU_UNITS*SPM_BYTE_AW-1:0] sram_rd0_addr,
    input wire [SFU_UNITS-1:0] sram_rd0_upper,
    output logic [SFU_UNITS-1:0] sram_rd1_en,
    output logic [SFU_UNITS*SPM_BYTE_AW-1:0] sram_rd1_addr,
    input wire [SFU_UNITS-1:0] sram_rd1_upper,
    output logic [SFU_UNITS-1:0] sram_wr_en,
    output logic [SFU_UNITS*SPM_BYTE_AW-1:0] sram_wr_addr,
    output wire [SFU_UNITS*32-1:0] sram_wr_word,
    input wire [SFU_UNITS*32-1:0] sram_rd0_word,sram_rd1_word,
    output wire [SFU_UNITS-1:0] sram_wr_pair,

    output wire logic [SPM_BANKS-1:0] spm_bank_valid,
    input wire logic [SPM_BANKS-1:0] spm_bank_ready,
    output wire logic [SPM_BANKS-1:0] spm_bank_write,
    output wire [47:0] spm_row,
    output wire [27:0] spm_slot,
    output wire [127:0] spm_write_words,
    output wire [49:0] spm_writer,
    output wire [15:0] spm_bank_wmask,
    input wire logic [SPM_BANKS-1:0] spm_bank_rvalid,
    input wire [511:0] spm_bank_rdata,
    output wire [39:0] spm_read_tags
);
    localparam [2:0] OP_ROPE = 3'd5;
    localparam [2:0] OP_VECTOR = 3'd6;
    localparam [2:0] OP_FORMAT = 3'd7;
    wire format_command = FORMAT_ENABLE && cmd_op == OP_FORMAT;
    wire [SFU_UNITS-1:0] unit_format_error;
    localparam integer SPM_GROUPS = 24 / SRAM_GROUP_LANES + 1;
    localparam integer SPM_LANES_PER_GROUP = SRAM_GROUP_LANES;
    logic active;
    logic [3:0] active_rows;
    logic [SFU_UNITS-1:0] unit_cmd_ready, unit_busy, unit_done;
    logic [SFU_UNITS-1:0] unit_done_seen;
    logic [SFU_UNITS-1:0] unit_rd0_en, unit_rd1_en, unit_wr_en;
    logic [SFU_UNITS*SPM_BYTE_AW-1:0] unit_rd0_addr, unit_rd1_addr, unit_wr_addr;
    logic [SFU_UNITS*SPM_BANKS-1:0] unit_vec_valid, unit_vec_write;
    localparam bit COMPACT_VEC_WRITE=(VEC_QUEUE_DEPTH==1 && VEC_ROW_LANES==1);
    localparam integer VEC_DATA_WIDTH=(COMPACT_VEC_WRITE ? 1 : SPM_BANKS)*32;
    wire [SFU_UNITS*SPM_BANKS-1:0] unit_vec_ready;
    wire [SFU_UNITS-1:0][2:0][SPM_BANK_AW-1:0] unit_rows;
    wire [SFU_UNITS-1:0][SPM_BANKS-1:0][1:0] unit_select;
    logic [SFU_UNITS*VEC_DATA_WIDTH-1:0] unit_vec_wdata;
    wire [SFU_UNITS-1:0][3:0] unit_vec_wmask,held_mask;
    wire [SFU_UNITS*SPM_BANKS-1:0] unit_vec_rvalid;
    // Single-entry command queues cut the address/arbitration -> unit READY
    // feedback path. Responses retain the owner captured at SRAM acceptance.
    wire [SFU_UNITS*SPM_BANKS-1:0] queued_vec_valid, queued_vec_ready;
    wire [SFU_UNITS*SPM_BANKS-1:0] queued_vec_write;
    wire [SFU_UNITS*SPM_BANKS*SPM_BANK_AW-1:0] queued_vec_addr;
    wire [24:0] proposed;
    wire [24:0][15:0] proposed_addr;
    // Exactly one held write word per VPU, independent of the destination.
    row_select choose_rows(.clk,.rst_n,.present(proposed),.write(spm_bank_write),
        .address(proposed_addr),.grant(spm_bank_valid),.row(spm_row),.slot(spm_slot));
    if (SFU_UNITS!=4 || SPM_BANKS!=25 || SPM_BANK_AW!=16 ||
        VEC_QUEUE_DEPTH!=1 || VEC_ROW_LANES!=1 || !DELEGATE_GROUP_ARBITRATION)
        initial $fatal(1,"Unsupported U50 SPM configuration");
    wire [SFU_UNITS-1:0] write_occupied;
    wire [SFU_UNITS*32-1:0] held_write_data;
    assign spm_write_words=held_write_data;
    assign spm_bank_wmask=held_mask;
    if(VEC_QUEUE_DEPTH==1 && VEC_ROW_LANES==1)begin: single_writer
        for(genvar u=0;u<SFU_UNITS;u++)begin: source
            localparam BASE=u*SPM_BANKS;
            wire push=|(unit_vec_valid[BASE+:SPM_BANKS] & unit_vec_write[BASE+:SPM_BANKS] &
                        unit_vec_ready[BASE+:SPM_BANKS]);
            wire pop=|(queued_vec_valid[BASE+:SPM_BANKS] & queued_vec_write[BASE+:SPM_BANKS] &
                       queued_vec_ready[BASE+:SPM_BANKS]);
            reg occupied;
            reg [31:0] payload;
            reg [3:0] enables;
            assign held_mask[u]=enables;
            always_ff @(posedge clk or negedge rst_n)
                if(!rst_n)occupied<=0;
                else if(push)occupied<=1;
                else if(pop)occupied<=0;
            always_ff @(posedge clk) if(push) begin
                payload<=unit_vec_wdata[u*VEC_DATA_WIDTH+:32];
                enables<=unit_vec_wmask[u];
            end
            assign write_occupied[u]=occupied;
            assign held_write_data[u*32+:32]=payload;
        end
    end
    generate
        for (genvar request = 0; request < SFU_UNITS*SPM_BANKS;
             request = request + 1) begin : g_request_queue
            if(VEC_QUEUE_DEPTH==1 && VEC_ROW_LANES==1)begin:g_halfword_slot
                // One write credit holds the mask and data until retirement.
                localparam integer U=request/SPM_BANKS,L=request%SPM_BANKS;
                reg occupied, write_q;
                reg [SPM_BANK_AW-1:0] address_q;
                wire push=unit_vec_valid[request] && unit_vec_ready[request];
                wire pop=occupied && queued_vec_ready[request];
                wire [3:0] mask=unit_vec_wmask[U];
                // Read admission depends solely on the bank-slot state.
                // The unit checks its shared write slot before issuing a write.
                assign unit_vec_ready[request]=!occupied;
                assign queued_vec_valid[request]=occupied;
                assign queued_vec_addr[request*SPM_BANK_AW+:SPM_BANK_AW]=address_q;
                assign queued_vec_write[request]=write_q;
                always_ff @(posedge clk or negedge rst_n) begin
                    if (!rst_n) occupied<=1'b0;
                    else if (push) occupied<=1'b1;
                    else if (pop) occupied<=1'b0;
                end
                always_ff @(posedge clk) begin
                    if (push) begin
                        write_q<=unit_vec_write[request];
                        address_q<=unit_rows[U][unit_select[U][L]];
                    end
                end
    // synthesis translate_off
                always @(posedge clk) if (rst_n && push && unit_vec_write[request]) begin
                    if (write_occupied[request/SPM_BANKS])
                        $fatal(1,"Compact vector write issued without a payload slot");
                    if (!FORMAT_ENABLE && mask !== 4'b0011 && mask !== 4'b1100 && mask!==4'b1111)
                        $fatal(1,"Single-lane vector queue payload mismatch");
                end
    // synthesis translate_on
            end
        end
    endgenerate
    logic [SFU_UNITS-1:0] vec_read_owner_q [0:SPM_BANKS-1];
    logic [1:0] vec_rr_q [0:SPM_BANKS-1];
    logic all_units_ready, all_units_done;
    // The NICE adapter holds the command until all logical rows drain.
    localparam integer MIXED_UNITS = SFU_UNITS>1 && SCALAR_UNITS==1;
    localparam bit SHARE_COPY2D=MIXED_UNITS && SFU_UNITS==4;
    wire copy2d_command=cmd_op==OP_VECTOR && cmd_vec_opcode==`ACCEL_FP16_VEC_COPY2D;
    // One legacy formatter services successive rows. Four arithmetic
    // VPUs and all four scalar SFUs stay parallel.
    wire serial_rows = format_command || SFU_UNITS==1 ||
        (SHARE_COPY2D && copy2d_command) ||
        (MIXED_UNITS && (cmd_op==3'd0 || cmd_op==3'd2 ||
                        cmd_op==OP_ROPE || cmd_op==`ACCEL_FP16_OP_SILU));
    wire eight_rows = cmd_rows==8;
    wire two_groups = SFU_UNITS!=8 && eight_rows;
    logic upper_rows_q, restart_group;
    logic [2:0] serial_row;
    wire upper_rows = serial_rows ? serial_row[2] : upper_rows_q;
    wire [3:0] group_rows = two_groups ? 4'd4 : cmd_rows;
    wire [3:0] physical_rows = serial_rows ? 4'd1 : group_rows;
    wire [3:0] next_serial_row = {1'b0, serial_row} + 4'd1;
    wire more_rows = serial_rows ? next_serial_row < cmd_rows : two_groups && !upper_rows;
    wire paired_format=
        format_command && eight_rows;
    wire [SPM_BYTE_AW-1:0] packed_offset = upper_rows ? 16 : 0;
    logic [31:0] row_step_bytes;
    logic [SPM_BYTE_AW-1:0] unit_src0_base [0:SFU_UNITS-1];
    logic [SPM_BYTE_AW-1:0] unit_src1_base [0:SFU_UNITS-1];
    logic [SPM_BYTE_AW-1:0] unit_dst_base [0:SFU_UNITS-1];
    logic [15:0] unit_vec_m [0:SFU_UNITS-1];
    logic [15:0] unit_rope_pos [0:SFU_UNITS-1];
    logic [15:0] unit_causal_limit [0:SFU_UNITS-1];
    logic unit_row_interleaved [0:SFU_UNITS-1];

    // Parallel builds use constant row indices within each four-row group.
    function automatic [SPM_BYTE_AW-1:0] row_offset(input integer unit_index,
        input logic upper, input logic [SPM_BYTE_AW-1:0] stride);
        row_offset=unit_index*stride + (upper ? stride<<2 : 0);
    endfunction
    always_comb begin
        row_step_bytes = ((cmd_op == 3'd5) && (cmd_rope_head_dim != 0)) ?
                         ({16'd0, cmd_rope_head_dim} << 1) :
                         ({16'd0, cmd_length} << 1);
        all_units_ready = 1'b1;
        all_units_done = 1'b1;
        for (integer i = 0; i < SFU_UNITS; i = i + 1) begin
            logic [2:0] local_row, logical_row;
            local_row = serial_rows ? {1'b0, serial_row[1:0]} : i[2:0];
            logical_row = local_row + (upper_rows ? 3'd4 : 3'd0);
            unit_row_interleaved[i] = 1'b0;
            // Row units can finish on different cycles because their SPM
            // requests are arbitrated independently. Remember each one-cycle
            // done pulse instead of requiring every row to finish together.
            if (i < active_rows && !(unit_done_seen[i] || unit_done[i]))
                all_units_done = 1'b0;
            if (i < ((physical_rows == 0) ? 1 : physical_rows) && !unit_cmd_ready[i])
                all_units_ready = 1'b0;

            // Units latch their command on this same edge. Derive each row's
            // addresses directly from the live command instead of registering
            // them alongside cmd_valid; otherwise the unit captures the prior
            // command's base (zero on the first operation).
            if (copy2d_command && (!SHARE_COPY2D || i==0)) begin
                if (cmd_vec_transpose == 2'd1) begin
                    // Legacy matrix transpose: each row unit supplies one
                    // source row element and scatters to its destination row.
                    unit_src0_base[i] = cmd_src0_base + logical_row * 32'd2;
                    unit_dst_base[i] = cmd_dst_base + row_offset(local_row,upper_rows,{cmd_vec_imm,1'b0});
                end else if (cmd_vec_transpose == 2'd3) begin
                    // Tiled rows start one tile-width apart, not a full tile
                    // pitch. Children receive K=global row-count*tile-width.
                    unit_src0_base[i] = cmd_src0_base + row_offset(local_row,upper_rows,{cmd_vec_scale_fp16,1'b0});
                    unit_dst_base[i] = cmd_dst_base + row_offset(local_row,upper_rows,{cmd_vec_imm,1'b0});
                end else if (cmd_vec_transpose == 2'd2) begin
                    // Repack row-major activations to feature-pair/token-row
                    // interleave. Each unit reads one token row; all share the
                    // destination base and write a distinct physical bank.
                    unit_src0_base[i] = cmd_src0_base + row_offset(local_row,upper_rows,{cmd_vec_K,1'b0});
                    unit_dst_base[i] = cmd_dst_base + packed_offset;
                end else begin
                    unit_src0_base[i] = cmd_src0_base + row_offset(local_row,upper_rows,{cmd_vec_K,1'b0});
                    unit_dst_base[i] = cmd_dst_base + row_offset(local_row,upper_rows,{cmd_vec_imm,1'b0});
                end
                unit_vec_m[i] = 16'd1;
            end else begin
                unit_row_interleaved[i] = (cmd_rows > 4'd1) &&
                    ((cmd_op == 3'd0) || (cmd_op == 3'd2) ||
                     (cmd_op == OP_ROPE) || (cmd_op == `ACCEL_FP16_OP_SILU) ||
                     (cmd_op == OP_VECTOR));
                unit_src0_base[i] = unit_row_interleaved[i] ? cmd_src0_base + packed_offset :
                    cmd_src0_base + row_offset(local_row,upper_rows,row_step_bytes);
                unit_dst_base[i] = unit_row_interleaved[i] ? cmd_dst_base + packed_offset :
                    cmd_dst_base + row_offset(local_row,upper_rows,row_step_bytes);
                // COPY2D dispatches one row to each active SFU row unit.
                // cmd_vec_M is the global row count used to select units;
                // letting every child iterate it again duplicates rows.
                unit_vec_m[i] = (cmd_op == OP_VECTOR &&
                                 cmd_vec_opcode == `ACCEL_FP16_VEC_COPY2D) ?
                                16'd1 : cmd_vec_M;
            end
            if ((cmd_op == 3'd0) && cmd_causal_mask_en)
                unit_causal_limit[i] = cmd_causal_limit + logical_row;
            else
                unit_causal_limit[i] = cmd_causal_limit;
            unit_src1_base[i] = cmd_src1_base + (unit_row_interleaved[i] ? packed_offset : 0);
            unit_rope_pos[i] = cmd_rope_pos_offset + logical_row;
        end
    end

    wire [SFU_UNITS-1:0] active_unit_mask;
    for (genvar u = 0; u < SFU_UNITS; u = u + 1) begin : g_active_format
        assign active_unit_mask[u] = u < active_rows;
    end
    assign format_error = format_command && |(unit_format_error & active_unit_mask);
    assign busy = active;
    // A producer may finish when its last write enters a queue. Completion
    // must wait until every buffered write has actually reached the SRAM.
    wire group_drained=all_units_done && !(|queued_vec_valid) && !(|unit_vec_valid);
    logic group_drained_q;
    always_ff @(posedge clk or negedge rst_n)begin
        if(!rst_n)group_drained_q<=1'b0;
        else group_drained_q<=active && !restart_group && group_drained;
    end
    wire group_done=active && !restart_group && group_drained_q;
    wire abort_rows = (serial_rows || paired_format) && format_error;
    assign done = group_done && (!more_rows || abort_rows);
    assign cmd_ready = !active && all_units_ready &&
                       ((SFU_UNITS == 1) || (SFU_UNITS == 4) || (SFU_UNITS == 8)) &&
                       (SCALAR_UNITS >= 0) && (SCALAR_UNITS <= SFU_UNITS) &&
                       (!serial_rows || cmd_rows<=8) &&
                       ((cmd_rows == 0) || (physical_rows <= SFU_UNITS)) &&
                       (format_command || (((cmd_op == 3'd0) || (cmd_op == 3'd2)) ?
                        ((cmd_rows == 0) || (cmd_rows == 4'd1) ||
                         (((group_rows == 4'd4) || (group_rows == 4'd8)) &&
                          (physical_rows <= SCALAR_UNITS))) :
                        ((cmd_op == OP_VECTOR) ?
                         ((cmd_rows == 0) ||
                          (physical_rows <= SFU_UNITS)) :
                         (((cmd_op == OP_ROPE) || (cmd_op == `ACCEL_FP16_OP_SILU)) ?
                          ((cmd_rows == 0) ||
                           (physical_rows <= SCALAR_UNITS)) :
                          ((cmd_rows == 0) || (cmd_rows == 4'd1)))))) &&
                        ((cmd_op != OP_VECTOR) ||
                         (cmd_vec_opcode != `ACCEL_FP16_VEC_COPY2D) ||
                        ((cmd_vec_M != 0) && (cmd_vec_M <= SFU_UNITS || two_groups ||
                           (serial_rows && cmd_vec_M <= 4)) &&
                         ((cmd_vec_transpose != 2'd2) ||
                          (cmd_vec_M == 16'd4 || cmd_vec_M == 16'd8))));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active <= 1'b0;
            active_rows <= 4'd1;
            upper_rows_q <= 0; restart_group <= 0; serial_row <= 0;
            unit_done_seen <= '0;
        end else begin
            if(group_done && more_rows && !abort_rows) begin
                if (serial_rows) serial_row<=next_serial_row[2:0];
                else upper_rows_q<=1;
                restart_group<=1; unit_done_seen<='0;
            end else if(restart_group && all_units_ready) begin
                restart_group<=0; unit_done_seen<='0;
            end else if (cmd_valid && cmd_ready) begin
                upper_rows_q<=0; serial_row<=0;
                active <= 1'b1;
                unit_done_seen <= '0;
                active_rows <= serial_rows ? 4'd1 : (cmd_op == OP_VECTOR &&
                                cmd_vec_opcode == `ACCEL_FP16_VEC_COPY2D) ?
                               cmd_vec_M[3:0] : ((cmd_rows == 0) ? 4'd1 : cmd_rows);
            end else begin
                for (integer i = 0; i < SFU_UNITS; i = i + 1)
                    if (i < active_rows && unit_done[i])
                        unit_done_seen[i] <= 1'b1;
                if (done) begin active <= 1'b0; upper_rows_q <= 0; serial_row <= 0; end
            end
        end
    end

    wire [15:0] precise_addresses [0:SFU_UNITS-1], precise_words [0:SFU_UNITS-1];
    // One true dual-port synchronous ROM serves two independent row units.
    for (genvar pair=0; pair<(SCALAR_UNITS+1)/2; pair=pair+1) begin : table_pair
        // The three address ranges have different constant sign/exponent
        // bits. The generator rejects images that violate those constants.
        (* rom_style="block" *) reg [14:0] positive [0:16383];
        (* rom_style="block" *) reg [13:0] negative [0:16383];
        (* rom_style="block" *) reg [13:0] exp_data [0:16383];
        initial begin
            `ifndef SFU_LUT0_FILE
`define SFU_LUT0_FILE "lookup0.mem"
`endif
            $readmemh(`SFU_LUT0_FILE,positive);
            `ifndef SFU_LUT1_FILE
`define SFU_LUT1_FILE "lookup1.mem"
`endif
            $readmemh(`SFU_LUT1_FILE,negative);
            `ifndef SFU_LUT2_FILE
`define SFU_LUT2_FILE "lookup2.mem"
`endif
            $readmemh(`SFU_LUT2_FILE,exp_data);
        end
        for (genvar port_id=0;port_id<2;port_id=port_id+1) begin : read_port
            localparam integer UNIT=2*pair+port_id;
            if (UNIT<SCALAR_UNITS) begin
                wire [15:0] addr=precise_addresses[UNIT];
                reg [1:0] bank;
                reg [14:0] q0;
                reg [13:0] q1,q2;
                always @(posedge clk) begin
                    bank<=addr[15:14];
                    q0<=positive[addr[13:0]];
                    q1<=negative[addr[13:0]];
                    q2<=exp_data[addr[13:0]];
                end
                assign precise_words[UNIT]=bank==0 ? {1'b0,q0} :
                                          bank==1 ? {2'b10,q1} : {2'b00,q2};
            end
        end
    end
    wire [3:0] lane_valid;
    wire [3:0][14:0] lane_amax;
    wire [3:0] unit0_amax_valid;
    wire [59:0] unit0_amax;
    generate
        for (genvar g = 0; g < SFU_UNITS; g = g + 1) begin : g_sfu_unit
            // Paired conversion retains two four-token SRAM panels. Eight
            // VPUs can dispatch both panels together without repacking them.
            wire format_upper=paired_format && ((SFU_UNITS==8) ? g>=4 : upper_rows);
            wire [SPM_BYTE_AW-1:0] format_dst_base=cmd_dst_base+
                (format_upper ? ({{(SPM_BYTE_AW-16){1'b0}},cmd_vec_imm}<<6) : '0);
            wire [SPM_BYTE_AW-1:0] format_gamma_base=cmd_gamma_base+(format_upper ? 16 : 0);
            wire [15:0] format_control=paired_format ?
                {cmd_format_control[15:7],format_upper,cmd_format_control[5:3],3'd4} : cmd_format_control;
            wire [3:0] row_amax_valid;
            wire [59:0] row_amax;
            wire shared_amax_valid;
            wire [14:0] shared_amax;
            assign lane_valid[g]=row_amax_valid[0];
            assign lane_amax[g]=row_amax[14:0];
            if (g==0) begin : g_share_amax
                assign unit0_amax_valid=row_amax_valid;
                assign unit0_amax=row_amax;
            end
            if(g==0) begin: shared_format_amax
                assign shared_amax_valid=serial_row<4 && lane_valid[serial_row[1:0]];
                assign shared_amax=lane_amax[serial_row[1:0]];
            end else if (MIXED_UNITS && g>0 && g<4) begin : g_read_amax
                assign shared_amax_valid=unit0_amax_valid[g];
                assign shared_amax=unit0_amax[g*15+:15];
            end else begin : g_local_amax
                assign shared_amax_valid=1'b0;
                assign shared_amax=15'd0;
            end
            if(g>=SCALAR_UNITS) assign precise_words[g]=16'd0;
            wire [100:0] local_req;
            if(g==0)assign scalar_req=local_req;
            sfu_unit #(.SRAM_READ_EXTRA_CYCLE(SRAM_READ_EXTRA_CYCLE), .SPM_LINES(SPM_LINES), .SPM_AW(SPM_AW),
                       .SPM_BYTE_AW(SPM_BYTE_AW), .SPM_BANKS(SPM_BANKS),
                       .SPM_BANK_AW(SPM_BANK_AW),
                       .SRAM0_LINES(SRAM0_LINES), .SRAM1_LINES(SRAM1_LINES),
                       .SRAM2_LINES(SRAM2_LINES), .ROW_UNIT(g),
                       .DYNAMIC_ROW(g==0 && (SFU_UNITS==1 || MIXED_UNITS)),
                       .FORMAT_ENABLE(FORMAT_ENABLE),
                       .COPY2D_ENABLE(!SHARE_COPY2D || g==0),
                       .SCALAR_ENABLE(g < SCALAR_UNITS),
                       .LUT256_ENABLE(LUT256_ENABLE), .VEC_ROW_LANES(VEC_ROW_LANES), .COMPACT_WRITE(COMPACT_VEC_WRITE)) u_unit (.scalar_req(local_req),.scalar_rsp(g==0 ? scalar_rsp : 19'd0),
                .add_left(add_left[g*32+:32]),.add_right(add_right[g*32+:32]),
                .add_enable(add_enable[g]),.add_return(add_return[g*32+:32]),
                .clk(clk), .rst_n(rst_n),
                .precise_address(precise_addresses[g]), .precise_word(precise_words[g]),
                .cmd_valid(((cmd_valid && cmd_ready) || (restart_group && all_units_ready)) && (g < ((physical_rows == 0) ? 1 : physical_rows))),
                .cmd_ready(unit_cmd_ready[g]), .cmd_op(cmd_op), .cmd_length(cmd_length),
                .cmd_src0_base(format_command ? cmd_src0_base : unit_src0_base[g]),
                .cmd_src1_base(unit_src1_base[g]),
                .cmd_dst_base(format_command ? format_dst_base : unit_dst_base[g]),
                .cmd_gamma_base(format_command ? format_gamma_base : cmd_gamma_base),
                .cmd_format_control(format_control), .format_error(unit_format_error[g]),
                .cmd_rope_split_half(cmd_rope_split_half),
                .cmd_silu_mul(cmd_silu_mul),
                .cmd_rms_accurate(cmd_rms_accurate),
                .cmd_lut_accurate(cmd_lut_accurate),
                .cmd_beta_base(cmd_beta_base), .cmd_scale_factor(cmd_scale_factor),
                .cmd_causal_mask_en(cmd_causal_mask_en),
                .cmd_causal_limit(unit_causal_limit[g]),
                .cmd_row_interleaved(unit_row_interleaved[g]), .eight_rows(eight_rows),
                .cmd_row_index({1'b0, serial_row[1:0]}),
                .cmd_serial_rows(serial_rows),
                .consume_amax(format_command && ((cmd_valid && cmd_ready) || (restart_group && all_units_ready)) &&
                              serial_row==g && g!=0),
                .shared_amax_valid(shared_amax_valid), .shared_amax(shared_amax),
                .row_amax_valid(row_amax_valid), .row_amax(row_amax),
                .cmd_vec_opcode(cmd_vec_opcode), .cmd_vec_scale_fp16(cmd_vec_scale_fp16),
                .cmd_vec_M(unit_vec_m[g]),
                .cmd_vec_K(cmd_vec_K), .cmd_vec_imm(cmd_vec_imm),
                .cmd_vec_src0_offset(cmd_vec_src0_offset),
                .cmd_vec_dst_offset(cmd_vec_dst_offset),
                .cmd_vec_transpose(cmd_vec_transpose),
                .cmd_rope_num_rows(unit_row_interleaved[g] ? 16'd1 : cmd_rope_num_rows),
                .cmd_rope_head_dim(
                    cmd_rope_split_half ? cmd_rope_head_dim :
                    unit_row_interleaved[g] ? cmd_length : cmd_rope_head_dim),
                .cmd_rope_pos_offset(unit_rope_pos[g]),
                .cmd_rope_sin_base(cmd_rope_sin_base+packed_offset), .cmd_rope_cos_base(cmd_rope_cos_base+packed_offset),
                .busy(unit_busy[g]), .done(unit_done[g]),
                .sram_rd0_en(unit_rd0_en[g]),
                .sram_rd0_addr(unit_rd0_addr[g*SPM_BYTE_AW +: SPM_BYTE_AW]),
                .sram_rd0_upper(sram_rd0_upper[g]),
                .sram_rd1_en(unit_rd1_en[g]),
                .sram_rd1_addr(unit_rd1_addr[g*SPM_BYTE_AW +: SPM_BYTE_AW]),
                .sram_rd1_upper(sram_rd1_upper[g]),
                .sram_wr_en(unit_wr_en[g]),
                .sram_wr_addr(unit_wr_addr[g*SPM_BYTE_AW +: SPM_BYTE_AW]),
                .sram_wr_word(sram_wr_word[g*32+:32]),
                .sram_rd0_word(sram_rd0_word[g*32+:32]),
                .sram_rd1_word(sram_rd1_word[g*32+:32]),
                .sram_wr_pair(sram_wr_pair[g]),
                .spm_bank_valid(unit_vec_valid[g*SPM_BANKS +: SPM_BANKS]),
                .spm_bank_ready(unit_vec_ready[g*SPM_BANKS +: SPM_BANKS]),
                .spm_write_credit(COMPACT_VEC_WRITE ? !write_occupied[g] : 1'b1),
                .spm_bank_write(unit_vec_write[g*SPM_BANKS +: SPM_BANKS]),
                .spm_rows(unit_rows[g]),.spm_select(unit_select[g]),
                .spm_bank_wdata(unit_vec_wdata[g*VEC_DATA_WIDTH +: VEC_DATA_WIDTH]),
                .spm_bank_wmask(unit_vec_wmask[g]),
                .spm_bank_rvalid(unit_vec_rvalid[g*SPM_BANKS +: SPM_BANKS]),
                .spm_bank_rdata(spm_bank_rdata[128*g+:128]),.spm_read_tags(spm_read_tags[10*g+:10])
            );
        end
    endgenerate

    always_comb begin
        sram_rd0_en = unit_rd0_en;
        sram_rd0_addr = unit_rd0_addr;
        sram_rd1_en = unit_rd1_en;
        sram_rd1_addr = unit_rd1_addr;
        sram_wr_en = unit_wr_en;
        sram_wr_addr = unit_wr_addr;
    end

    // A local grant chooses the producer. The SRAM row arbiter must
    // also accept the word before it can retire from the producer queue.
    generate
        for (genvar bank = 0; bank < SPM_BANKS; bank = bank + 1) begin : g_bank_arb
            wire [SFU_UNITS-1:0] request_valid;
            wire [SFU_UNITS-1:0] request_write;
            wire [SPM_BANK_AW-1:0] request_addr [0:SFU_UNITS-1];

            logic [SFU_UNITS-1:0] rotated_valid;
            logic [SFU_UNITS-1:0] rotated_grant;
            logic [SFU_UNITS-1:0] bank_grant;
            logic [SFU_UNITS-1:0] bank_consumers;
            logic [SPM_BANK_AW-1:0] selected_addr;

            logic selected_write;
            logic found_request;

            for (genvar unit = 0; unit < SFU_UNITS; unit = unit + 1) begin : g_unit_req
                localparam integer REQ_IDX = unit*SPM_BANKS + bank;
                assign request_valid[unit] = queued_vec_valid[REQ_IDX];
                assign request_write[unit] = queued_vec_write[REQ_IDX];
                assign request_addr[unit] =
                    queued_vec_addr[REQ_IDX*SPM_BANK_AW +: SPM_BANK_AW];

                assign queued_vec_ready[REQ_IDX] =
                    bank_consumers[unit] && spm_bank_valid[bank] && spm_bank_ready[bank];
                assign unit_vec_rvalid[REQ_IDX] =
                    spm_bank_rvalid[bank] && vec_read_owner_q[bank][unit];

            end


            always_comb begin
                rotated_valid = (request_valid >> vec_rr_q[bank]) |
                                (request_valid << (SFU_UNITS - vec_rr_q[bank]));
                rotated_grant = '0;
                found_request = 1'b0;
                for (integer priority_idx = 0; priority_idx < SFU_UNITS;
                     priority_idx = priority_idx + 1) begin
                    if (!found_request && rotated_valid[priority_idx]) begin
                        rotated_grant[priority_idx] = 1'b1;
                        found_request = 1'b1;
                    end
                end
                bank_grant = (rotated_grant << vec_rr_q[bank]) |
                             (rotated_grant >> (SFU_UNITS - vec_rr_q[bank]));
            end

            always_comb begin
                selected_addr = '0;

                selected_write = 1'b0;
                bank_consumers = '0;
                for (integer unit_idx = 0; unit_idx < SFU_UNITS;
                     unit_idx = unit_idx + 1) begin
                    selected_addr = selected_addr |
                        (request_addr[unit_idx] & {SPM_BANK_AW{bank_grant[unit_idx]}});
                    selected_write = selected_write |
                        (request_write[unit_idx] & bank_grant[unit_idx]);
                end

                if (found_request) begin
                    for (integer unit_idx = 0; unit_idx < SFU_UNITS;
                         unit_idx = unit_idx + 1) begin
                        if (request_valid[unit_idx] &&
                            (bank_grant[unit_idx] ||
                             (!request_write[unit_idx] && !selected_write &&
                              (request_addr[unit_idx] == selected_addr))))
                            bank_consumers[unit_idx] = 1'b1;
                    end
                end
            end

            assign proposed[bank]=found_request;
            assign proposed_addr[bank]=selected_addr;
            assign spm_bank_write[bank]=selected_write;
            assign spm_writer[bank*2+:2]={bank_grant[3]|bank_grant[2],bank_grant[3]|bank_grant[1]};

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    vec_rr_q[bank] <= 2'd0;
                    vec_read_owner_q[bank] <= '0;
                end else begin
                    vec_read_owner_q[bank] <=
                        (spm_bank_valid[bank] && spm_bank_ready[bank] &&
                         !spm_bank_write[bank]) ? bank_consumers : '0;
                    if (spm_bank_valid[bank] && spm_bank_ready[bank]) begin
                        for (integer unit_idx = 0; unit_idx < SFU_UNITS;
                             unit_idx = unit_idx + 1) begin
                            if (bank_grant[unit_idx])
                                vec_rr_q[bank] <= (unit_idx == SFU_UNITS-1) ?
                                    2'd0 : unit_idx[1:0] + 1'b1;
                        end
                    end
                end
            end
        end
    endgenerate

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (rst_n && (SFU_UNITS != 1) && (SFU_UNITS != 4) && (SFU_UNITS != 8))
            $error("sfu_top requires one, four or eight row units");
    end
    // synthesis translate_on
endmodule

`default_nettype wire

// The softmax exponential argument is nonpositive after subtracting the row
// maximum. For |x|>=32 all three functions round to their limiting FP16 value.
module sfu_accurate_lookup(input wire clk,input wire exponential,input wire [15:0] operand,
                           output wire [15:0] address,input wire [15:0] lookup,output wire [15:0] value);
    wire [14:0] magnitude=operand[14:0];
    assign address={exponential ? 2'd2 : {1'b0,operand[15]}, magnitude[13:0]};
    wire [10:0] small_half=({1'b0,magnitude[10:1]}+
                            {10'd0,(!operand[15] && magnitude[0] && (|magnitude[10:1]))});
    wire [14:0] silu_small=magnitude<15'h0800 ? {4'd0,small_half} :
                                            magnitude-15'h0400;
    wire [15:0] small_value=exponential ? (magnitude<=15'h0c00 ? 16'h3c00 : 16'h3bff) :
                                             {operand[15],silu_small};
    reg [15:0] limit_value;
    reg use_limit;
    always @(posedge clk) begin
        use_limit<=magnitude>=15'h5000 || magnitude<15'h1000;
        limit_value<=magnitude<15'h1000 ? small_value : magnitude>15'h7c00 ? 16'h7e00 :
                     exponential ? 16'h0000 : operand[15] ? 16'h8000 : operand;
    end
    assign value=use_limit ? limit_value : lookup;
endmodule
