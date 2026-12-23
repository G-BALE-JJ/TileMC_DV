// U50 fixed SFU/VPU interface. Four row units, 32-bit words.
`include "accel_defs.vh"
`default_nettype none

// NICE queue adapter for the FP16 operator top. The software-visible addresses
// are 64-byte SPM line numbers; sfu_top and VEC use byte addresses internally.
// Scalar FP16 accesses select one 32-bit bank word per active row unit. VEC
// keeps its independent multi-bank request vector and can overlap disjoint
// TE banks. Row-interleaved tensors map the eight scalar units to eight banks.
module sfu_nice #(
    parameter integer SPM_LINES = 2065,
    parameter integer BANKS = 25,
    parameter integer BANK_AW = 12,
    parameter integer SRAM_GROUP_LANES = 8,
    parameter integer FORMAT_ALWAYS_ACCEPT = 0,
    parameter integer SCALAR_REQUEST_PIPE = 0,
    parameter integer SFU_UNITS = 4,
    parameter integer SCALAR_UNITS = SFU_UNITS,
    parameter integer FORMAT_UNITS = 1,
    parameter integer FORMAT_VPU = 0,
    parameter integer SRAM0_LINES = 608,
    parameter integer SRAM1_LINES = 360,
    parameter integer SRAM2_LINES = 1056,
    parameter integer SRAM3_LINES = 41,
    parameter integer BYTE_AW = $clog2(SPM_LINES*64)
) (
    output wire [100:0] scalar_req,input wire [18:0] scalar_rsp,
    output wire [127:0] add_left,add_right, output wire [3:0] add_enable,
    input wire [127:0] add_return,
    input wire load_valid, param_enable,
    output wire [3:0] pv_valid,
    output wire [63:0] pv_values,
    input wire [31:0] load_data,
    input wire [6:0] load_page,
    output wire load_ready, loaded,
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         issue_valid,
    input  wire [`ACCEL_CMD_W-1:0]      command,
    output wire                         busy,
    output wire                         done,
    output wire                         format_error,

    input  wire [15:0]                  cfg_gamma_line,
    input  wire [15:0]                  cfg_beta_line,
    input  wire [15:0]                  cfg_scale_fp16,
    input  wire [15:0]                  cfg_causal,
    input  wire [15:0]                  cfg_vec_src1_line,
    input  wire [15:0]                  cfg_vec_opcode,
    input  wire [15:0]                  cfg_vec_scale_fp16,
    input  wire [15:0]                  cfg_vec_m,
    input  wire [15:0]                  cfg_vec_k,
    input  wire [15:0]                  cfg_vec_imm,
    input  wire [15:0]                  cfg_vec_src0_offset,
    input  wire [15:0]                  cfg_vec_dst_offset,
    input  wire [15:0]                  cfg_vec_transpose,
    input  wire [15:0]                  cfg_rope_rows,
    input  wire [15:0]                  cfg_rope_dim,
    input  wire [15:0]                  cfg_rope_pos,
    input  wire [15:0]                  cfg_rope_sin_line,
    input  wire [15:0]                  cfg_rope_cos_line,
    input  wire                         cfg_rms_accurate,
    input  wire                         cfg_lut_accurate,

    output logic [BANKS-1:0]            sfu_valid,
    input  wire [BANKS-1:0]             sfu_ready,
    output logic [BANKS-1:0]            sfu_write,
    output wire [47:0] sfu_row,
    output wire [27:0] sfu_slot,
    output wire [49:0] sfu_writer,
    output wire [127:0] sfu_words,
    output logic [15:0]          sfu_wmask,
    input  wire [BANKS-1:0]             sfu_rvalid,
    input  wire [BANKS*32-1:0]          sfu_rdata,

    output wire [BANKS-1:0]             vec_valid,
    input  wire [BANKS-1:0]             vec_ready,
    output wire [BANKS-1:0]             vec_write,
    output wire [47:0] vec_row,
    output wire [27:0] vec_slot,
    output wire [49:0] vec_writer,
    output wire [127:0] vec_words,
    output wire [15:0]           vec_wmask,
    input  wire [BANKS-1:0]             vec_rvalid
);

    wire normal_busy,normal_done,format_busy,format_done;
    wire sfu_top_busy,sfu_top_done,sfu_top_format_error;
    reg dispatch_pending_q;
    reg [`ACCEL_CMD_W-1:0] command_q;
    reg [16-1:0] cfg_gamma_line_q;
    reg [16-1:0] cfg_beta_line_q;
    reg [16-1:0] cfg_scale_fp16_q;
    reg [16-1:0] cfg_causal_q;
    reg [16-1:0] cfg_vec_src1_line_q;
    reg [16-1:0] cfg_vec_opcode_q;
    reg [16-1:0] cfg_vec_scale_fp16_q;
    reg [16-1:0] cfg_vec_m_q;
    reg [16-1:0] cfg_vec_k_q;
    reg [16-1:0] cfg_vec_imm_q;
    reg [16-1:0] cfg_vec_src0_offset_q;
    reg [16-1:0] cfg_vec_dst_offset_q;
    reg [16-1:0] cfg_vec_transpose_q;
    reg [16-1:0] cfg_rope_rows_q;
    reg [16-1:0] cfg_rope_dim_q;
    reg [16-1:0] cfg_rope_pos_q;
    reg [16-1:0] cfg_rope_sin_line_q;
    reg [16-1:0] cfg_rope_cos_line_q;
    reg [1-1:0] cfg_rms_accurate_q;
    reg [1-1:0] cfg_lut_accurate_q;

    // One outstanding command is captured at the original issue edge.
    // Pending contributes to busy, so scheduler dependencies stay owned until
    // the real engine completes. Config commands remain in the scheduler.
    always @(posedge clk or negedge rst_n)begin
      if(!rst_n)dispatch_pending_q<=1'b0;
      else dispatch_pending_q<=issue_valid&&!busy;
    end
    // Payload does not require reset: no consumer sees it while pending=0.
    always @(posedge clk)begin
      if(issue_valid&&!busy)begin
        command_q<=command;
        cfg_gamma_line_q<=cfg_gamma_line;
        cfg_beta_line_q<=cfg_beta_line;
        cfg_scale_fp16_q<=cfg_scale_fp16;
        cfg_causal_q<=cfg_causal;
        cfg_vec_src1_line_q<=cfg_vec_src1_line;
        cfg_vec_opcode_q<=cfg_vec_opcode;
        cfg_vec_scale_fp16_q<=cfg_vec_scale_fp16;
        cfg_vec_m_q<=cfg_vec_m;
        cfg_vec_k_q<=cfg_vec_k;
        cfg_vec_imm_q<=cfg_vec_imm;
        cfg_vec_src0_offset_q<=cfg_vec_src0_offset;
        cfg_vec_dst_offset_q<=cfg_vec_dst_offset;
        cfg_vec_transpose_q<=cfg_vec_transpose;
        cfg_rope_rows_q<=cfg_rope_rows;
        cfg_rope_dim_q<=cfg_rope_dim;
        cfg_rope_pos_q<=cfg_rope_pos;
        cfg_rope_sin_line_q<=cfg_rope_sin_line;
        cfg_rope_cos_line_q<=cfg_rope_cos_line;
        cfg_rms_accurate_q<=cfg_rms_accurate;
        cfg_lut_accurate_q<=cfg_lut_accurate;
      end
    end
    // synthesis translate_off
    always @(posedge clk)if(rst_n)begin
      if(issue_valid&&busy)$fatal(1,"SFU_DISPATCH_ISSUE_WHILE_BUSY");
      if(dispatch_pending_q&&(normal_busy||format_busy))
        $fatal(1,"SFU_DISPATCH_ENGINE_ALREADY_BUSY");
    end
    // synthesis translate_on
    localparam integer LINE_AW = $clog2(SPM_LINES);
    localparam logic [BYTE_AW-1:0] SRAM1_BASE_BYTES = SRAM0_LINES * 64;
    localparam logic [BYTE_AW-1:0] SRAM2_BASE_BYTES =
        (SRAM0_LINES + SRAM1_LINES) * 64;
    localparam logic [BYTE_AW-1:0] SRAM3_BASE_BYTES =
        (SRAM0_LINES + SRAM1_LINES + SRAM2_LINES) * 64;

    function automatic [2:0] decode_fp16_operator(input logic [6:0] funct7);
        begin
            case (funct7)
                `ACCEL_FP16_SOFTMAX:   decode_fp16_operator = `ACCEL_FP16_OP_SOFTMAX;
                `ACCEL_FP16_RMSNORM:   decode_fp16_operator = `ACCEL_FP16_OP_RMSNORM;
                `ACCEL_FP16_SILU:      decode_fp16_operator = `ACCEL_FP16_OP_SILU;
                `ACCEL_FP16_ROPE:      decode_fp16_operator = `ACCEL_FP16_OP_ROPE;
                `ACCEL_FP16_VECTOR:    decode_fp16_operator = `ACCEL_FP16_OP_VECTOR;
                default:               decode_fp16_operator = 3'd7;
            endcase
        end
    endfunction

    wire [2:0] cmd_op = decode_fp16_operator(command_q[`GC_OP]);
    wire format_select=command_q[`GC_OP]==`ACCEL_SFU_FORMAT;
    // synthesis translate_off
    always @(posedge clk) if(rst_n && dispatch_pending_q &&
                            (!format_select || FORMAT_VPU) && !u_sfu_top.cmd_ready)
        $fatal(1,"SFU_DISPATCH_UNSUPPORTED_COMMAND rows=%0d op=%0d",command_q[`GC_RS2]>>16,cmd_op);
    // synthesis translate_on

    // Keep the retiring head busy through its done pulse. The SFU queue also
    // supports combinational config completion, so gating issue with !done in
    // the scheduler would form a loop. Guard this registered engine locally.
    // With a shared VPU the two paths use the same active register.
    // group_done implies active even on the last drain cycle. Do not
    // route completion decoding into every SRAM bank ownership mux.
    generate if (FORMAT_VPU) begin : g_shared_status
        assign busy = dispatch_pending_q || sfu_top_busy;
        assign done = sfu_top_done;
    // synthesis translate_off
        always @(posedge clk) if (rst_n) begin
            if (sfu_top_done && !sfu_top_busy)
                $fatal(1,"completion without ownership");
            if (busy !== (dispatch_pending_q || normal_busy || format_busy || format_done)
                || done !== (normal_done || format_done))
                $fatal(1,"SFU status changed");
        end
    // synthesis translate_on
    end else begin : g_separate_status
        assign busy = dispatch_pending_q || normal_busy || format_busy || format_done;
        assign done = normal_done || format_done;
    end endgenerate
    wire [31:0] command_rs1 = command_q[`GC_RS1];
    wire [31:0] command_rs2 = command_q[`GC_RS2];
    wire [3:0] format_rows=
        command_rs2[27] && command_rs2[18:16]==3'd0 ? 4'd8 :
        command_rs2[27] ? 4'd4 : 4'd1;
    wire [15:0] cmd_length = command_rs2[15:0];
    wire [BYTE_AW-1:0] src0_base = {command_rs1[LINE_AW-1:0], 6'b0};
    wire [BYTE_AW-1:0] dst_base = {command_rs1[16 +: LINE_AW], 6'b0};
    wire [BYTE_AW-1:0] src1_base = {cfg_vec_src1_line_q[LINE_AW-1:0], 6'b0};
    wire [BYTE_AW-1:0] gamma_base = {cfg_gamma_line_q[LINE_AW-1:0], 6'b0};
    wire [BYTE_AW-1:0] beta_base = {cfg_beta_line_q[LINE_AW-1:0], 6'b0};
    wire [BYTE_AW-1:0] format_scale_base = gamma_base+(cfg_vec_src0_offset_q<<2);
    assign normal_busy = sfu_top_busy && !(FORMAT_VPU && format_select);
    assign normal_done = sfu_top_done && !(FORMAT_VPU && format_select);
    wire [BYTE_AW-1:0] rope_sin_base = {cfg_rope_sin_line_q[LINE_AW-1:0], 6'b0};
    wire [BYTE_AW-1:0] rope_cos_base = {cfg_rope_cos_line_q[LINE_AW-1:0], 6'b0};

    // Scalar engines may issue one 16-bit access per row unit. The SRAM adapter
    // coalesces identical parameter reads and maps row-interleaved vectors to
    // distinct 32-bit banks. VEC retains its independent multi-bank interface.
    logic [SFU_UNITS-1:0] rd0_en, rd1_en;
    wire [3:0] raw_en;
    wire direct_pv=cmd_op==`ACCEL_FP16_OP_SOFTMAX && command_rs2[31];
    wire [3:0] wr_en=direct_pv ? 4'd0 : raw_en;
    assign pv_valid=direct_pv ? raw_en : 4'd0;
    logic [SFU_UNITS*BYTE_AW-1:0] rd0_addr, rd1_addr, wr_addr;
    wire [SFU_UNITS-1:0] rd0_upper, rd1_upper;
    wire [SFU_UNITS*32-1:0] rd0_word,rd1_word;
    wire [SFU_UNITS-1:0] wr_pair;
    wire [SFU_UNITS*32-1:0] wr_word;
    for(genvar i=0;i<4;i++) assign pv_values[i*16+:16]=wr_word[i*32+:16];
    logic [BANKS-1:0] sfu_req_valid;
    logic [BANKS-1:0] sfu_req_write;
    logic [BANKS*BANK_AW-1:0] sfu_req_addr;
    logic [49:0] scalar_source;
    wire [47:0] scalar_rows;
    wire [27:0] scalar_slots;
    wire [24:0] scalar_grant;
    wire [127:0] scalar_words;
    if (BYTE_AW!=20 || SFU_UNITS!=4 || BANKS!=25 || BANK_AW!=16 || !FORMAT_VPU ||
        !SCALAR_REQUEST_PIPE || SRAM0_LINES!=4096 || SRAM1_LINES!=4096 ||
        SRAM2_LINES!=4096 || SRAM3_LINES!=4096)
        initial $fatal(1,"U50 requires 4 equal 256 KiB SRAMs");
    wire [15:0] sfu_req_wmask;
    for(genvar n=0;n<4;n++) begin: pack_scalar
        // A partial FP16 write has the same value on both halves. The
        // original byte mask enables only the addressed half.
        assign sfu_req_wmask[4*n+:4]=wr_pair[n] ? 4'hf :
            (wr_addr[BYTE_AW*n+1] ? 4'hc : 4'h3);
        assign scalar_words[32*n+:32]=wr_pair[n] ? wr_word[32*n+:32] :
            {2{wr_word[32*n+:16]}};
    end
    row_select #(.COHERENT(1)) scalar_rows_i(
        .clk,.rst_n,.present(sfu_req_valid),.write(sfu_req_write),
        .address(sfu_req_addr),.grant(scalar_grant),.row(scalar_rows),.slot(scalar_slots));
    integer scalar_req_idx, scalar_bank_idx;
    logic [SFU_UNITS*3-1:0] scalar_check_valid, scalar_check_write;
    logic [BYTE_AW-1:0] scalar_check_addr [0:SFU_UNITS*3-1];
    integer scalar_check_idx;
    logic [BYTE_AW-1:0] scalar_req_addr0, scalar_req_addr1, scalar_req_addrw;

    // The fixed U50 layout uses four equal 2^18-byte SRAMs. The top
    // two bits select SRAM, bits 17:6 select row, bits 5:2 select word.
    function automatic [4:0] physical_bank(input logic [BYTE_AW-1:0] byte_addr);
        physical_bank=(&byte_addr[19:18]) ? 5'd24 : {byte_addr[19:18],byte_addr[4:2]};
    endfunction
    function automatic [BANK_AW-1:0] physical_row(input logic [BYTE_AW-1:0] byte_addr);
        physical_row=(&byte_addr[19:18]) ? byte_addr[17:2] : {3'b0,byte_addr[17:5]};
    endfunction

    wire [3:0] param_hit,param_return;
    wire [127:0] param_words;
    reg use_local;
    always @(posedge clk)
        if(!rst_n) use_local<=0;
        else if(issue_valid) use_local<=param_enable &&
           (command[`GC_OP]==`ACCEL_FP16_RMSNORM || command[`GC_OP]==`ACCEL_FP16_ROPE);
    sfu_params coef(.clk,.rst_n,.issue_valid,.busy,.load_valid,.load_ready,.load_page,.load_data,.loaded,
        .use_params(use_local),.read_en(rd1_en),.byte_addr(rd1_addr),
        .hit(param_hit),.response_hit(param_return),.response(param_words));
    // The issue latch holds the operation for the complete command.
    // Share the two 25-to-1 word muxes per unit across mutually exclusive users.
    wire use_vector=(cmd_op==`ACCEL_FP16_OP_VECTOR) || format_select;
    wire [39:0] read_tags, selected_tags;
    wire [255:0] selected_words;
    // Track the selection belonging to the synchronous SRAM read response.
    // This is metadata, not another cycle of data buffering.
    reg [5:0] rd0_select_q [0:SFU_UNITS-1];
    reg [5:0] rd1_select_q [0:SFU_UNITS-1];
    for (genvar row = 0; row < SFU_UNITS; row = row + 1) begin : g_read_select
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                rd0_select_q[row] <= 6'd0;
                rd1_select_q[row] <= 6'd0;
            end else begin
                if (rd0_en[row])
                    rd0_select_q[row] <= {
                        physical_bank(rd0_addr[row*BYTE_AW +: BYTE_AW]),
                        rd0_addr[row*BYTE_AW+1]};
                if (rd1_en[row])
                    rd1_select_q[row] <= {
                        physical_bank(rd1_addr[row*BYTE_AW +: BYTE_AW]),
                        rd1_addr[row*BYTE_AW+1]};
            end
        end
        wire [5:0] tag0,tag1;
        if(SCALAR_REQUEST_PIPE)begin: response_tags
            reg [5:0] delay0,delay1;
            always @(posedge clk)begin delay0<=rd0_select_q[row];delay1<=rd1_select_q[row];end
            assign tag0=delay0;
            assign tag1=delay1;
        end else begin
            assign tag0=rd0_select_q[row];
            assign tag1=rd1_select_q[row];
        end
        assign rd0_upper[row]=tag0[0];
        assign rd1_upper[row]=tag1[0];
        assign selected_tags[10*row+:10]=use_vector ? read_tags[10*row+:10] : {tag1[5:1],tag0[5:1]};
        assign rd0_word[row*32+:32]=selected_words[row*64+:32];
        assign rd1_word[row*32+:32]=param_return[row] ? param_words[row*32+:32] : selected_words[row*64+32+:32];
    end

    // Flatten all scalar requests for simulation-time bank-conflict checks.
    // The logical word groups accept a common physical row across their eight
    // 32-bit banks in one cycle; a different row/direction in the same group
    // would otherwise be silently dropped by the group arbiter.
    always_comb begin
        scalar_check_valid = '0;
        scalar_check_write = '0;
        for (scalar_check_idx = 0;
             scalar_check_idx < SFU_UNITS; scalar_check_idx = scalar_check_idx + 1) begin
            scalar_check_valid[scalar_check_idx*3] = rd0_en[scalar_check_idx];
            scalar_check_addr[scalar_check_idx*3 + 0] =
                rd0_addr[scalar_check_idx*BYTE_AW +: BYTE_AW];
            scalar_check_valid[scalar_check_idx*3 + 1] = rd1_en[scalar_check_idx] && !param_hit[scalar_check_idx];
            scalar_check_addr[scalar_check_idx*3 + 1] =
                rd1_addr[scalar_check_idx*BYTE_AW +: BYTE_AW];
            scalar_check_valid[scalar_check_idx*3 + 2] = wr_en[scalar_check_idx];
            scalar_check_write[scalar_check_idx*3 + 2] = 1'b1;
            scalar_check_addr[scalar_check_idx*3 + 2] =
                wr_addr[scalar_check_idx*BYTE_AW +: BYTE_AW];
        end
    end

    // Two registered tags select normal operands and stream slot zero.
    // Slot one uses the same region and a fixed lane offset. Restrict that
    // path to three 32-bit sources per unit. SRAM3 has no streaming mode.

    wire [511:0] read_words;
    for(genvar u=0;u<4;u++) begin: returns
        for(genvar k=0;k<2;k++) begin: operand
            localparam integer O=128*u+32*k;
            wire [4:0] tag=read_tags[10*u+5*k+:5];
            assign selected_words[64*u+32*k+:32]=sfu_rdata[32*selected_tags[10*u+5*k+:5]+:32];
            assign read_words[O+:32]=selected_words[64*u+32*k+:32];
            wire [2:0][31:0] upper;
            for(genvar b=0;b<3;b++) begin: region
                assign upper[b]=sfu_rdata[32*(8*b+4+u)+:32];
            end
            assign read_words[O+64+:32]=tag[4:3]==3 ? '0:upper[tag[4:3]];
        end
    end
    sfu_top #(
        .VEC_QUEUE_DEPTH(1),
        .FORMAT_ENABLE(FORMAT_VPU),
        .VEC_ROW_LANES(1),
        .SRAM_READ_EXTRA_CYCLE(SCALAR_REQUEST_PIPE),
        .SRAM_GROUP_LANES(SRAM_GROUP_LANES),
        .SPM_LINES(SPM_LINES), .SPM_AW($clog2(SPM_LINES)),
        .SPM_BYTE_AW(BYTE_AW), .SPM_BANKS(BANKS), .SPM_BANK_AW(BANK_AW),
        .SRAM0_LINES(SRAM0_LINES), .SRAM1_LINES(SRAM1_LINES),
        .SRAM2_LINES(SRAM2_LINES),
        // The scalar engine count is independent of the VPU lane count.
        .SFU_UNITS(SFU_UNITS), .DELEGATE_GROUP_ARBITRATION(1),
        .SCALAR_UNITS(SCALAR_UNITS)
    ) u_sfu_top (.scalar_req,.scalar_rsp,.add_left,.add_right,.add_enable,.add_return,
        .clk(clk), .rst_n(rst_n),
        .cmd_valid(dispatch_pending_q&&(!format_select||FORMAT_VPU)), .cmd_ready(),
        .cmd_op(cmd_op), .cmd_length(cmd_length),
        .cmd_rows(
            (FORMAT_VPU && format_select) ? format_rows :
            ((cmd_op == 3'd6) &&
             (cfg_vec_opcode_q[1:0] == `ACCEL_FP16_VEC_COPY2D) &&
             (cfg_vec_m_q != 0)) ? cfg_vec_m_q[3:0] :
            (((cmd_op == `ACCEL_FP16_OP_SOFTMAX) || (cmd_op == `ACCEL_FP16_OP_RMSNORM) ||
              (cmd_op == `ACCEL_FP16_OP_ROPE) || (cmd_op == `ACCEL_FP16_OP_SILU) ||
              (cmd_op == `ACCEL_FP16_OP_VECTOR)) &&
             (command_rs2[31:16] != 16'd0)) ? command_rs2[19:16] : 4'd1),
        .cmd_src0_base(src0_base), .cmd_src1_base(src1_base),
        .cmd_dst_base(dst_base),
        .cmd_gamma_base((FORMAT_VPU && format_select) ? format_scale_base : gamma_base),
        .cmd_format_control(command_rs2[31:16]), .format_error(sfu_top_format_error),
        .cmd_rope_split_half(cmd_op==`ACCEL_FP16_OP_ROPE && command_rs2[31]),
        .cmd_silu_mul(cmd_op==`ACCEL_FP16_OP_SILU && command_rs2[31]),
        .cmd_rms_accurate(cfg_rms_accurate_q),
        .cmd_lut_accurate(cfg_lut_accurate_q
                          || (cmd_op==`ACCEL_FP16_OP_SILU && command_rs2[31])
        ),
        .cmd_beta_base(beta_base), .cmd_scale_factor(cfg_scale_fp16_q),
        .cmd_causal_mask_en(cfg_causal_q[15]), .cmd_causal_limit({1'b0,cfg_causal_q[14:0]}),
        .cmd_vec_opcode(cfg_vec_opcode_q[1:0]),
        .cmd_vec_scale_fp16(cfg_vec_scale_fp16_q),
        .cmd_vec_M(cfg_vec_m_q), .cmd_vec_K(cfg_vec_k_q), .cmd_vec_imm(cfg_vec_imm_q),
        .cmd_vec_src0_offset(cfg_vec_src0_offset_q),
        .cmd_vec_dst_offset(cfg_vec_dst_offset_q),
        .cmd_vec_transpose(cfg_vec_transpose_q[1:0]),
        .cmd_rope_num_rows(cfg_rope_rows_q), .cmd_rope_head_dim(cfg_rope_dim_q),
        .cmd_rope_pos_offset(cfg_rope_pos_q), .cmd_rope_sin_base(rope_sin_base),
        .cmd_rope_cos_base(rope_cos_base), .busy(sfu_top_busy), .done(sfu_top_done),
        .sram_rd0_en(rd0_en), .sram_rd0_addr(rd0_addr), .sram_rd0_upper(rd0_upper),
        .sram_rd1_en(rd1_en), .sram_rd1_addr(rd1_addr), .sram_rd1_upper(rd1_upper),
        .sram_wr_en(raw_en), .sram_wr_addr(wr_addr), .sram_wr_word(wr_word),
        .sram_rd0_word(rd0_word), .sram_rd1_word(rd1_word),
        .sram_wr_pair(wr_pair),
        .spm_bank_valid(vec_valid), .spm_bank_ready(vec_ready),
        .spm_bank_write(vec_write), .spm_row(vec_row),.spm_slot(vec_slot),
        .spm_write_words(vec_words),.spm_writer(vec_writer), .spm_bank_wmask(vec_wmask),
        .spm_bank_rvalid(vec_rvalid), .spm_bank_rdata(read_words),.spm_read_tags(read_tags)
    );

    wire format_req_valid,format_req_write,format_req_ready,format_rsp_valid;
    wire format_busy_d;
    wire [BYTE_AW-1:0] format_req_addr;
    wire [31:0] format_req_data,format_rsp_data;
    wire [3:0] format_req_mask;
    wire [4:0] format_bank=physical_bank(format_req_addr);
    generate if (FORMAT_VPU) begin : g_vpu_format
        assign format_busy = sfu_top_busy && format_select;
        assign format_done = sfu_top_done && format_select;
        assign format_error = sfu_top_format_error;
        assign format_busy_d = 1'b0;
        assign format_req_valid = 1'b0;
        assign format_req_write = 1'b0;
        assign format_req_addr = '0;
        assign format_req_data = 32'd0;
        assign format_req_mask = 4'd0;
    end else begin : g_scalar_format
    reg [4:0] format_read_bank;
    // Enable only with the fixed-priority, nonstalling SFU SRAM port.
    // A format command_q emits one legal bank request, so it wins that group
    // independent of TE/VEC/COPY/word arbitration. Generic integrations retain
    // real downstream backpressure by leaving the parameter at zero.
    assign format_req_ready=FORMAT_ALWAYS_ACCEPT ? 1'b1 : sfu_ready[format_bank];
    reg busy_q,format_read_d,format_return_due;
    assign format_busy_d=busy_q;
    always @(posedge clk or negedge rst_n)begin
        if(!rst_n)begin busy_q<=0;format_read_d<=0;format_return_due<=0;end
        else begin
            busy_q<=format_busy;
            format_read_d<=format_req_valid && format_req_ready && !format_req_write;
            format_return_due<=format_read_d;
        end
    end
    reg [4:0] format_read_bank_d;
    wire [4:0] format_response_bank=SCALAR_REQUEST_PIPE?format_read_bank_d:format_read_bank;
    assign format_rsp_valid=sfu_rvalid[format_response_bank] && (!SCALAR_REQUEST_PIPE || format_return_due);
    assign format_rsp_data=sfu_rdata[format_response_bank*32+:32];
    always @(posedge clk or negedge rst_n)begin
        if(!rst_n)format_read_bank_d<=5'd0;
        else format_read_bank_d<=format_read_bank;
    end
    always @(posedge clk or negedge rst_n)begin
        if(!rst_n)format_read_bank<=5'd0;
        else if(format_req_valid&&format_req_ready&&!format_req_write)format_read_bank<=format_bank;
    end
    format_frontend #(.ADDR_W(BYTE_AW),.SPM_BYTES(SPM_LINES*64),.DST_BYTES((SPM_LINES-SRAM3_LINES)*64),.UNITS(FORMAT_UNITS)) u_format(
        .clk(clk),.rst_n(rst_n),.start(dispatch_pending_q&&format_select&&!format_done),
        .mode(command_rs2[20:19]),.dynamic_scale(command_rs2[21]),.width(command_rs2[15:0]),.rows(command_rs2[18:16]),
        .src_layout(command_rs2[23:22]),.dst_layout(command_rs2[25:24]),
        .strided(command_rs2[26]),.source_stride(cfg_vec_k_q),.destination_stride(cfg_vec_imm_q),
        .parallel_row(command_rs2[27]),
        .packed_split(command_rs2[28]),
        .source(src0_base),.destination(dst_base),.row_scales(gamma_base+(cfg_vec_src0_offset_q<<2)),.channel_scales(beta_base),
        .busy(format_busy),.done(format_done),.error(format_error),
        .req_valid(format_req_valid),.req_ready(format_req_ready),.req_write(format_req_write),
        .req_addr(format_req_addr),.req_wdata(format_req_data),.req_wmask(format_req_mask),
        .rsp_valid(format_rsp_valid),.rsp_data(format_rsp_data));
    end endgenerate

    // Only the fixed-priority native port can accept a request every clock.
    // Format retains its reviewed ready/response protocol and bypasses this
    // scalar stage. The scalar engines explicitly wait its extra read cycle.
    reg [BANKS-1:0] scalar_valid_q,scalar_write_q;
    reg [47:0] row_q;
    reg [27:0] slot_q;
    reg [49:0] writer_q;
    reg [127:0] words_q;
    reg [15:0] scalar_wmask_q;
    // Valid bits alone gate the payload. Keep wide data off the reset net.
    always @(posedge clk or negedge rst_n)
        if(!rst_n) scalar_valid_q<='0;
        else scalar_valid_q<=scalar_grant;
    always @(posedge clk) begin
        scalar_write_q<=sfu_req_write;
        row_q<=scalar_rows; slot_q<=scalar_slots;
        writer_q<=scalar_source; words_q<=scalar_words;
        scalar_wmask_q<=sfu_req_wmask;
    end
    assign sfu_row=row_q;
    assign sfu_slot=slot_q;
    assign sfu_words=words_q;
    assign sfu_writer=writer_q;
    generate if((SCALAR_REQUEST_PIPE!=0&&SCALAR_REQUEST_PIPE!=1) ||
                (SCALAR_REQUEST_PIPE!=0&&FORMAT_ALWAYS_ACCEPT==0)) begin:g_bad_scalar_pipe
        ACCEL_SCALAR_PIPE_REQUIRES_NATIVE_FIXED_ACCEPT invalid_configuration();
    end endgenerate
    // synthesis translate_off
    always @(posedge clk) if(rst_n&&SCALAR_REQUEST_PIPE!=0) begin
        if(!FORMAT_VPU && format_busy && !format_busy_d && (|scalar_valid_q))$fatal(1,"SCALAR_PIPE_NOT_DRAINED_BEFORE_FORMAT");
        if((|(scalar_valid_q & ~sfu_ready)))$fatal(1,"SCALAR_PIPE_DOWNSTREAM_REJECTED");
    end
    // synthesis translate_on

    always_comb begin
        sfu_req_valid = {BANKS{1'b0}};
        sfu_req_write = {BANKS{1'b0}};
        sfu_req_addr = {(BANKS*BANK_AW){1'b0}};
        scalar_source = '0;
        // Legal scalar requests have a common row/direction per SRAM group.
        // Repeated reads are identical multicast requests; OR reduction avoids
        // a priority chain. The assertions below reject conflicting requests.
        // Constant bank loop avoids dynamic insertion into wide buses.
        for (scalar_bank_idx = 0; scalar_bank_idx < BANKS; scalar_bank_idx = scalar_bank_idx + 1) begin
        for (scalar_req_idx = 0; scalar_req_idx < SFU_UNITS;
             scalar_req_idx = scalar_req_idx + 1) begin
            scalar_req_addr0 = rd0_addr[scalar_req_idx*BYTE_AW +: BYTE_AW];
            scalar_req_addr1 = rd1_addr[scalar_req_idx*BYTE_AW +: BYTE_AW];
            scalar_req_addrw = wr_addr[scalar_req_idx*BYTE_AW +: BYTE_AW];
            if (rd0_en[scalar_req_idx] && physical_bank(scalar_req_addr0) == scalar_bank_idx) begin
                sfu_req_valid[scalar_bank_idx] = 1'b1;
                sfu_req_addr[scalar_bank_idx*BANK_AW +: BANK_AW] =
                    sfu_req_addr[scalar_bank_idx*BANK_AW +: BANK_AW] |
                    physical_row(scalar_req_addr0);
            end
            if (rd1_en[scalar_req_idx] && !param_hit[scalar_req_idx] && physical_bank(scalar_req_addr1) == scalar_bank_idx) begin
                sfu_req_valid[scalar_bank_idx] = 1'b1;
                sfu_req_addr[scalar_bank_idx*BANK_AW +: BANK_AW] =
                    sfu_req_addr[scalar_bank_idx*BANK_AW +: BANK_AW] |
                    physical_row(scalar_req_addr1);
            end
            if (wr_en[scalar_req_idx] && physical_bank(scalar_req_addrw) == scalar_bank_idx) begin
                sfu_req_valid[scalar_bank_idx] = 1'b1;
                sfu_req_write[scalar_bank_idx] = 1'b1;
                sfu_req_addr[scalar_bank_idx*BANK_AW +: BANK_AW] =
                    sfu_req_addr[scalar_bank_idx*BANK_AW +: BANK_AW] |
                    physical_row(scalar_req_addrw);
                scalar_source[scalar_bank_idx*2+:2] = scalar_req_idx[1:0];
            end
        end
        end
        sfu_valid = SCALAR_REQUEST_PIPE ? scalar_valid_q : sfu_req_valid;
        // Reads and a write may target different banks in the same cycle.
        // Mark only the write destination as a write; broadcasting wr_en over
        // every valid bank silently converted concurrent reads into writes.
        sfu_write = SCALAR_REQUEST_PIPE ? scalar_write_q : sfu_req_write;
        sfu_wmask = SCALAR_REQUEST_PIPE ? scalar_wmask_q : sfu_req_wmask;

    end

    // Multi-row scalar accesses require one request per participating bank.
    // Duplicate reads (for example, all RMSNorm units reading the same gamma
    // value) are multicast from one physical-bank response. The SRAM gives SFU
    // fixed priority, so every conflict-free request must be accepted that
    // cycle; assertions catch any layout/bridge mismatch instead of losing it.
    // synthesis translate_off
    always @(posedge clk) if(rst_n && FORMAT_ALWAYS_ACCEPT && format_req_valid)begin
        if(!format_busy || format_bank>=BANKS || (!SCALAR_REQUEST_PIPE && sfu_ready[format_bank]!==1'b1))
            $fatal(1,"Fixed-accept SFU SRAM contract violated: bank=%0d addr=%h ready=%b",format_bank,format_req_addr,sfu_ready[format_bank]);
    end
    always_ff @(posedge clk) begin
        if (rst_n) begin
            for (integer i = 0; i < SFU_UNITS*3; i = i + 1) begin
                if (SCALAR_REQUEST_PIPE==0 && scalar_check_valid[i] &&
                    !sfu_ready[physical_bank(scalar_check_addr[i])])
                    $error("FP16 SFU scalar request was not accepted (slot %0d)", i);
                for (integer j = i + 1; j < SFU_UNITS*3; j = j + 1) begin
                    if (scalar_check_valid[i] && scalar_check_valid[j]) begin
                        if ((physical_bank(scalar_check_addr[i]) / SRAM_GROUP_LANES) ==
                            (physical_bank(scalar_check_addr[j]) / SRAM_GROUP_LANES) &&
                            ((physical_row(scalar_check_addr[i]) !=
                              physical_row(scalar_check_addr[j])) ||
                             (scalar_check_write[i] != scalar_check_write[j]) ||
                             ((physical_bank(scalar_check_addr[i]) ==
                               physical_bank(scalar_check_addr[j])) &&
                              scalar_check_write[i] && scalar_check_write[j])))
                            $error("FP16 SFU scalar SRAM-group conflict (slots %0d, %0d)", i, j);
                    end
                end
            end
        end
    end
    // synthesis translate_on

endmodule

`default_nettype wire
