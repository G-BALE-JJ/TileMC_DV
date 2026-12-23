`include "accel_defs.vh"
module system_top #(parameter integer ROW_BITS=10,
    localparam int DATA_BITS=512, ROW_BYTES=64, OFFSET_BITS=6)(
    output wire [15:0] g_arvalid,g_rready,
    input wire [15:0] g_arready,g_rlast,g_rvalid,
    output wire [15:0][27:0] g_araddr,
    output wire [15:0][7:0] g_arlen,
    input wire [15:0][255:0] g_rdata,
    input wire [15:0][1:0] g_rresp,
    input  logic clk, rst_n,
    input  logic cmd_valid, cmd_load,
    output logic cmd_ready, cmd_reject,
    input  logic [1:0] cmd_lane, cmd_bank,
    input  logic [ROW_BITS-1:0] cmd_row,
    input  logic [63:0] cmd_addr,
    input  logic [22:0] cmd_bytes,
    output logic [3:0] dma_busy, dma_done, dma_error, dma_fault,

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
    output wire sfu_issue_ready,
    input logic feed_valid, first, last, accumulate,
    input logic [3:0] mode,
    input logic [1:0] a_bank, b_bank,
    input logic [ROW_BITS-1:0] a_row, b_row,
    output wire feed_ready,
    output wire tile_valid,
    input logic store_start,
    input logic [1:0] dst_bank,
    input logic [ROW_BITS-1:0] dst_row,
    output wire store_ready, store_done, store_reject,
    input  logic copy_valid,
    output logic copy_ready, copy_done, copy_error,
    input  logic [1:0] copy_src_bank, copy_dst_bank,
    input  logic [ROW_BITS-1:0] copy_src_row, copy_dst_row,
    input  logic [ROW_BITS+OFFSET_BITS:0] copy_bytes,

    // Each window covers the core clock edges after start and before stop.
    // TE counts operands actually consumed at the array, including padded lanes.
    input wire profile_start, profile_stop,
    output reg profile_active,
    output reg [47:0] profile_cycles, profile_te_cycles, profile_dma_cycles,
    output reg [47:0] profile_sfu_cycles, profile_vpu_cycles,

    input logic hbm_clk, hbm_rst_n,
    output wire a_mm2s_err,
    output wire [3 : 0] a_m_axi_mm2s_arid,
    output wire [63 : 0] a_m_axi_mm2s_araddr,
    output wire [7 : 0] a_m_axi_mm2s_arlen,
    output wire [2 : 0] a_m_axi_mm2s_arsize,
    output wire [1 : 0] a_m_axi_mm2s_arburst,
    output wire [2 : 0] a_m_axi_mm2s_arprot,
    output wire [3 : 0] a_m_axi_mm2s_arcache,
    output wire [3 : 0] a_m_axi_mm2s_aruser,
    output wire  a_m_axi_mm2s_arvalid,
    input wire  a_m_axi_mm2s_arready,
    input wire [DATA_BITS-1:0] a_m_axi_mm2s_rdata,
    input wire [1 : 0] a_m_axi_mm2s_rresp,
    input wire  a_m_axi_mm2s_rlast,
    input wire  a_m_axi_mm2s_rvalid,
    output wire  a_m_axi_mm2s_rready,
    output wire b_mm2s_err,
    output wire [3 : 0] b_m_axi_mm2s_arid,
    output wire [63 : 0] b_m_axi_mm2s_araddr,
    output wire [7 : 0] b_m_axi_mm2s_arlen,
    output wire [2 : 0] b_m_axi_mm2s_arsize,
    output wire [1 : 0] b_m_axi_mm2s_arburst,
    output wire [2 : 0] b_m_axi_mm2s_arprot,
    output wire [3 : 0] b_m_axi_mm2s_arcache,
    output wire [3 : 0] b_m_axi_mm2s_aruser,
    output wire  b_m_axi_mm2s_arvalid,
    input wire  b_m_axi_mm2s_arready,
    input wire [DATA_BITS-1:0] b_m_axi_mm2s_rdata,
    input wire [1 : 0] b_m_axi_mm2s_rresp,
    input wire  b_m_axi_mm2s_rlast,
    input wire  b_m_axi_mm2s_rvalid,
    output wire  b_m_axi_mm2s_rready,
    output wire c_s2mm_err,
    output wire [3 : 0] c_m_axi_s2mm_awid,
    output wire [63 : 0] c_m_axi_s2mm_awaddr,
    output wire [7 : 0] c_m_axi_s2mm_awlen,
    output wire [2 : 0] c_m_axi_s2mm_awsize,
    output wire [1 : 0] c_m_axi_s2mm_awburst,
    output wire [2 : 0] c_m_axi_s2mm_awprot,
    output wire [3 : 0] c_m_axi_s2mm_awcache,
    output wire [3 : 0] c_m_axi_s2mm_awuser,
    output wire  c_m_axi_s2mm_awvalid,
    input wire  c_m_axi_s2mm_awready,
    output wire [DATA_BITS-1:0] c_m_axi_s2mm_wdata,
    output wire [ROW_BYTES-1:0] c_m_axi_s2mm_wstrb,
    output wire  c_m_axi_s2mm_wlast,
    output wire  c_m_axi_s2mm_wvalid,
    input wire  c_m_axi_s2mm_wready,
    input wire [1 : 0] c_m_axi_s2mm_bresp,
    input wire  c_m_axi_s2mm_bvalid,
    output wire  c_m_axi_s2mm_bready,
    output wire kv_mm2s_err,
    output wire [3 : 0] kv_m_axi_mm2s_arid,
    output wire [63 : 0] kv_m_axi_mm2s_araddr,
    output wire [7 : 0] kv_m_axi_mm2s_arlen,
    output wire [2 : 0] kv_m_axi_mm2s_arsize,
    output wire [1 : 0] kv_m_axi_mm2s_arburst,
    output wire [2 : 0] kv_m_axi_mm2s_arprot,
    output wire [3 : 0] kv_m_axi_mm2s_arcache,
    output wire [3 : 0] kv_m_axi_mm2s_aruser,
    output wire  kv_m_axi_mm2s_arvalid,
    input wire  kv_m_axi_mm2s_arready,
    input wire [DATA_BITS-1:0] kv_m_axi_mm2s_rdata,
    input wire [1 : 0] kv_m_axi_mm2s_rresp,
    input wire  kv_m_axi_mm2s_rlast,
    input wire  kv_m_axi_mm2s_rvalid,
    output wire  kv_m_axi_mm2s_rready,
    output wire kv_s2mm_err,
    output wire [3 : 0] kv_m_axi_s2mm_awid,
    output wire [63 : 0] kv_m_axi_s2mm_awaddr,
    output wire [7 : 0] kv_m_axi_s2mm_awlen,
    output wire [2 : 0] kv_m_axi_s2mm_awsize,
    output wire [1 : 0] kv_m_axi_s2mm_awburst,
    output wire [2 : 0] kv_m_axi_s2mm_awprot,
    output wire [3 : 0] kv_m_axi_s2mm_awcache,
    output wire [3 : 0] kv_m_axi_s2mm_awuser,
    output wire  kv_m_axi_s2mm_awvalid,
    input wire  kv_m_axi_s2mm_awready,
    output wire [DATA_BITS-1:0] kv_m_axi_s2mm_wdata,
    output wire [ROW_BYTES-1:0] kv_m_axi_s2mm_wstrb,
    output wire  kv_m_axi_s2mm_wlast,
    output wire  kv_m_axi_s2mm_wvalid,
    input wire  kv_m_axi_s2mm_wready,
    input wire [1 : 0] kv_m_axi_s2mm_bresp,
    input wire  kv_m_axi_s2mm_bvalid,
    output wire  kv_m_axi_s2mm_bready
);
    wire [1:0] compute_rd_valid;
    wire [5:0] compute_rd_ready, compute_rsp_valid, compute_wr_ready;
    wire [5:0][511:0] compute_rsp_data;
    wire [3:0][2:0] compute_rd_owner, compute_wr_owner;
    wire [1:0] wr_bank;
    wire [ROW_BITS-1:0] wr_row;
    wire [511:0] wr_data, result_data;
    wire wr_valid, read_valid, result_valid;
    wire [5:0] read_tile;
    wire te_valid, te_first, te_last, issue_ready;
    wire te_accumulate;
    wire [3:0] te_mode;
    wire [24:0] sfu_valid,sfu_ready,sfu_write,sfu_rvalid,vec_valid,vec_ready,vec_write,vec_rvalid;
    wire [47:0] sfu_row,vec_row;
    wire [27:0] sfu_slot,vec_slot;
    wire [49:0] sfu_writer,vec_writer;
    wire [127:0] sfu_words,vec_words;
    wire [799:0] sfu_rdata;
    wire [15:0] sfu_wmask,vec_wmask;
    wire [3:0] gr,gw;
    wire [3:0][ROW_BITS-1:0] grow;
    wire [3:0][511:0] gd;
    wire [3:0][63:0] gm;
    wire dma_cmd_ready, dma_copy_ready;
    wire stream_cmd=command[`GC_OP]==7'h64 || command[`GC_OP]==7'h63;
    wire st_ready,st_rd,st_wr,st_done,st_err,st_v,st_first,st_last,st_commit;
    wire [1:0] st_bank;
    wire [11:0] st_src,st_dst;
    wire [511:0] st_data;
    wire [63:0] st_mask;
    wire [255:0] st_a,st_b;
    wire [15:0][511:0] st_sums;
    wire g_cmd=command[`GC_OP]==7'h69 || command[`GC_OP]==7'h6a;
    wire g_ready,g_done,g_err,g_rd,g_wr,g_feed;
    wire [11:0] g_ra,g_wa;
    wire [511:0] g_data;
    wire g_active=!g_ready;
    wire row_store_command = command[`GC_OP] == 7'h7a;
    wire transpose_command = command[`GC_OP] == 7'h7b;
    wire dequant_command = command[`GC_OP] == 7'h7d;
    wire direct_quant_command=command[`GC_OP]==7'h73;
    wire quant_command = command[`GC_OP] == 7'h7c || direct_quant_command;
    wire unsupported_cmd=command[`GC_OP]==7'h30 || command[`GC_OP]==7'h32 || command[`GC_OP]==7'h35 || command[`GC_OP]==7'h31 || command[`GC_OP]==7'h33;
    wire extended_soft=command[`GC_OP]==7'h65;
    wire soft_command=command[`GC_OP]==7'h77 || extended_soft;
    wire rope_command=command[`GC_OP]==7'h75;
    wire rms_command=command[`GC_OP]==7'h74;
    // Deferred panels use D's dedicated compute client. Capture all operands
    // at enqueue. Dispatch on first physical MAC of the following command.
    wire arm_soft=command[`GC_OP]==7'h67;
    wire arm_rope=command[`GC_OP]==7'h68;
    wire arm_cmd=arm_soft || arm_rope;
    reg armed,bg_soft,arm_ack;
    reg [31:0] bg_base,bg_shape;
    reg [15:0] bg_sin,bg_cos,bg_scale;
    wire solo_command=command[`GC_OP]==7'h34;
    wire gated_command=solo_command || command[`GC_OP]==7'h76;
    wire panel_command=gated_command || arm_cmd || soft_command || rope_command || rms_command;

    wire [2:0] vector_mode;
    wire unit_ready,unit_read,unit_write,unit_done,unit_reject;
    wire [3:0] engines_ready=unit_ready ? 4'hf : ~(4'b1 << (vector_mode>=3 ? 3 : vector_mode));
    wire bg_launch=armed && g_feed && !unit_done && !unit_reject;
    
    wire panel_ready=armed || unit_ready,panel_read=!armed && unit_read,panel_write=!armed && unit_write;
    wire bg_read=armed && unit_read,bg_write=armed && unit_write;
    wire panel_done=arm_ack || (!armed && unit_done && vector_mode!=4),panel_reject=unit_reject;
    wire [1:0] panel_src_bank,panel_dst_bank;
    wire [ROW_BITS-1:0] panel_src_row,panel_dst_row;
    wire [511:0] panel_data;
    wire vec_busy,vec_done,vec_error;
    assign format_error=vec_error || unit_reject || (issue_valid && sfu_issue_ready && unsupported_cmd);
    assign done=vec_done || (unit_done && vector_mode==4);
    assign busy=vec_busy || (!unit_ready && vector_mode==4);
    wire mul_command=command[`GC_OP]==7'h6d;
    wire add_command = mul_command || command[`GC_OP] == 7'h79;
    wire [ROW_BITS-1:0] weight_row,weight_dma_row;
    wire four_slots_command=command[`GC_OP]==7'h6e;
    wire dual_projection_command=four_slots_command || command[`GC_OP]==7'h6f;
    wire projection_command = command[`GC_OP] == 7'h78 || dual_projection_command;
    wire dma_rows_load_command=command[`GC_OP]==7'h71;
    wire dma_rows_command=command[`GC_OP]==7'h72 || dma_rows_load_command;
    wire dma_rows_ready,dma_rows_done,dma_rows_error,dma_rows_valid,dma_rows_load;
    wire [1:0] dma_rows_lane=dma_rows_load ? 2'd0 : 2'd2;
    wire [1:0] dma_rows_bank;
    wire [ROW_BITS-1:0] dma_rows_row;
    wire [31:0] dma_rows_address;
    wire [22:0] dma_rows_bytes;
    wire writing_rows=!dma_rows_ready;
    wire project_ready,project_done,project_error,weight_valid,native_feed,native_first,native_last,scale_start;
    wire [1:0] weight_bank,weight_lane,native_b;
    wire [ROW_BITS-1:0] native_row;
    wire [31:0] weight_address;
    wire [22:0] weight_bytes;
    wire [15:0] scale_gamma,scale_beta,scale_dest,scale_pitch;
    wire array_commit;
    wire [3:0] raw_dma_done,raw_dma_error;
    wire raw_dma_reject;
    wire projecting=!project_ready;
    assign tile_valid=!projecting && array_commit;
    wire [3:0] dma_visible=projecting ? 4'b0101 : writing_rows ? ~(4'b1<<dma_rows_lane) : 4'b1111;
    assign dma_done=raw_dma_done & dma_visible;
    assign dma_error=raw_dma_error & dma_visible;
    assign cmd_reject=raw_dma_reject && !projecting && !writing_rows;
    wire add_ready,add_read,add_write,add_done,add_reject;
    wire [1:0] add_a_bank,add_b_bank,add_dst_bank;
    wire [ROW_BITS-1:0] add_a_row,add_b_row,add_dst_row;
    wire [511:0] add_data;
    wire quant_ready,quant_read,quant_write,quant_done,quant_reject;
    wire [1:0] quant_src_bank,quant_dst_bank;
    wire [ROW_BITS-1:0] quant_src_row,quant_dst_row;
    wire [511:0] quant_data;
    wire dequant_ready, dequant_read, dequant_done, dequant_reject;
    wire quant_format_valid,quant_format_out_ready,dequant_format_valid;
    wire [511:0] quant_format_data,dequant_format_row_scale,dequant_format_col_scale;
    wire [31:0] quant_format_scale;
    wire [255:0] quant_format_result,dequant_format_result;
    wire [3:0] vpu_format_ready,vpu_format_out_valid,vpu_format_error;
    wire [63:0] ndq_mask;
    wire local_dq=command[`GC_OP]==7'h62;
    wire ndq_command=command[`GC_OP]==7'h66 || local_dq;
    wire ndq_ready,ndq_rd,ndq_wr,ndq_done,ndq_reject,ndq_valid,ndq_out_ready;
    wire [ROW_BITS-1:0] ndq_src,ndq_scale,ndq_dst;
    wire [511:0] ndq_acc,ndq_cols,ndq_data;
    wire [31:0] ndq_factor;
    wire format_dequantize=!ndq_ready || !dequant_ready;
    wire format_input_ready=&vpu_format_ready;
    wire format_result_valid=&vpu_format_out_valid;
    wire format_input_accepted=format_input_ready && (!ndq_ready ? ndq_valid : format_dequantize ? dequant_format_valid : quant_format_valid);
    wire format_out_ready=!ndq_ready ? ndq_out_ready : format_dequantize || quant_format_out_ready;
    wire [1:0] dequant_src_bank;
    wire [ROW_BITS-1:0] dequant_src_row;
    wire [511:0] mul_data,line_sum;
    wire [127:0] add_left,add_right,add_return;
    wire [3:0] add_enable;
    wire [100:0] scalar_req;
    wire [18:0] scalar_rsp;

    wire vpu_mul_active;
    wire line_fire=!add_ready && !vpu_mul_active && (&compute_rsp_valid[1:0]);

    wire mul_valid = vpu_mul_active && (&compute_rsp_valid[1:0]);
    for(genvar vpu=0;vpu<4;vpu++) begin: vpu_format_units
        wire [18:0] local_rsp;
        if(vpu==0) assign scalar_rsp=local_rsp;
        vpu_format formatter(.scalar_req(vpu==0 ? scalar_req : 101'd0),.scalar_rsp(local_rsp),.line_fire,.line_sum(line_sum[vpu*128+:128]),
            .add_left(add_left[vpu*32+:32]),.add_right(add_right[vpu*32+:32]),
            .add_enable(add_enable[vpu]),.add_return(add_return[vpu*32+:32]),.clk,.rst_n,.mul_valid,
            .mul_a(compute_rsp_data[0][128*vpu+:128]),.mul_b(compute_rsp_data[1][128*vpu+:128]),
            .products(mul_data[128*vpu+:128]),.dequantize(format_dequantize),
            .in_valid(format_input_accepted),.in_ready(vpu_format_ready[vpu]),
            .quant_data(quant_format_data[128*vpu+:128]),
            .accumulators(!ndq_ready ? ndq_acc[128*vpu+:128] : result_data[128*vpu+:128]),
            .row_scales(!ndq_ready ? {4{ndq_factor}} : dequant_format_row_scale[128*vpu+:128]),
            .channel_scales(!ndq_ready ? ndq_cols[128*vpu+:128] : dequant_format_col_scale[128*vpu+:128]),.quant_scale(quant_format_scale),
            .out_valid(vpu_format_out_valid[vpu]),.error(vpu_format_error[vpu]),.out_ready(format_out_ready),
            .quant_result(quant_format_result[64*vpu+:64]),.dequant_result(dequant_format_result[64*vpu+:64]));
    end
    wire transpose_ready, transpose_read, transpose_write, transpose_done, transpose_reject;
    wire [1:0] transpose_src_bank, transpose_dst_bank;
    wire [ROW_BITS-1:0] transpose_src_row, transpose_dst_row;
    wire [511:0] transpose_data;
    wire [1:0] read_a_bank = !st_ready ? st_bank : !ndq_ready ? 2'd2 : !panel_ready ? panel_src_bank : g_active ? 2'd0 : projecting ? 2'd0 : !add_ready ? add_a_bank : !quant_ready ? quant_src_bank : !dequant_ready ? dequant_src_bank : transpose_ready ? a_bank : transpose_src_bank;
    wire [ROW_BITS-1:0] read_a_row = !st_ready ? st_src : !ndq_ready ? ndq_src : !panel_ready ? panel_src_row : g_active ? g_ra : projecting ? native_row : !add_ready ? add_a_row : !quant_ready ? quant_src_row : !dequant_ready ? dequant_src_row : transpose_ready ? a_row : transpose_src_row;
    wire [1:0] read_b_bank = !ndq_ready ? 2'd3 : projecting ? native_b : add_ready ? b_bank : add_b_bank;
    wire [ROW_BITS-1:0] read_b_row = !ndq_ready ? ndq_scale : projecting ? weight_row : add_ready ? b_row : add_b_row;
    wire [31:0] row_store_base = command[`GC_RS1];
    wire [31:0] row_store_shape = command[`GC_RS2];
    wire access_free=st_ready && ndq_ready && panel_ready && g_ready && !busy && !issue_valid && transpose_ready && dequant_ready && quant_ready && add_ready && project_ready && dma_rows_ready;
    assign cmd_ready=dma_cmd_ready && access_free;
    assign copy_ready=dma_copy_ready && access_free;
    // Lane 2 only reads C. It can drain a completed matrix while the next
    // projection reads A and B/D and writes a disjoint range in C.
    reg [15:0] saving_first,saving_end;
    reg saving_c;
    always @(posedge clk) begin
        if(!rst_n) saving_c<=0;
        else if(cmd_valid && cmd_ready && cmd_lane==2 && !cmd_load) begin
            saving_c<=cmd_bank==2;
            saving_first<={cmd_bank,cmd_row};
            saving_end<={cmd_bank,cmd_row}+((cmd_bytes+23'd63)>>6);
        end
    end
    wire concurrent_save=projection_command && dma_busy==4'b0100 && saving_c &&
        (saving_end<=cfg_vec_k || {1'b0,cfg_vec_k}+row_store_shape[31:16]<=saving_first);
    // Permit only externally accepted KV-lane scale reads into bank C.
    // Quantization reads/writes other banks, except for two gamma lines.
    reg scale_pending;
    reg [15:0] scale_first;
    always @(posedge clk) begin
        if(!rst_n) scale_pending<=0;
        else if(cmd_valid && cmd_ready && cmd_lane==3) begin
            scale_pending<=cmd_load && cmd_bank==2 && cmd_bytes!=0 &&
                ({1'b0,cmd_row}+((cmd_bytes+23'd63)>>6) <= (1<<ROW_BITS));
            scale_first<={cmd_bank,cmd_row};
        end else if(!dma_busy[3] || dma_done[3] || dma_error[3] || dma_fault[3]) scale_pending<=0;
    end
    wire concurrent_scale=direct_quant_command && dma_busy==4'b1000 && scale_pending &&
        cfg_gamma_line[ROW_BITS+:2]==2 && {1'b0,cfg_gamma_line}+17'd2<={1'b0,scale_first} &&
        row_store_base[ROW_BITS+:2]!=2 && row_store_base[16+ROW_BITS+:2]!=2;
    // Lane 0 stays visible to firmware while projecting. No early read of A.
    reg loading_operand_a;
    always @(posedge clk) begin
        if(!rst_n) loading_operand_a<=0;
        else if(cmd_valid && cmd_ready && cmd_lane==0)
            loading_operand_a<=cmd_load && cmd_bank==0 && cmd_row==0;
        else if(!dma_busy[0] || raw_dma_done[0] || raw_dma_error[0] || dma_fault[0])
            loading_operand_a<=0;
    end
    wire start_weights_early=projection_command && loading_operand_a &&
        dma_busy==4'b0001 && !(|dma_fault) && !raw_dma_error[0];
    wire operand_a_ready=!dma_busy[0] && !dma_fault[0] && !raw_dma_error[0];
    // synthesis translate_off
    always @(posedge clk) if(rst_n && projecting && dma_busy[0] && compute_rd_valid!=0)
        $fatal(1,"TE read before operand A DMA completed");
    // synthesis translate_on
    assign sfu_issue_ready=(!armed || (projection_command && !dual_projection_command && row_store_shape[15:0]<=(1<<ROW_BITS) && &engines_ready)) && (!(g_cmd || stream_cmd) || (dma_copy_ready && !(|dma_busy))) && !busy && store_ready && ((dma_copy_ready && !(|dma_busy)) || concurrent_save || concurrent_scale || start_weights_early);
    wire [3:0][11:0] write_row;
    assign gm='1;
`ifdef SFU_SOFTMAX_LANES
    localparam integer SOFTMAX_LANES=`SFU_SOFTMAX_LANES;
`else
    localparam integer SOFTMAX_LANES=8;
`endif

    wire sfu_issue = issue_valid && sfu_issue_ready;
    wire [2:0] mode_in=armed ? (bg_soft ? 0 : 1) : soft_command ? 0 :
        rope_command ? 1 : rms_command ? 2 : solo_command ? 4 : 3;
    sfu_vpu_top #(.LANES(SOFTMAX_LANES)) sfu(
        .scalar_req,.scalar_rsp,.add_left,.add_right,.add_enable,.add_return,
        .mode(mode_in),.op(vector_mode),
        .start((sfu_issue && panel_command && !arm_cmd) || (bg_launch && unit_ready)),
        .nl_shape(armed ? bg_shape : soft_command && !extended_soft ? 32'd0 :
             solo_command && row_store_shape[31:16]==0 ? {16'd1,row_store_shape[15:0]} : row_store_shape),
        .source(armed ? bg_base[15:0] : row_store_base[15:0]),
        .destination(armed ? bg_base[31:16] : row_store_base[31:16]),
        .scale(armed ? bg_scale : cfg_scale_fp16),.gamma(cfg_gamma_line),
        .sin_base(armed ? bg_sin : cfg_rope_sin_line),.cos_base(armed ? bg_cos : cfg_rope_cos_line),
        .ready(unit_ready),.rd_valid(unit_read),.wr_valid(unit_write),.nl_done(unit_done),.reject(unit_reject),
        .src_bank(panel_src_bank),.dst_bank(panel_dst_bank),.src_row(panel_src_row),.dst_row(panel_dst_row),
        .rd_ready(armed ? compute_rd_ready[5] : compute_rd_ready[0]),
        .rsp_valid(armed ? compute_rsp_valid[5] : compute_rsp_valid[0]),
        .wr_ready(armed ? compute_wr_ready[5] : compute_wr_ready[0]),
        .rsp_data(armed ? compute_rsp_data[5] : compute_rsp_data[0]),.wr_data(panel_data),
.load_valid(1'b0),.param_enable(1'b0),.load_data(32'b0),.load_page(7'b0),
        .load_ready(),.loaded(),.clk,.rst_n,.busy(vec_busy),.done(vec_done),.format_error(vec_error),.command,
        .issue_valid(issue_valid && sfu_issue_ready && !ndq_command && !panel_command && !stream_cmd && !g_cmd && !row_store_command && !transpose_command && !dequant_command && !quant_command && !unsupported_cmd && !add_command && !projection_command && !dma_rows_command),.cfg({cfg_lut_accurate,cfg_rms_accurate,cfg_rope_cos_line,cfg_rope_sin_line,cfg_rope_pos,cfg_rope_dim,cfg_rope_rows,cfg_vec_transpose,cfg_vec_dst_offset,cfg_vec_src0_offset,cfg_vec_imm,cfg_vec_k,cfg_vec_m,cfg_vec_scale_fp16,cfg_vec_opcode,cfg_vec_src1_line,cfg_causal,cfg_scale_fp16,cfg_beta_line,cfg_gamma_line}),
        .line(compute_rsp_data[5:2]),.rd(gr),.wr(gw),.rr(grow),.ww(write_row),.wd(gd));
    // synthesis translate_off
    // Simulation contract for the exclusive one-cycle SRAM interface.
    reg [3:0] expected_response;
    integer starts=0,commits=0;
    always @(posedge clk) begin
        expected_response<=rst_n ? gr : 0;
        if(rst_n) begin
            if(ROW_BITS!=12) $fatal(1,"wrong SRAM depth");
            if((gr & ~compute_rd_ready[5:2])!==0 || (gw & ~compute_wr_ready[5:2])!==0)
                $fatal(1,"lost SRAM grant");
            if((expected_response & ~compute_rsp_valid[5:2])!==0) $fatal(1,"late SRAM data");
            if(sfu.issue_valid) begin
                starts<=starts+1;
                $display("MIX_START op=%h",command[`GC_OP]);
            end
            if(done) begin
                commits<=commits+1;
                $display("MIX_DONE writes=%0d",commits+1);
            end
        end
    end
    // synthesis translate_on
    // Keep output accumulators stable while a result is being drained.
    wire raw_store_ready, row_store_ready;
    assign store_ready=st_ready && ndq_ready && panel_ready && g_ready && raw_store_ready && row_store_ready && transpose_ready && dequant_ready && quant_ready && add_ready && project_ready && dma_rows_ready && !busy;

    wire allow_feed=access_free && store_ready && !store_start && a_bank!=b_bank;
    assign feed_ready = allow_feed && issue_ready;
    for(genvar bank=0; bank<4; bank++) begin : owners
        assign compute_rd_owner[bank] = armed && bank==3 ? 3'd5 : projecting && bank==2 ? 3'd4 : vec_busy ? 3'd2+bank : read_a_bank == bank ? 2'd0 :
                                        read_b_bank == bank ? 2'd1 : 3'd7;
        assign compute_wr_owner[bank] = armed && bank==3 ? 3'd5 : vec_busy ? 3'd2+bank : wr_bank == bank ? 2'd0 : 3'd7;
    end
    reg [1:0] cooldown;
    wire issue_raw;
    assign issue_ready=issue_raw && cooldown==0;
    always @(posedge clk or negedge rst_n)
        if(!rst_n) cooldown<=0;
        else if(&compute_rd_valid) cooldown<=3;
        else if(cooldown!=0) cooldown<=cooldown-1;
    operand_issue issue(.clk,.rst_n,.feed_valid(projecting ? (native_feed && operand_a_ready) : feed_valid && allow_feed),
        .first(projecting ? native_first : first),.last(projecting ? native_last : last),
        .accumulate(!projecting && accumulate),.mode(projecting ? 4'd1 : mode),.feed_ready(issue_raw),
        .bank_ready(compute_rd_ready[1:0] & {2{cooldown==0}}),.bank_read(compute_rd_valid),
        .te_valid,.te_first,.te_last,.te_accumulate,.te_mode);
    wire te_step = te_valid && (&compute_rsp_valid[1:0]);

    wire bg_legal=(row_store_base[15:0]>>ROW_BITS)==3 &&
        (arm_soft ? (row_store_base[31:16]>>ROW_BITS)==3 :
         (cfg_rope_sin_line>>ROW_BITS)==3 && (cfg_rope_cos_line>>ROW_BITS)==3);
    always @(posedge clk) begin
        arm_ack<=0;
        if(!rst_n) armed<=0;
        else if(sfu_issue && arm_cmd && bg_legal) begin
            armed<=1; arm_ack<=1; bg_soft<=arm_soft;
            bg_base<=row_store_base;bg_shape<=row_store_shape;
            bg_sin<=cfg_rope_sin_line;bg_cos<=cfg_rope_cos_line;bg_scale<=cfg_scale_fp16;
        end else if(unit_done || unit_reject) armed<=0;
    end
`ifndef SYNTHESIS
    always @(posedge clk) if(rst_n && armed) begin
        if((bg_read && panel_src_bank!=3) || (bg_write && panel_dst_bank!=3) ||
          (compute_rd_valid[0] && read_a_bank==3) || (compute_rd_valid[1] && read_b_bank==3) ||
          (wr_valid && wr_bank==3) || (projecting && weight_valid && weight_bank==3))
            $fatal(1,"GQA D port conflict");
    end
`endif
    wire vpu_add_active=!add_ready;
    wire sfu_active=!unit_ready;
    wire vpu_active=!ndq_ready || (!unit_ready && vector_mode==3) || vec_busy ||
                    !quant_ready || !dequant_ready || vpu_add_active || !transpose_ready;
    always @(posedge clk) begin
        if (!rst_n || (!profile_active && profile_start)) begin
            profile_active <= rst_n;
            profile_cycles <= 48'd0;
            profile_te_cycles <= 48'd0;
            profile_dma_cycles <= 48'd0;
            profile_sfu_cycles <= 48'd0;
            profile_vpu_cycles <= 48'd0;
        end else if (profile_stop) begin
            profile_active <= 1'b0;
        end else if (profile_active) begin
            profile_cycles <= profile_cycles + 48'd1;
            if (g_feed) profile_te_cycles <= profile_te_cycles + 48'd1;
            if ((|dma_busy) || (|g_rready) || (|g_arvalid)) profile_dma_cycles <= profile_dma_cycles + 48'd1;
            if (sfu_active) profile_sfu_cycles <= profile_sfu_cycles + 48'd1;
            if (vpu_active) profile_vpu_cycles <= profile_vpu_cycles + 48'd1;
        end
    end

    // Preserve the old 4x4 result packet order while issuing four quadrants.
    wire legacy_re,legacy_we;
    wire [11:0] legacy_ra,legacy_wa;
    wire [511:0] legacy_data,legacy_q;
    wire [63:0] legacy_mask;
    wire [31:0] rs1_g=command[`GC_RS1],rs2_g=command[`GC_RS2];
    wire g_bad=(command[`GC_OP]!=7'h6a && (|rs1_g[31:28] || |rs2_g[31:28])) || |rs2_g[15:14] || |cfg_gamma_line[15:12];
    decode_panel streaming(.clk,.rst_n,.start(sfu_issue && stream_cmd),.pv(command[`GC_OP]==7'h63),
        .base(row_store_base),.shape(row_store_shape),.ready(st_ready),.rd(st_rd),.wr(st_wr),
        .done(st_done),.reject(st_err),.bank(st_bank),.address(st_src),.destination(st_dst),
        .rd_ready(compute_rd_ready[0]),.rsp_valid(compute_rsp_valid[0]),.wr_ready(compute_wr_ready[0]),
        .data(compute_rsp_data[0]),.store_data(st_data),.mask(st_mask),
        .valid(st_v),.first(st_first),.last(st_last),.a(st_a),.b(st_b),.commit(st_commit),.sums(st_sums));
    gemm_engine array256(.stream(!st_ready),.svld(st_v),.sfirst(st_first),.slast(st_last),
        .sa(st_a),.sb(st_b),.stream_commit(st_commit),.stream_sums(st_sums),.clk,.rst_n,.start(sfu_issue && g_cmd && !g_bad),
        .gemv(command[`GC_OP]==7'h6a),.k(rs2_g[13:0]),.repeat_m1({rs1_g[31:28],rs2_g[31:28]}),.offset(rs1_g[27:0]),
        .a_base(rs2_g[27:16]),.c_base(cfg_gamma_line[11:0]),.ready(g_ready),.done(g_done),
        .error(g_err),.feed_cycles(),.wait_b_cycles(),
        .a_valid(g_rd),.a_ready(compute_rd_ready[0]),.a_addr(g_ra),.a_q(compute_rsp_data[0]),
        .c_valid(g_wr),.c_ready(compute_wr_ready[0]),.c_addr(g_wa),.c_data(g_data),
        .legacy_re,.legacy_we,.legacy_ra,.legacy_wa,.legacy_data,.legacy_mask,.legacy_q,
        .old_valid(te_step),.old_first(te_first),.old_last(te_last),.old_acc(te_accumulate),
        .old_mode(te_mode),.old_a(compute_rsp_data[0]),.old_b(compute_rsp_data[1]),
        .old_read(read_valid),.old_tile(read_tile),.old_result_valid(result_valid),
        .old_result(result_data),.old_done(array_commit),.physical_valid(g_feed),
        .arvalid(g_arvalid),.arready(g_arready),.araddr(g_araddr),.arlen(g_arlen),
        .rvalid(g_rvalid),.rready(g_rready),.rlast(g_rlast),.rresp(g_rresp),.rdata(g_rdata));
    // The command issuer submits store_start after tile_valid signals commit.
    wire [1:0] store_read, store_write, completed, rejected;
    wire [1:0][5:0] tile_index;
    wire [1:0][1:0] bank_index;
    wire [1:0][ROW_BITS-1:0] line_index;
    wire [1:0][511:0] line_data;
    wire row_selected = !row_store_ready;
    wire row_start = sfu_issue && row_store_command;
    wire address_ok = (row_store_base >> (ROW_BITS+2)) == 0;
    assign store_done = st_done || ndq_done || panel_done || (g_done && !g_err) || (|completed) || transpose_done || (dequant_done && !projecting) || quant_done || add_done || project_done || dma_rows_done;
    assign store_reject = st_err || ndq_reject || (sfu_issue && arm_cmd && !bg_legal) || panel_reject || (g_done && g_err) || (sfu_issue && g_cmd && g_bad) || (sfu_issue && unsupported_cmd) || (|rejected) || transpose_reject || (dequant_reject && !projecting) || quant_reject || add_reject || project_error || dma_rows_error ||
                          ((row_start || (sfu_issue && dequant_command)) && !address_ok);
    assign read_valid = |store_read;
    assign wr_valid = st_wr || ndq_wr || panel_write || g_wr || (|store_write) || transpose_write || quant_write || add_write;
    assign read_tile = tile_index[row_selected];
    assign wr_bank = !st_ready ? 2'd2 : !ndq_ready ? 2'd2 : !panel_ready ? panel_dst_bank : g_active ? 2'd2 : !add_ready ? add_dst_bank : !quant_ready ? quant_dst_bank : transpose_ready ? bank_index[row_selected] : transpose_dst_bank;
    assign wr_row = !st_ready ? st_dst : !ndq_ready ? ndq_dst : !panel_ready ? panel_dst_row : g_active ? g_wa : !add_ready ? add_dst_row : !quant_ready ? quant_dst_row : transpose_ready ? line_index[row_selected] : transpose_dst_row;
    assign wr_data = !st_ready ? st_data : !ndq_ready ? ndq_data : !panel_ready ? panel_data : g_active ? g_data : !add_ready ? add_data : !quant_ready ? quant_data : transpose_ready ? line_data[row_selected] : transpose_data;
    // Only forward a completed one-row 0x7c scale from this profile.
    // Copy the write accepted by SRAM, not a speculative format-pipeline value.
    reg [31:0] token_scale;
    reg [15:0] token_line;
    reg token_track,token_seen,token_valid;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            token_scale<=0;token_line<=0;token_track<=0;token_seen<=0;token_valid<=0;
        end else if(profile_start || profile_stop || quant_reject) begin
            token_valid<=0;token_track<=0;token_seen<=0;
        end else if(sfu_issue && quant_command) begin
            token_valid<=0;token_seen<=0;
            token_track<=!direct_quant_command && row_store_shape[31:16]==16'd1;
            token_line<=cfg_gamma_line;
        end else if(token_track) begin
            if(quant_write && compute_wr_ready[0] &&
               {quant_dst_bank,quant_dst_row}==token_line[ROW_BITS+1:0]) begin
                token_scale<=quant_data[31:0];
                token_seen<=1;
            end
            if(quant_done) begin
                token_valid<=token_seen || (quant_write && compute_wr_ready[0] &&
                    {quant_dst_bank,quant_dst_row}==token_line[ROW_BITS+1:0]);
                token_track<=0;
            end
        end
    end
    wire [31:0] chosen_scale=local_dq ?
        ((token_valid && row_store_shape==0) ? token_scale : 32'd0) : row_store_shape;
    native_dequant #(.ROW_BITS(ROW_BITS)) native_dq(.clk,.rst_n,.start(sfu_issue && ndq_command),
        .src(row_store_base[15:0]),.scales(row_store_base[31:16]),.dest(cfg_gamma_line),.elements(cfg_beta_line),.mask(ndq_mask),
        .row_scale(chosen_scale),.ready(ndq_ready),.rd(ndq_rd),.wr(ndq_wr),.done(ndq_done),.reject(ndq_reject),
        .src_row(ndq_src),.scale_row(ndq_scale),.dst_row(ndq_dst),.both_ready(&compute_rd_ready[1:0]),
        .both_valid(&compute_rsp_valid[1:0]),.wr_ready(compute_wr_ready[0]),.data(compute_rsp_data[0]),
        .scale_data(compute_rsp_data[1]),.wr_data(ndq_data),.format_valid(ndq_valid),.accumulators(ndq_acc),
        .channel_scales(ndq_cols),.activation_scale(ndq_factor),.format_ready(format_input_ready),
        .result_valid(format_result_valid),.result_error(|vpu_format_error),.result(dequant_format_result),
        .result_ready(ndq_out_ready));
    vpu_line_request #(.ROW_BITS(ROW_BITS)) line_request(.sum(line_sum),.clk,.rst_n,.start(sfu_issue && add_command),
        .swiglu(1'b0),.multiply(mul_command),.mul_data,.mul_active(vpu_mul_active),
        .source_a(row_store_base[15:0]),.source_b(row_store_base[31:16]),.destination(row_store_shape[15:0]),
        .lines(row_store_shape[31:16]),.ready(add_ready),.rd_valid(add_read),.wr_valid(add_write),
        .done(add_done),.reject(add_reject),.a_bank(add_a_bank),.b_bank(add_b_bank),.wr_bank(add_dst_bank),
        .a_row(add_a_row),.b_row(add_b_row),.wr_row(add_dst_row),.both_ready(&compute_rd_ready[1:0]),
        .both_valid(&compute_rsp_valid[1:0]),.wr_ready(compute_wr_ready[0]),.a_data(compute_rsp_data[0]),
        .b_data(compute_rsp_data[1]),.wr_data(add_data));
    quant_write_queue #(.ROW_BITS(ROW_BITS)) quant(.clk,.rst_n,.start(sfu_issue && quant_command),
        .direct_operand(direct_quant_command),
        .source(row_store_base[15:0]),.destination(row_store_base[31:16]),.scale_line(cfg_gamma_line),
        .width(row_store_shape[15:0]),.rows(row_store_shape[31:16]),
        .ready(quant_ready),.rd_valid(quant_read),.wr_valid(quant_write),.done(quant_done),.reject(quant_reject),
        .rd_bank(quant_src_bank),.rd_row(quant_src_row),.wr_bank(quant_dst_bank),.wr_row(quant_dst_row),
        .rd_ready(compute_rd_ready[0]),.rsp_valid(compute_rsp_valid[0]),.wr_ready(compute_wr_ready[0]),
        .rsp_data(compute_rsp_data[0]),.wr_data(quant_data),
        .format_valid(quant_format_valid),.format_out_ready(quant_format_out_ready),
        .format_data(quant_format_data),.format_scale(quant_format_scale),
        .format_ready(format_input_ready),.format_result_valid(format_result_valid && !format_dequantize),
        .format_error(|vpu_format_error),.format_result(quant_format_result));
    projection_seq #(.ROW_BITS(ROW_BITS)) projection(.clk,.rst_n,.start(sfu_issue && projection_command),
        .dual_weight(dual_projection_command),.four_slots(four_slots_command),.weight_row,.dma_row(weight_dma_row),
        .weights(row_store_base),.width(row_store_shape[15:0]),.columns(row_store_shape[31:16]),
        .gamma_line(cfg_gamma_line),.beta_line(cfg_beta_line),.output_line(cfg_vec_k),
        .ready(project_ready),.done(project_done),.reject(project_error),.dma_lane(weight_lane),
        .dma_valid(weight_valid),.dma_bank(weight_bank),.dma_address(weight_address),.dma_bytes(weight_bytes),
        .dma_ready(dma_cmd_ready),.dma_reject(raw_dma_reject || raw_dma_error[0] || dma_fault[0]),
        .dma_done({raw_dma_done[3],raw_dma_done[1]}),.dma_error({raw_dma_error[3],raw_dma_error[1]}),
        .feed_valid(native_feed),.first(native_first),.last(native_last),.b_bank(native_b),.operand_row(native_row),
        .feed_ready(issue_ready && operand_a_ready),.tile_valid(array_commit),.scale_start,.row_scales(scale_gamma),.col_scales(scale_beta),
        .destination(scale_dest),.stride(scale_pitch),.scale_ready(dequant_ready),.scale_done(dequant_done),.scale_reject(dequant_reject));
    dequant_store #(.ROW_BITS(ROW_BITS)) dequant(.clk,.rst_n,
        .start(scale_start || (sfu_issue && dequant_command && address_ok)),
        .gamma_line(projecting ? scale_gamma : cfg_gamma_line),.beta_line(projecting ? scale_beta : cfg_beta_line),
        .destination(projecting ? scale_dest : row_store_base[15:0]),.row_count(projecting ? 16'd32 : row_store_shape[15:0]),
        .row_stride(projecting ? scale_pitch : row_store_shape[31:16]),
        .ready(dequant_ready),.done(dequant_done),.reject(dequant_reject),
        .scale_read(dequant_read),.scale_bank(dequant_src_bank),.scale_row(dequant_src_row),
        .scale_ready(projecting ? compute_rd_ready[4] : compute_rd_ready[0]),
        .scale_valid(projecting ? compute_rsp_valid[4] : compute_rsp_valid[0]),
        .scale_data(projecting ? compute_rsp_data[4] : compute_rsp_data[0]),
        .row_start(row_start && address_ok),.row_data(result_data),
        .row_ready(row_store_ready),.row_done(completed[1]),.row_reject(rejected[1]),
        .read_valid(store_read[1]),.read_tile(tile_index[1]),.result_valid,
        .format_valid(dequant_format_valid),.format_row_scale(dequant_format_row_scale),
        .format_col_scale(dequant_format_col_scale),.format_ready(format_input_ready),
        .format_result_valid(format_result_valid && format_dequantize),
        .format_error(|vpu_format_error),.format_result(dequant_format_result),
        .wr_valid(store_write[1]),.wr_ready(compute_wr_ready[0]),.wr_bank(bank_index[1]),.wr_row(line_index[1]),.wr_data(line_data[1]));
    tile_transpose #(.ROW_BITS(ROW_BITS),.ENABLE_PACKED_SFU(1'b1),.PACKED_SFU_ROWS(2),.PIPE_PACKED_SFU(1'b1)) transpose_tile(.clk,.rst_n,
        .start(sfu_issue && transpose_command),.source(row_store_base[15:0]),
        .destination(row_store_base[31:16]),.pitch(row_store_shape[15:0]),
        .layout(row_store_shape[17:16]),.chunks(row_store_shape[31:18]),
        .ready(transpose_ready),.rd_valid(transpose_read),.wr_valid(transpose_write),
        .done(transpose_done),.reject(transpose_reject),
        .rd_bank(transpose_src_bank),.rd_row(transpose_src_row),
        .wr_bank(transpose_dst_bank),.wr_row(transpose_dst_row),
        .rd_ready(compute_rd_ready[0]),.rsp_valid(compute_rsp_valid[0]),
        .wr_ready(compute_wr_ready[0]),.rsp_data(compute_rsp_data[0]),.wr_data(transpose_data));
    tile_store #(.ROW_BITS(ROW_BITS)) store(.clk,.rst_n,.start(store_start && access_free && row_store_ready),
        .dst_bank,.dst_row,.ready(raw_store_ready),.done(completed[0]),.reject(rejected[0]),
        .read_valid(store_read[0]),.read_tile(tile_index[0]),.result_valid,.result_data,.wr_valid(store_write[0]),
        .wr_ready(compute_wr_ready[0]),.wr_bank(bank_index[0]),.wr_row(line_index[0]),.wr_data(line_data[0]));
    dma_store_rows #(.ROW_BITS(ROW_BITS)) matrix_writeback(.clk,.rst_n,.start(sfu_issue && dma_rows_command),
        .load(dma_rows_load_command),.dma_load(dma_rows_load),
        .destination(row_store_base),.source(row_store_shape[15:0]),.row_bytes(row_store_shape[31:16]),
        .rows(cfg_vec_m),.hbm_pitch(cfg_vec_k),.ready(dma_rows_ready),.done(dma_rows_done),.reject(dma_rows_error),
        .dma_valid(dma_rows_valid),.dma_ready(dma_cmd_ready),.dma_done(raw_dma_done[dma_rows_lane]),
        .dma_error(raw_dma_error[dma_rows_lane] || raw_dma_reject),.dma_bank(dma_rows_bank),.dma_row(dma_rows_row),
        .dma_address(dma_rows_address),.dma_bytes(dma_rows_bytes));
    hbm_dma_top #(.ROW_BITS(ROW_BITS),.COMPUTE_CLIENTS(6)) dma(
        .cmd_valid(projecting ? weight_valid : writing_rows ? dma_rows_valid : cmd_valid && access_free),.cmd_ready(dma_cmd_ready),
        .cmd_row(projecting ? weight_dma_row : writing_rows ? dma_rows_row : cmd_row),
        .cmd_load(projecting || (writing_rows ? dma_rows_load : cmd_load)),
        .cmd_lane(projecting ? weight_lane : writing_rows ? dma_rows_lane : cmd_lane),
        .cmd_bank(projecting ? weight_bank : writing_rows ? dma_rows_bank : cmd_bank),
        .cmd_addr(projecting ? {32'b0,weight_address} : writing_rows ? {32'b0,dma_rows_address} : cmd_addr),
        .cmd_bytes(projecting ? weight_bytes : writing_rows ? dma_rows_bytes : cmd_bytes),
        .cmd_reject(raw_dma_reject),.dma_done(raw_dma_done),.dma_error(raw_dma_error),
        .copy_valid(copy_valid && access_free),.copy_ready(dma_copy_ready),
        .compute_rd_valid({armed ? bg_read : gr[3],projecting ? dequant_read : gr[2],gr[1:0],compute_rd_valid[1] || add_read || ndq_rd,st_rd || ndq_rd || panel_read || g_rd || compute_rd_valid[0] || transpose_read || (dequant_read && !projecting) || quant_read || add_read}),
        .compute_rd_bank({8'he4,read_b_bank,read_a_bank}),
        .compute_rd_row({armed ? panel_src_row : grow[3],projecting ? dequant_src_row : grow[2],grow[1:0],read_b_row,read_a_row}),
        .compute_wr_valid({armed ? bg_write : gw[3],gw[2:0],1'b0,wr_valid}),.compute_wr_bank({8'he4,2'd0,wr_bank}),
        .compute_wr_row({armed ? panel_dst_row : write_row[3],write_row[2:0],{ROW_BITS{1'b0}},wr_row}),.compute_wr_data({armed ? panel_data : gd[3],gd[2:0],512'd0,wr_data}),
        .compute_wr_mask({armed ? {64{1'b1}} : gm[3],gm[2:0],64'd0,!st_ready ? st_mask : !ndq_ready ? ndq_mask : {64{1'b1}}}),.*);
endmodule
