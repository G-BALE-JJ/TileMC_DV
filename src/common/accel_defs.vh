`ifndef ACCEL_DEFS_VH
`define ACCEL_DEFS_VH
// 指令功能号取自 GOLEM roccAnalog.h；操作数布局由本单节点 RV32 ABI 定义。
// 本文件集中定义跨模块共享的编码字段，避免各处重复写位段常数。
// funct7：CONFIG=0x17 为本工程扩展；0x16 用于 TE 的 FP32->FP16 打包转换。
// GEMM=0x11 是本工程的 8x8 tile 计算指令；MVM(0x03) 不再由 RTL 接受。
// GEMM 复用当前 tile 数据通路，M=1 或 N=1 时可完成向量乘法特例。
// 普通指令使用 custom-0 opcode 和 funct3=7（rd/rs1/rs2 均有效）；wait 使用
// funct3=4（仅 rd 有效，rs1/rs2 固定为 x0）。
`define ACCEL_MM2GM      7'h0d
`define ACCEL_GM2MM      7'h0e
`define ACCEL_CONFIG     7'h17
`define ACCEL_CFG_DMA    3'd7
// GEMM_CONFIG stores the TE register image until the next GEMM_CONFIG:
// RS1 K[15:0], precision[18:16], M-1[21:19], N-1[24:22], flags[30:25].
// RS2 bias line[11:0], signed (query_start-key_start)[19:12].
// GEMM supplies 32-byte beat indices: A[11:0], B[23:12], OUT[11:0] in RS2.
`define ACCEL_GEMM_CONFIG 7'h18
// GEMM_CONFIG RS1: [30:25] are six flag bits. RTL constants below are
// absolute bit positions in the 32-bit register value.
`define ACCEL_GEMM_CFG_TRANSPOSE_B 25
`define ACCEL_GEMM_CFG_BIAS_EN     26
`define ACCEL_GEMM_CFG_REQUANT     27
`define ACCEL_GEMM_CFG_RELU        28
`define ACCEL_GEMM_CFG_CAUSAL_MASK 29
`define ACCEL_GEMM_CFG_ACCUMULATE  30
`define ACCEL_GEMM_CFG_PACK_OUTPUT 31
`define ACCEL_GEMM       7'h11
`define ACCEL_WAIT       7'h12
// FP16 SFU/VEC 指令由 funct7 选择算子；所有算子均读 rs1、rs2 并写回 rd，
// 因而 funct3 固定为 3'b111。funct3 不再承载算子编号。
`define ACCEL_FP16_SOFTMAX  7'h30
`define ACCEL_FP16_RMSNORM  7'h32
`define ACCEL_FP16_SILU     7'h34
`define ACCEL_FP16_ROPE     7'h35
`define ACCEL_FP16_VECTOR   7'h36
`define ACCEL_SFU_FORMAT    7'h37
`define ACCEL_FP16_SFU_FIRST `ACCEL_FP16_SOFTMAX
`define ACCEL_FP16_SFU_LAST  `ACCEL_SFU_FORMAT
`define ACCEL_FP16_SFU_CFG 7'h15
`define ACCEL_FP32_TO_FP16 7'h16
`define ACCEL_FP16_CFG_GAMMA       8'd0
`define ACCEL_FP16_CFG_BETA        8'd1
`define ACCEL_FP16_CFG_SCALE       8'd2
`define ACCEL_FP16_CFG_CAUSAL      8'd3
`define ACCEL_FP16_CFG_VEC_SRC1    8'd4
`define ACCEL_FP16_CFG_VEC_OPCODE  8'd5
`define ACCEL_FP16_CFG_VEC_SCALE   8'd6
`define ACCEL_FP16_CFG_VEC_M       8'd8
`define ACCEL_FP16_CFG_VEC_K       8'd9
`define ACCEL_FP16_CFG_VEC_IMM     8'd10
`define ACCEL_FP16_CFG_ROPE_ROWS   8'd11
`define ACCEL_FP16_CFG_ROPE_DIM    8'd12
`define ACCEL_FP16_CFG_ROPE_POS    8'd13
`define ACCEL_FP16_CFG_ROPE_SIN    8'd14
`define ACCEL_FP16_CFG_ROPE_COS    8'd15
`define ACCEL_FP16_CFG_VEC_SRC0_OFFSET 8'd16
`define ACCEL_FP16_CFG_VEC_DST_OFFSET  8'd17
`define ACCEL_FP16_CFG_VEC_TRANSPOSE   8'd18
`define ACCEL_FP16_CFG_VEC_PACKED      8'd19
`define ACCEL_FP16_CFG_RMS_ACCURATE    8'd20
`define ACCEL_FP16_CFG_LUT_ACCURATE    8'd21
`define ACCEL_FP16_VEC_ADD             2'd0
`define ACCEL_FP16_VEC_MUL             2'd1
`define ACCEL_FP16_VEC_COPY2D          2'd2
`define ACCEL_FP16_SFU_FUNCT3 3'h7
`define ACCEL_FP16_OP_SOFTMAX      3'd0
`define ACCEL_FP16_OP_RMSNORM      3'd2
`define ACCEL_FP16_OP_SILU         3'd4
`define ACCEL_FP16_OP_ROPE         3'd5
`define ACCEL_FP16_OP_VECTOR       3'd6
// Tiny-NPU-style INT8 operators use dedicated funct7 values for their
// dimensions and parameters.
`define ACCEL_INT8_VEC_ADD        7'h20
`define ACCEL_INT8_VEC_MUL        7'h21
`define ACCEL_INT8_VEC_SCALE_SHIFT 7'h22
`define ACCEL_INT8_VEC_CLAMP      7'h23
`define ACCEL_INT8_VEC_COPY2D     7'h24
`define ACCEL_INT8_SILU           7'h26
`define ACCEL_INT8_SELU           7'h27
`define ACCEL_INT8_EXP            7'h28
`define ACCEL_INT8_SOFTMAX        7'h29
`define ACCEL_INT8_RMSNORM        7'h2b
`define ACCEL_INT8_ROPE           7'h2c
// MM2GM RS2 bit 16 opts in to loading immutable DDR data without cache maintenance.
`define ACCEL_DMA_IMMUTABLE_LOAD_BIT 16

// Queue record includes primary and auxiliary read intervals. The latter
// covers FP16 SFU config operands (VEC src1, LN gamma/beta, RoPE tables), so
// DMA/TE dependency checks do not miss reads hidden behind ordered config.
`define ACCEL_CMD_W 209
`define GC_SEQ 31:0
`define GC_RS1 63:32
`define GC_RS2 95:64
`define GC_OP 102:96
`define GC_RD 103
`define GC_WR 104
`define GC_RBASE 120:105
`define GC_REND 137:121
`define GC_WBASE 153:138
`define GC_WEND 170:154
// 保留命令记录高位保存 funct3；DMA CONFIG 使用 funct3=7。
`define GC_FUNCT3 173:171
`define GC_R2BASE 191:176
`define GC_R2END 208:192
`endif
