// CSR register map of csr_ctrl (see doc/DUT_Spec.md section 4).
// Included inside tilemc_dv_pkg, before any class that uses it. Sequences,
// the reference model and the tests share these names instead of repeating
// raw addresses such as 32'h1000_0010.

localparam bit [31:0]   CSR_BASE     = 32'h1000_0000;
localparam int unsigned CSR_ROW_BITS = 12;                       // accel_top ROW_BITS
localparam bit [31:0]   CSR_SRAM_ROWS = 32'd1 << CSR_ROW_BITS;   // 4096

// Word offsets (offset = addr[9:2]).
localparam bit [7:0] CSR_OFF_VERSION_ID   = 8'h00;
localparam bit [7:0] CSR_OFF_STATUS       = 8'h01;
localparam bit [7:0] CSR_OFF_EVENTS       = 8'h02;
localparam bit [7:0] CSR_OFF_DISPATCH     = 8'h03;
localparam bit [7:0] CSR_OFF_CPU_MAILBOX  = 8'h04;
localparam bit [7:0] CSR_OFF_HOST_REQUEST = 8'h05;
localparam bit [7:0] CSR_OFF_SRAM_ROWS    = 8'h06;
localparam bit [7:0] CSR_OFF_ARGS_FIRST   = 8'h10;   // ARGS[0..3]
localparam bit [7:0] CSR_OFF_ARGS_LAST    = 8'h13;
localparam bit [7:0] CSR_OFF_SFU_FIRST    = 8'h20;   // SFU_WORDS[0..6]
localparam bit [7:0] CSR_OFF_SFU_LAST     = 8'h26;
localparam bit [7:0] CSR_OFF_CFG_FIRST    = 8'h30;   // SFU_CFG[0..17] + SFU_ACC_CFG
localparam bit [7:0] CSR_OFF_CFG_LAST     = 8'h42;
localparam bit [7:0] CSR_OFF_PROF_FIRST   = 8'h50;   // PROFILE_CNT[0..9]
localparam bit [7:0] CSR_OFF_PROF_LAST    = 8'h59;
localparam bit [7:0] CSR_OFF_HBM_FIRST    = 8'h60;   // HBM_ACCEPT[0..21]
localparam bit [7:0] CSR_OFF_HBM_LAST     = 8'h75;
localparam bit [7:0] CSR_OFF_TICK_FIRST   = 8'h76;   // TICK_WINDOW (begin/end tick)
localparam bit [7:0] CSR_OFF_TICK_LAST    = 8'h79;
localparam bit [7:0] CSR_OFF_HBM_OVERFLOW = 8'h7a;
localparam bit [7:0] CSR_OFF_HBM_MAGIC    = 8'h7b;

// Fixed values.
localparam bit [31:0] CSR_VERSION_ID_VAL  = 32'h5535_3001;
localparam bit [31:0] CSR_HBM_MAGIC_VAL   = 32'h4832_3536;
localparam bit [31:0] CSR_STATUS_RESET    = 32'h0000_1c00;
// Bits that must always read as zero.
localparam bit [31:0] CSR_STATUS_RSVD     = 32'hffff_c000;   // STATUS[31:14]
localparam bit [31:0] CSR_EVENTS_RSVD     = 32'hffff_0000;   // EVENTS[31:16]
localparam bit [31:0] CSR_PROF_HI_RSVD    = 32'hffff_0000;   // upper word of 48-bit counters
localparam bit [31:0] CSR_OVERFLOW_RSVD   = 32'hffc0_0000;   // HBM_OVERFLOW[31:22]

// DISPATCH opcodes.
localparam bit [2:0] CSR_OP_DMA           = 3'd1;
localparam bit [2:0] CSR_OP_FEED          = 3'd2;
localparam bit [2:0] CSR_OP_STORE         = 3'd3;
localparam bit [2:0] CSR_OP_SFU           = 3'd4;
localparam bit [2:0] CSR_OP_COPY          = 3'd5;
localparam bit [2:0] CSR_OP_PROFILE_START = 3'd6;
localparam bit [2:0] CSR_OP_PROFILE_STOP  = 3'd7;

// STATUS bit positions (offset 0x01, DUT_Spec section 4.2).
localparam int CSR_STAT_BUSY_BIT        = 8;
localparam int CSR_STAT_FEED_VALID_BIT  = 9;
localparam int CSR_STAT_SFU_READY_BIT   = 10;
localparam int CSR_STAT_STORE_READY_BIT = 11;
localparam int CSR_STAT_COPY_READY_BIT  = 12;
localparam int CSR_STAT_PROFILE_BIT     = 13;

// EVENTS bit positions & masks (offset 0x02, DUT_Spec section 4.2).
localparam int CSR_EVT_TILE_VALID_BIT   = 8;
localparam int CSR_EVT_DONE_BIT         = 9;
localparam int CSR_EVT_FORMAT_ERR_BIT   = 10;
localparam int CSR_EVT_CMD_REJECT_BIT   = 11;
localparam int CSR_EVT_STORE_DONE_BIT   = 12;
localparam int CSR_EVT_STORE_REJECT_BIT = 13;
localparam int CSR_EVT_COPY_DONE_BIT    = 14;
localparam int CSR_EVT_COPY_ERROR_BIT   = 15;

localparam bit [31:0] CSR_EVT_TILE_VALID_MASK   = 32'h1 << CSR_EVT_TILE_VALID_BIT;
localparam bit [31:0] CSR_EVT_DONE_MASK         = 32'h1 << CSR_EVT_DONE_BIT;
localparam bit [31:0] CSR_EVT_FORMAT_ERR_MASK   = 32'h1 << CSR_EVT_FORMAT_ERR_BIT;
localparam bit [31:0] CSR_EVT_CMD_REJECT_MASK   = 32'h1 << CSR_EVT_CMD_REJECT_BIT;
localparam bit [31:0] CSR_EVT_STORE_DONE_MASK   = 32'h1 << CSR_EVT_STORE_DONE_BIT;
localparam bit [31:0] CSR_EVT_STORE_REJECT_MASK = 32'h1 << CSR_EVT_STORE_REJECT_BIT;
localparam bit [31:0] CSR_EVT_COPY_DONE_MASK    = 32'h1 << CSR_EVT_COPY_DONE_BIT;
localparam bit [31:0] CSR_EVT_COPY_ERROR_MASK   = 32'h1 << CSR_EVT_COPY_ERROR_BIT;

// Common OP_SFU GC_OP codes (DUT_Spec section 5).
localparam bit [6:0] CSR_SFU_OP_DEPRECATED = 7'h30;
localparam bit [6:0] CSR_SFU_OP_SILU       = 7'h34;

// Access type of a register, used by sequences to pick targets.
typedef enum {
    CSR_UNMAPPED,   // read and write both return rsp_err
    CSR_RO_CONST,   // read-only, fixed value
    CSR_RO_DYN,     // read-only, value follows hardware state
    CSR_RO_HOST,    // read-only, mirrors the host_request port
    CSR_RW,         // plain read/write, byte-maskable
    CSR_RW1C,       // write-1-to-clear (EVENTS)
    CSR_WO          // write-only (DISPATCH)
} csr_kind_e;

function automatic bit [31:0] csr_addr(bit [7:0] offset);
    return CSR_BASE + {22'b0, offset, 2'b00};
endfunction

function automatic csr_kind_e csr_kind(bit [7:0] off);
    if (off == CSR_OFF_VERSION_ID || off == CSR_OFF_SRAM_ROWS || off == CSR_OFF_HBM_MAGIC)
        return CSR_RO_CONST;
    if (off == CSR_OFF_STATUS)       return CSR_RO_DYN;
    if (off == CSR_OFF_EVENTS)       return CSR_RW1C;
    if (off == CSR_OFF_DISPATCH)     return CSR_WO;
    if (off == CSR_OFF_CPU_MAILBOX)  return CSR_RW;
    if (off == CSR_OFF_HOST_REQUEST) return CSR_RO_HOST;
    if ((off >= CSR_OFF_ARGS_FIRST && off <= CSR_OFF_ARGS_LAST) ||
        (off >= CSR_OFF_SFU_FIRST  && off <= CSR_OFF_SFU_LAST)  ||
        (off >= CSR_OFF_CFG_FIRST  && off <= CSR_OFF_CFG_LAST))
        return CSR_RW;
    if ((off >= CSR_OFF_PROF_FIRST && off <= CSR_OFF_PROF_LAST) ||
        (off >= CSR_OFF_HBM_FIRST  && off <= CSR_OFF_HBM_OVERFLOW))
        return CSR_RO_DYN;
    return CSR_UNMAPPED;
endfunction
