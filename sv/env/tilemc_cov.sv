// Top-level functional coverage collector (pure black-box, external bus items only).
// All future module covergroups (MEM/ICB, DMA, SRAM, GEMM, TE, Attention,
// SFU, VPU, Concurrency, Profile) can be added in this file using additional
// `uvm_analysis_imp_decl(...) ports.

`uvm_analysis_imp_decl(_csr)

typedef enum {
    CSR_ERR_NONE,
    CSR_ERR_OUT_OF_RANGE,
    CSR_ERR_UNALIGNED,
    CSR_ERR_UNMAPPED_OFF,
    CSR_ERR_RO_WRITE,
    CSR_ERR_WO_READ,
    CSR_ERR_DISPATCH_WMASK,
    CSR_ERR_DISPATCH_OPCODE,
    CSR_ERR_DISPATCH_FEED
} csr_err_cause_e;

typedef enum {
    CSR_WR_GRP_MAILBOX,
    CSR_WR_GRP_ARGS,
    CSR_WR_GRP_SFU_WORDS,
    CSR_WR_GRP_SFU_CFG,
    CSR_WR_GRP_EVENTS
} csr_wr_grp_e;

typedef enum {
    CSR_W1C_KEEP_ZERO,
    CSR_W1C_KEEP_MASK,
    CSR_W1C_CLEAR_FULL,
    CSR_W1C_CLEAR_PARTIAL
} csr_w1c_act_e;

class tilemc_cov extends uvm_component;
    `uvm_component_utils(tilemc_cov)

    uvm_analysis_imp_csr #(csr_item, tilemc_cov) csr_export;

    // Last EVENTS value observed on an external CSR read (for black-box W1C coverage).
    bit [31:0] last_evt_read;

    // -------------------------------------------------------------------------
    // CSR Covergroups (F_CSR_01 .. F_CSR_05, F_RST_03)
    // -------------------------------------------------------------------------

    // Register offset, kind, direction, response status and backpressure.
    covergroup cg_csr_reg with function sample(
        bit [7:0]    offset,
        csr_kind_e   kind,
        bit          read,
        bit          rsp_err,
        int unsigned rsp_delay
    );
        option.per_instance = 1;

        cp_offset: coverpoint offset {
            bins version_id   = {CSR_OFF_VERSION_ID};
            bins status       = {CSR_OFF_STATUS};
            bins events       = {CSR_OFF_EVENTS};
            bins dispatch     = {CSR_OFF_DISPATCH};
            bins cpu_mailbox  = {CSR_OFF_CPU_MAILBOX};
            bins host_request = {CSR_OFF_HOST_REQUEST};
            bins sram_rows    = {CSR_OFF_SRAM_ROWS};
            bins args[]       = {[CSR_OFF_ARGS_FIRST:CSR_OFF_ARGS_LAST]};
            bins sfu_words[]  = {[CSR_OFF_SFU_FIRST:CSR_OFF_SFU_LAST]};
            bins sfu_cfg[]    = {[CSR_OFF_CFG_FIRST:CSR_OFF_CFG_LAST]};
            bins prof_cnt[]   = {[CSR_OFF_PROF_FIRST:CSR_OFF_PROF_LAST]};
            bins hbm_accept[] = {[CSR_OFF_HBM_FIRST:CSR_OFF_HBM_LAST]};
            bins tick_win[]   = {[CSR_OFF_TICK_FIRST:CSR_OFF_TICK_LAST]};
            bins hbm_overflow = {CSR_OFF_HBM_OVERFLOW};
            bins hbm_magic    = {CSR_OFF_HBM_MAGIC};
            bins undef        = {[8'h07:8'h0f], [8'h14:8'h1f], [8'h27:8'h2f],
                                 [8'h43:8'h4f], [8'h5a:8'h5f], [8'h7c:8'hff]};
        }

        cp_kind: coverpoint kind;

        cp_dir: coverpoint read {
            bins rd = {1'b1};
            bins wr = {1'b0};
        }

        cp_err: coverpoint rsp_err {
            bins ok  = {1'b0};
            bins err = {1'b1};
        }

        cp_bp: coverpoint rsp_delay {
            bins no_bp    = {0};
            bins bp_1     = {1};
            bins bp_multi = {[2:$]};
        }

        cx_kind_dir: cross cp_kind, cp_dir;
        cx_dir_bp:   cross cp_dir, cp_bp;
    endgroup

    // Byte write-mask coverage across every writable register group.
    covergroup cg_csr_wmask with function sample(csr_wr_grp_e grp, bit [3:0] wmask);
        option.per_instance = 1;

        cp_grp:   coverpoint grp;
        cp_wmask: coverpoint wmask {
            bins m[] = {[4'h0:4'hf]};
        }
        cx_grp_wmask: cross cp_grp, cp_wmask;
    endgroup

    // Illegal CSR access reasons, unaligned address LSBs, and partial DISPATCH masks.
    covergroup cg_csr_illegal with function sample(
        csr_err_cause_e cause,
        bit [1:0]       addr_lsb,
        bit [3:0]       wmask
    );
        option.per_instance = 1;

        cp_cause: coverpoint cause;

        cp_unaligned_lsb: coverpoint addr_lsb iff (cause == CSR_ERR_UNALIGNED) {
            bins lsb1 = {2'b01};
            bins lsb2 = {2'b10};
            bins lsb3 = {2'b11};
        }

        cp_bad_dispatch_wmask: coverpoint wmask iff (cause == CSR_ERR_DISPATCH_WMASK) {
            bins partial[] = {[4'h0:4'he]};
        }
    endgroup

    // HOST_REQUEST corner values and per-bit 0/1 toggle coverage (F_RST_03).
    covergroup cg_host_req_val with function sample(bit [31:0] val);
        option.per_instance = 1;

        cp_val: coverpoint val {
            bins zero     = {32'h0000_0000};
            bins all_ones = {32'hffff_ffff};
            bins non_zero = {[32'h0000_0001:32'hffff_fffe]};
        }
    endgroup

    covergroup cg_host_req_bits with function sample(int unsigned bit_idx, bit bit_val);
        option.per_instance = 1;

        cp_idx: coverpoint bit_idx {
            bins b[] = {[0:31]};
        }
        cp_val: coverpoint bit_val {
            bins zero = {1'b0};
            bins one  = {1'b1};
        }
        cx_bit_val: cross cp_idx, cp_val;
    endgroup

    // Legal DISPATCH opcode, busy-stall flow control and response backpressure (F_CSR_04).
    covergroup cg_csr_dispatch with function sample(
        bit [2:0]    opcode,
        int unsigned cmd_latency,
        int unsigned rsp_delay
    );
        option.per_instance = 1;

        cp_opcode: coverpoint opcode {
            bins dma        = {CSR_OP_DMA};
            bins feed       = {CSR_OP_FEED};
            bins store      = {CSR_OP_STORE};
            bins sfu        = {CSR_OP_SFU};
            bins copy       = {CSR_OP_COPY};
            bins prof_start = {CSR_OP_PROFILE_START};
            bins prof_stop  = {CSR_OP_PROFILE_STOP};
        }

        // Legal DISPATCH always registers pending_op first, so minimum latency is 2 cycles.
        cp_stall: coverpoint cmd_latency {
            bins immediate = {2};
            bins stalled   = {[3:$]};
        }

        cp_bp: coverpoint rsp_delay {
            bins no_bp   = {0};
            bins with_bp = {[1:$]};
        }

        cx_stall_bp: cross cp_stall, cp_bp;
    endgroup

    // On-chip EVENTS bits [15:8] observed set via CSR read (F_CSR_03).
    covergroup cg_csr_evt_seen with function sample(int unsigned bit_idx);
        option.per_instance = 1;

        cp_evt: coverpoint bit_idx {
            bins tile_valid   = {CSR_EVT_TILE_VALID_BIT};
            bins done         = {CSR_EVT_DONE_BIT};
            bins format_err   = {CSR_EVT_FORMAT_ERR_BIT};
            bins cmd_reject   = {CSR_EVT_CMD_REJECT_BIT};
            bins store_done   = {CSR_EVT_STORE_DONE_BIT};
            bins store_reject = {CSR_EVT_STORE_REJECT_BIT};
            bins copy_done    = {CSR_EVT_COPY_DONE_BIT};
            bins copy_error   = {CSR_EVT_COPY_ERROR_BIT};
        }
    endgroup

    // Black-box W1C operations on set on-chip event bits (F_CSR_03).
    covergroup cg_csr_evt_w1c with function sample(int unsigned bit_idx, csr_w1c_act_e act);
        option.per_instance = 1;

        cp_act: coverpoint act;

        cp_cleared_bit: coverpoint bit_idx iff (act == CSR_W1C_CLEAR_FULL || act == CSR_W1C_CLEAR_PARTIAL) {
            bins tile_valid   = {CSR_EVT_TILE_VALID_BIT};
            bins done         = {CSR_EVT_DONE_BIT};
            bins format_err   = {CSR_EVT_FORMAT_ERR_BIT};
            bins cmd_reject   = {CSR_EVT_CMD_REJECT_BIT};
            bins store_done   = {CSR_EVT_STORE_DONE_BIT};
            bins store_reject = {CSR_EVT_STORE_REJECT_BIT};
            bins copy_done    = {CSR_EVT_COPY_DONE_BIT};
            bins copy_error   = {CSR_EVT_COPY_ERROR_BIT};
        }
    endgroup

    function new(string name, uvm_component parent);
        super.new(name, parent);
        csr_export       = new("csr_export", this);
        last_evt_read    = 32'h0;
        cg_csr_reg       = new();
        cg_csr_wmask     = new();
        cg_csr_illegal   = new();
        cg_host_req_val  = new();
        cg_host_req_bits = new();
        cg_csr_dispatch  = new();
        cg_csr_evt_seen  = new();
        cg_csr_evt_w1c   = new();
    endfunction

    local function csr_err_cause_e classify_csr_cause(csr_item item);
        bit [7:0]  off;
        csr_kind_e kind;

        if (item.addr[31:10] != CSR_BASE[31:10])
            return CSR_ERR_OUT_OF_RANGE;
        if (item.addr[1:0] != 2'b00)
            return CSR_ERR_UNALIGNED;

        off  = item.addr[9:2];
        kind = csr_kind(off);

        if (kind == CSR_UNMAPPED)
            return CSR_ERR_UNMAPPED_OFF;
        if (item.read && kind == CSR_WO)
            return CSR_ERR_WO_READ;
        if (!item.read && (kind == CSR_RO_CONST || kind == CSR_RO_DYN || kind == CSR_RO_HOST))
            return CSR_ERR_RO_WRITE;
        if (!item.read && kind == CSR_WO) begin
            if (item.wmask != 4'hf)
                return CSR_ERR_DISPATCH_WMASK;
            if (item.wdata[31:3] != 0 || item.wdata[2:0] == 0)
                return CSR_ERR_DISPATCH_OPCODE;
            if (item.wdata[2:0] == CSR_OP_FEED && item.rsp_err === 1'b1)
                return CSR_ERR_DISPATCH_FEED;
        end
        return CSR_ERR_NONE;
    endfunction

    function void write_csr(csr_item item);
        bit             in_window;
        bit             aligned;
        bit [7:0]       off;
        csr_kind_e      kind;
        csr_err_cause_e cause;
        bit             err_2s;

        in_window = (item.addr[31:10] == CSR_BASE[31:10]);
        aligned   = (item.addr[1:0] == 2'b00);
        off       = item.addr[9:2];
        kind      = csr_kind(off);
        cause     = classify_csr_cause(item);
        err_2s    = (item.rsp_err === 1'b1);

        cg_csr_illegal.sample(cause, item.addr[1:0], item.wmask);

        if (in_window && aligned) begin
            cg_csr_reg.sample(off, kind, item.read, err_2s, item.rsp_delay);

            if (!item.read && !err_2s) begin
                if (off == CSR_OFF_CPU_MAILBOX)
                    cg_csr_wmask.sample(CSR_WR_GRP_MAILBOX, item.wmask);
                else if (off >= CSR_OFF_ARGS_FIRST && off <= CSR_OFF_ARGS_LAST)
                    cg_csr_wmask.sample(CSR_WR_GRP_ARGS, item.wmask);
                else if (off >= CSR_OFF_SFU_FIRST && off <= CSR_OFF_SFU_LAST)
                    cg_csr_wmask.sample(CSR_WR_GRP_SFU_WORDS, item.wmask);
                else if (off >= CSR_OFF_CFG_FIRST && off <= CSR_OFF_CFG_LAST)
                    cg_csr_wmask.sample(CSR_WR_GRP_SFU_CFG, item.wmask);
                else if (off == CSR_OFF_EVENTS) begin
                    bit [31:0] bmask;
                    cg_csr_wmask.sample(CSR_WR_GRP_EVENTS, item.wmask);
                    for (int b = 0; b < 4; b++) bmask[b*8 +: 8] = {8{item.wmask[b]}};
                    for (int unsigned idx = 8; idx <= 15; idx++) begin
                        if (last_evt_read[idx]) begin
                            if (bmask[idx] && item.wdata[idx]) begin
                                cg_csr_evt_w1c.sample(idx,
                                    (item.wmask == 4'hf) ? CSR_W1C_CLEAR_FULL : CSR_W1C_CLEAR_PARTIAL);
                            end else if (bmask[idx] && !item.wdata[idx]) begin
                                cg_csr_evt_w1c.sample(idx, CSR_W1C_KEEP_ZERO);
                            end else if (!bmask[idx] && item.wdata[idx]) begin
                                cg_csr_evt_w1c.sample(idx, CSR_W1C_KEEP_MASK);
                            end
                        end
                    end
                    last_evt_read = last_evt_read & ~(item.wdata & bmask);
                end else if (off == CSR_OFF_DISPATCH) begin
                    cg_csr_dispatch.sample(item.wdata[2:0], item.cmd_latency, item.rsp_delay);
                end
            end

            if (item.read && !err_2s && !$isunknown(item.rdata)) begin
                if (off == CSR_OFF_HOST_REQUEST) begin
                    bit [31:0] hr_val;
                    hr_val = item.rdata;
                    cg_host_req_val.sample(hr_val);
                    for (int unsigned b = 0; b < 32; b++)
                        cg_host_req_bits.sample(b, hr_val[b]);
                end else if (off == CSR_OFF_EVENTS) begin
                    last_evt_read = item.rdata;
                    for (int unsigned idx = 8; idx <= 15; idx++) begin
                        if (last_evt_read[idx])
                            cg_csr_evt_seen.sample(idx);
                    end
                end
            end
        end
    endfunction

    function void report_phase(uvm_phase phase);
        `uvm_info("COV", $sformatf(
            "CSR functional coverage: reg=%.1f%% wmask=%.1f%% illegal=%.1f%% host_req_val=%.1f%% host_req_bits=%.1f%% dispatch=%.1f%% evt_seen=%.1f%% evt_w1c=%.1f%%",
            cg_csr_reg.get_inst_coverage(),
            cg_csr_wmask.get_inst_coverage(),
            cg_csr_illegal.get_inst_coverage(),
            cg_host_req_val.get_inst_coverage(),
            cg_host_req_bits.get_inst_coverage(),
            cg_csr_dispatch.get_inst_coverage(),
            cg_csr_evt_seen.get_inst_coverage(),
            cg_csr_evt_w1c.get_inst_coverage()), UVM_LOW)
    endfunction
endclass
