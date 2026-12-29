// Top-level reference model. Currently it models the CSR block only; the
// data-path predictions (DMA, FEED, SFU, ...) will be added here as functions.
class tilemc_rm extends uvm_object;
    `uvm_object_utils(tilemc_rm)

    // Mirror of the plain read/write registers.
    bit [31:0] mailbox;
    bit [31:0] args      [4];
    bit [31:0] sfu_words [7];
    bit [31:0] sfu_cfg   [19];   // SFU_CFG[0..17] + SFU_ACC_CFG
    // Set once a legal DISPATCH has been accepted since reset. Until then the
    // engines are idle, so status/event/profile registers have known values.
    bit        dispatched;

    function new(string name = "tilemc_rm");
        super.new(name);
        reset();
    endfunction

    function void reset();
        mailbox    = '0;
        dispatched = 1'b0;
        foreach (args[i])      args[i]      = '0;
        foreach (sfu_words[i]) sfu_words[i] = '0;
        foreach (sfu_cfg[i])   sfu_cfg[i]   = '0;
    endfunction

    static function bit [31:0] merge(bit [31:0] old, bit [31:0] data, bit [3:0] mask);
        bit [31:0] m;
        for (int b = 0; b < 4; b++) m[b*8 +: 8] = {8{mask[b]}};
        return (old & ~m) | (data & m);
    endfunction

    // Mirrors csr_ctrl.valid_feed for the current ARGS contents.
    function automatic bit valid_feed();
        bit [31:0] rows;
        bit [3:0]  mode;
        bit [16:0] b_stride;
        bit [CSR_ROW_BITS-1:0] steps;
        bit [63:0] b_span, b_last;
        rows     = CSR_SRAM_ROWS;
        mode     = args[0][7:4];
        b_stride = {1'b0, args[0][31:16]} + 17'd1;
        steps    = args[3][CSR_ROW_BITS-1:0] - 1'b1;
        b_span   = 64'(steps) * 64'(b_stride);
        b_last   = {32'b0, args[2]} + b_span;
        return (mode != 4'd6 || (args[3] <= 256 && args[0][10:8] == 3'b110))
            && args[0][1:0] != args[0][3:2]
            && args[3] != 0 && args[3] <= rows
            && args[1] <= rows - args[3]
            && b_stride <= rows
            && b_last < rows;
    endfunction

    // Predicts one completed CSR access and updates the mirror.
    //   exp_err  : expected rsp_err
    //   exp_data : expected rsp_rdata (reads only)
    //   exp_mask : bits of rsp_rdata that are checked (0 = not checked)
    function void predict_csr(csr_item item,
                              output bit        exp_err,
                              output bit [31:0] exp_data,
                              output bit [31:0] exp_mask);
        bit [7:0] offset;
        bit       mapped;
        offset   = item.addr[9:2];
        mapped   = (item.addr[31:10] == CSR_BASE[31:10]) && (item.addr[1:0] == 2'b00);
        exp_err  = 1'b0;
        exp_data = '0;
        exp_mask = '0;

        if (!mapped) begin
            exp_err = 1'b1;
            return;
        end

        if (item.read) predict_read(item, offset, exp_err, exp_data, exp_mask);
        else           predict_write(item, offset, exp_err);
    endfunction

    local function void predict_read(csr_item item, bit [7:0] offset,
                                     ref bit exp_err, ref bit [31:0] exp_data,
                                     ref bit [31:0] exp_mask);
        if (offset == CSR_OFF_VERSION_ID) begin
            exp_data = CSR_VERSION_ID_VAL;  exp_mask = '1;
        end else if (offset == CSR_OFF_STATUS) begin
            if (!dispatched) begin exp_data = CSR_STATUS_RESET; exp_mask = '1; end
            else exp_mask = CSR_STATUS_RSVD;
        end else if (offset == CSR_OFF_EVENTS) begin
            if (!dispatched) exp_mask = '1;
            else             exp_mask = CSR_EVENTS_RSVD;
        end else if (offset == CSR_OFF_CPU_MAILBOX) begin
            exp_data = mailbox;  exp_mask = '1;
        end else if (offset == CSR_OFF_HOST_REQUEST) begin
            exp_data = item.host_request;  exp_mask = '1;
        end else if (offset == CSR_OFF_SRAM_ROWS) begin
            exp_data = CSR_SRAM_ROWS;  exp_mask = '1;
        end else if (offset >= CSR_OFF_PROF_FIRST && offset <= CSR_OFF_PROF_LAST) begin
            // Odd words hold bits [47:32] of a 48-bit counter.
            if (offset[0]) exp_mask = CSR_PROF_HI_RSVD;
        end else if (offset >= CSR_OFF_HBM_FIRST && offset <= CSR_OFF_TICK_LAST) begin
            if (!dispatched) exp_mask = '1;   // counters only run inside a profile window
        end else if (offset == CSR_OFF_HBM_OVERFLOW) begin
            exp_mask = dispatched ? CSR_OVERFLOW_RSVD : '1;
        end else if (offset == CSR_OFF_HBM_MAGIC) begin
            exp_data = CSR_HBM_MAGIC_VAL;  exp_mask = '1;
        end else if (offset >= CSR_OFF_ARGS_FIRST && offset <= CSR_OFF_ARGS_LAST) begin
            exp_data = args[offset - CSR_OFF_ARGS_FIRST];  exp_mask = '1;
        end else if (offset >= CSR_OFF_SFU_FIRST && offset <= CSR_OFF_SFU_LAST) begin
            exp_data = sfu_words[offset - CSR_OFF_SFU_FIRST];  exp_mask = '1;
        end else if (offset >= CSR_OFF_CFG_FIRST && offset <= CSR_OFF_CFG_LAST) begin
            exp_data = sfu_cfg[offset - CSR_OFF_CFG_FIRST];  exp_mask = '1;
        end else begin
            exp_err = 1'b1;   // DISPATCH (write-only) and undefined offsets
        end
    endfunction

    local function void predict_write(csr_item item, bit [7:0] offset, ref bit exp_err);
        bit legal;
        if (offset == CSR_OFF_EVENTS) begin
            // W1C: nothing can set an event before the first dispatch.
        end else if (offset == CSR_OFF_CPU_MAILBOX) begin
            mailbox = merge(mailbox, item.wdata, item.wmask);
        end else if (offset >= CSR_OFF_ARGS_FIRST && offset <= CSR_OFF_ARGS_LAST) begin
            args[offset - CSR_OFF_ARGS_FIRST] =
                merge(args[offset - CSR_OFF_ARGS_FIRST], item.wdata, item.wmask);
        end else if (offset >= CSR_OFF_SFU_FIRST && offset <= CSR_OFF_SFU_LAST) begin
            sfu_words[offset - CSR_OFF_SFU_FIRST] =
                merge(sfu_words[offset - CSR_OFF_SFU_FIRST], item.wdata, item.wmask);
        end else if (offset >= CSR_OFF_CFG_FIRST && offset <= CSR_OFF_CFG_LAST) begin
            sfu_cfg[offset - CSR_OFF_CFG_FIRST] =
                merge(sfu_cfg[offset - CSR_OFF_CFG_FIRST], item.wdata, item.wmask);
        end else if (offset == CSR_OFF_DISPATCH) begin
            legal = item.wmask == 4'hf
                 && item.wdata[31:3] == 0
                 && item.wdata[2:0] != 0
                 && (item.wdata[2:0] != CSR_OP_FEED || valid_feed());
            if (legal) dispatched = 1'b1;
            else       exp_err    = 1'b1;
        end else begin
            exp_err = 1'b1;   // read-only or undefined offset
        end
    endfunction
endclass
