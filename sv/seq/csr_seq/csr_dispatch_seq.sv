// Stimulus sequence for TC_DISPATCH_ERROR (F_CSR_04, F_CSR_05).
// Pure black-box: drives CSR registers/DISPATCH and checks response error,
// external bus command latency (stalling while engines are busy), and idle
// STATUS/EVENTS after illegal dispatches.
class csr_dispatch_seq extends csr_base_seq;
    `uvm_object_utils(csr_dispatch_seq)

    // Mode selected by the test:
    //   0 = illegal DISPATCH (confirm rsp_err=1, latency=1, no engine starts)
    //   1 = busy-state DISPATCH flow control (confirm latency > 1 & rsp_err=0)
    //   2 = busy-state DISPATCH intended to run with driver rsp_ready backpressure
    int mode = 0;

    function new(string name = "csr_dispatch_seq");
        super.new(name);
    endfunction

    task automatic wr_args(bit [31:0] a0, bit [31:0] a1, bit [31:0] a2, bit [31:0] a3);
        bit err;
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd0), a0, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd1), a1, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd2), a2, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd3), a3, 4'hf, err);
    endtask

    task automatic wr_sfu_silu(bit [15:0] src, bit [15:0] dst, bit [15:0] heads, bit [15:0] width);
        bit err;
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd0), 32'h0, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd1), {dst, src}, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd2), {heads, width}, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd3), {25'd0, CSR_SFU_OP_SILU}, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd4), 32'h0, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd5), 32'h0, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd6), 32'h0, 4'hf, err);
    endtask

    task automatic wait_idle(string tag, int max_polls = 2000);
        bit [31:0] st;
        bit        err;
        for (int i = 0; i < max_polls; i++) begin
            read_csr(csr_addr(CSR_OFF_STATUS), st, err);
            if (!err && st == CSR_STATUS_RESET)
                return;
        end
        `uvm_error("DISP_SEQ", $sformatf("%s: timeout waiting for STATUS idle, last=0x%08h", tag, st))
    endtask

    task automatic clear_all_events();
        bit err;
        clear_events(32'hffff_ffff, err);
    endtask

    task automatic check_illegal_dispatch(string tag, bit [31:0] wdata, bit [3:0] wmask);
        bit [31:0] st, ev;
        bit        err;

        write_csr(csr_addr(CSR_OFF_DISPATCH), wdata, wmask, err);

        if (err !== 1'b1 || last_latency != 1)
            `uvm_error("DISP_SEQ", $sformatf("%s: expected rsp_err=1 latency=1, got err=%b lat=%0d",
                       tag, err, last_latency))

        read_csr(csr_addr(CSR_OFF_STATUS), st, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (st != CSR_STATUS_RESET || ev != 32'h0)
            `uvm_error("DISP_SEQ", $sformatf("%s: illegal DISPATCH disturbed engine: STATUS=0x%08h EVENTS=0x%08h",
                       tag, st, ev))
    endtask

    task automatic run_illegal_dispatches();
        // 先配合法 OP_COPY 参数（Bank0->Bank2, 64B），确保非法发射若未拦截会真实启动拷贝
        wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd64);

        // 1) 非法 opcode（合法范围 1..7，且高 29 位必须为 0）
        check_illegal_dispatch("opcode_0",    32'h0000_0000, 4'hf); // opcode=0，低于最小合法值 1
        check_illegal_dispatch("opcode_8",    32'h0000_0008, 4'hf); // opcode=8，超过最大合法值 7
        check_illegal_dispatch("upper_bit",   32'h0001_0005, 4'hf); // 低 3 位为合法 OP_COPY(5)，但高位 bit16 非 0
        check_illegal_dispatch("all_ones_op", 32'hffff_ffff, 4'hf); // 低 3 位为 7，但高 29 位全 1

        // 2) 非全字写掩码（opcode 合法，但 wmask != 4'hf 必须拒绝）
        for (int m = 0; m < 15; m++)
            check_illegal_dispatch($sformatf("partial_mask_%0h", m), {29'd0, CSR_OP_COPY}, m[3:0]); // 遍历 4'h0..4'he 局部写 OP_COPY

        // 3) OP_FEED 参数违例（valid_feed=0 必须直接拒绝）
        // 3a: steps == 0（步数为 0）
        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd0);
        check_illegal_dispatch("feed_steps_0", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3b: a_bank == b_bank（A/B 不能同 Bank）
        wr_args(32'h0000_0600, 32'd0, 32'd0, 32'd1);
        check_illegal_dispatch("feed_same_bank", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3c: steps > SRAM_ROWS（总步数超出 4096 行）
        wr_args(32'h0000_0604, 32'd0, 32'd0, CSR_SRAM_ROWS + 32'd1);
        check_illegal_dispatch("feed_steps_overflow", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3d: a_row + steps > SRAM_ROWS（Bank A 末行越界）
        wr_args(32'h0000_0604, CSR_SRAM_ROWS - 32'd1, 32'd0, 32'd2);
        check_illegal_dispatch("feed_arow_overflow", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3e: b_stride > SRAM_ROWS（b_stride = 4096 + 1 = 4097 越界）
        wr_args({16'd4096, 16'h0604}, 32'd0, 32'd0, 32'd1);
        check_illegal_dispatch("feed_bstride_overflow", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3f: b_last >= SRAM_ROWS（Bank B 末行 4090 + 2*4 = 4098 越界）
        wr_args({16'd3, 16'h0604}, 32'd0, CSR_SRAM_ROWS - 32'd6, 32'd3);
        check_illegal_dispatch("feed_blast_overflow", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3g: mode 6 步数超限（补偿 FP16 最多 256 行）
        wr_args(32'h0000_0664, 32'd0, 32'd0, 32'd257);
        check_illegal_dispatch("feed_mode6_steps", {29'd0, CSR_OP_FEED}, 4'hf);

        // 3h: mode 6 标志非法（要求 {last,first,acc}=3'b110，此处 acc=1）
        wr_args(32'h0000_0764, 32'd0, 32'd0, 32'd16);
        check_illegal_dispatch("feed_mode6_flags", {29'd0, CSR_OP_FEED}, 4'hf);

        wr_args(32'h0, 32'h0, 32'h0, 32'h0);
    endtask

    task automatic expect_dispatch(string tag, bit [2:0] opcode, bit expect_stall);
        bit err;
        dispatch_csr(opcode, err);
        if (err)
            `uvm_error("DISP_SEQ", $sformatf("%s: unexpected rsp_err=1 on opcode=%0d", tag, opcode))
        if (expect_stall && last_latency <= 2)
            `uvm_error("DISP_SEQ", $sformatf("%s: expected busy stall (latency > 2), got latency=%0d", tag, last_latency))
        else if (!expect_stall && last_latency != 2)
            `uvm_error("DISP_SEQ", $sformatf("%s: expected un-stalled DISPATCH (latency == 2), got latency=%0d", tag, last_latency))
        else
            `uvm_info("DISP_SEQ", $sformatf("%s: opcode=%0d completed with latency=%0d cycles", tag, opcode, last_latency), UVM_LOW)
    endtask

    task automatic run_busy_flow_control();
        // 1) OP_FEED busy -> second OP_FEED must stall until feed_valid deasserts.
        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd16);
        expect_dispatch("feed1_launch", CSR_OP_FEED, 1'b0);
        expect_dispatch("feed2_stalled_by_feed1", CSR_OP_FEED, 1'b1);
        wait_idle("after_feed_pair");

        // 2) OP_FEED busy -> OP_STORE must stall until !feed_valid, then run (~192 cyc).
        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd16);
        expect_dispatch("feed_for_store", CSR_OP_FEED, 1'b0);
        // Safe to update ARGS while feed is stepping (csr_ctrl latched feed operands at start_feed).
        wr_args(32'h0000_0002, 32'd0, 32'd0, 32'd0); // dst_bank=2, dst_row=0
        expect_dispatch("store_stalled_by_feed", CSR_OP_STORE, 1'b1);

        // 3) OP_STORE now busy (~192 cyc) -> OP_SFU must stall until store_ready -> sfu_issue_ready.
        // Configure 32-row SiLU (0x34): Bank A row 0 -> Bank C row 0, heads=4, width=256.
        wr_sfu_silu(16'h0000, 16'h2000, 16'd4, 16'd256);
        expect_dispatch("sfu1_stalled_by_store", CSR_OP_SFU, 1'b1);

        // 4) OP_SFU (32-row SiLU) now busy -> second OP_SFU must stall until first finishes.
        expect_dispatch("sfu2_stalled_by_sfu1", CSR_OP_SFU, 1'b1);
        wait_idle("after_sfu_pair");

        // 5) OP_COPY (32 rows = 2048 B) busy -> second OP_COPY must stall until copy_ready.
        wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd2048); // src_bank=0, dst_bank=2
        expect_dispatch("copy1_launch", CSR_OP_COPY, 1'b0);
        expect_dispatch("copy2_stalled_by_copy1", CSR_OP_COPY, 1'b1);
        wait_idle("after_copy_pair");

        clear_all_events();
    endtask

    task automatic run_stalled_with_backpressure();
        // Run busy-stalled DISPATCH pairs while driver applies rsp_ready backpressure.
        wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd2048);
        expect_dispatch("bp_copy1_launch", CSR_OP_COPY, 1'b0);
        expect_dispatch("bp_copy2_stalled", CSR_OP_COPY, 1'b1);
        wait_idle("after_bp_copy");

        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd16);
        expect_dispatch("bp_feed1_launch", CSR_OP_FEED, 1'b0);
        expect_dispatch("bp_feed2_stalled", CSR_OP_FEED, 1'b1);
        wait_idle("after_bp_feed");

        clear_all_events();
    endtask

    task body();
        case (mode)
            0: run_illegal_dispatches();
            1: run_busy_flow_control();
            2: run_stalled_with_backpressure();
            default: `uvm_error("DISP_SEQ", $sformatf("Unknown mode %0d", mode))
        endcase
    endtask
endclass
