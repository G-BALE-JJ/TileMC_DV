// Stimulus sequence for TC_CSR_EVENTS (Scheme A: all 8 on-chip events, F_CSR_03).
// Pure black-box via external CSR interface:
//   1. Triggers every on-chip event bit in EVENTS[15:8] and verifies W1C rules
//      (write-0 keep, byte-mask disable keep, unrelated-bit clear keep, write-1 clear).
//   2. Verifies tile_valid (bit 8) edge deduplication across clear, first=0 feed,
//      and a fresh first=1 feed.
//   3. Calibrates OP_COPY completion latency via STATUS.copy_ready, then sweeps
//      W1C clear across the exact copy_done pulse cycle to prove same-cycle new
//      events are preserved while pre-existing events are cleared.
class csr_events_seq extends csr_base_seq;
    `uvm_object_utils(csr_events_seq)

    virtual csr_if vif;

    function new(string name = "csr_events_seq");
        super.new(name);
    endfunction

    task automatic wr_args(bit [31:0] a0, bit [31:0] a1, bit [31:0] a2, bit [31:0] a3);
        bit err;
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd0), a0, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd1), a1, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd2), a2, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_ARGS_FIRST + 8'd3), a3, 4'hf, err);
    endtask

    task automatic wr_sfu_cmd(bit [6:0] gc_op, bit [15:0] src, bit [15:0] dst,
                              bit [15:0] heads, bit [15:0] width);
        bit err;
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd0), 32'h0, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd1), {dst, src}, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd2), {heads, width}, 4'hf, err);
        write_csr(csr_addr(CSR_OFF_SFU_FIRST + 8'd3), {25'd0, gc_op}, 4'hf, err);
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
        `uvm_error("EVT_SEQ", $sformatf("%s: timeout waiting for STATUS idle, last=0x%08h", tag, st))
    endtask

    task automatic wait_events_exact(string tag, bit [31:0] expected, int max_polls = 2000);
        bit [31:0] ev;
        bit        err;
        for (int i = 0; i < max_polls; i++) begin
            read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
            if (!err && ev == expected)
                return;
            if (!err && ((ev & ~expected) != 32'h0)) begin
                `uvm_error("EVT_SEQ", $sformatf("%s: unexpected event bits set: exp=0x%08h act=0x%08h",
                           tag, expected, ev))
                return;
            end
        end
        `uvm_error("EVT_SEQ", $sformatf("%s: timeout waiting for EVENTS=0x%08h, last=0x%08h",
                   tag, expected, ev))
    endtask

    // Full W1C behavioral verification for an active event mask (subset of EVENTS[15:8]).
    task automatic verify_w1c_mask(string tag, bit [31:0] expect_mask, bit use_partial_clear);
        bit [31:0] ev;
        bit        err;

        wait_events_exact(tag, expect_mask);

        // 1) Write 0 must keep all set bits.
        write_csr(csr_addr(CSR_OFF_EVENTS), 32'h0000_0000, 4'hf, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != expect_mask)
            `uvm_error("EVT_SEQ", $sformatf("%s: write-0 altered EVENTS: exp=0x%08h act=0x%08h",
                       tag, expect_mask, ev))

        // 2) Write all-1s with byte 1 masked off (wmask = 4'hd) must keep EVENTS[15:8].
        write_csr(csr_addr(CSR_OFF_EVENTS), 32'hffff_ffff, 4'hd, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != expect_mask)
            `uvm_error("EVT_SEQ", $sformatf("%s: masked byte-1 write altered EVENTS: exp=0x%08h act=0x%08h",
                       tag, expect_mask, ev))

        // 3) Write 1 to all OTHER bits must keep expect_mask intact.
        write_csr(csr_addr(CSR_OFF_EVENTS), ~expect_mask, 4'hf, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != expect_mask)
            `uvm_error("EVT_SEQ", $sformatf("%s: clearing other bits altered EVENTS: exp=0x%08h act=0x%08h",
                       tag, expect_mask, ev))

        // 4) Write 1 to expect_mask with full or byte-1-only wmask clears to 0.
        write_csr(csr_addr(CSR_OFF_EVENTS), expect_mask, use_partial_clear ? 4'h2 : 4'hf, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != 32'h0)
            `uvm_error("EVT_SEQ", $sformatf("%s: W1C clear failed: exp=0x0 act=0x%08h", tag, ev))
    endtask

    task automatic run_all_onchip_events();
        bit [31:0] ev;
        bit        err;

        // bit 15: copy_error (bytes == 0 and same-bank overlap)
        wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd0);
        dispatch_csr(CSR_OP_COPY, err);
        verify_w1c_mask("copy_error_zero", CSR_EVT_COPY_ERROR_MASK, 1'b1);

        wr_args(32'h0000_0000, 32'd0, 32'd0, 32'd64); // src_bank=0, dst_bank=0 overlap
        dispatch_csr(CSR_OP_COPY, err);
        verify_w1c_mask("copy_error_overlap", CSR_EVT_COPY_ERROR_MASK, 1'b0);

        // bit 14: copy_done (Bank 0 -> Bank 2, 64 B)
        wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd64);
        dispatch_csr(CSR_OP_COPY, err);
        verify_w1c_mask("copy_done", CSR_EVT_COPY_DONE_MASK, 1'b1);
        wait_idle("after_copy_done");

        // bit 13: store_reject (OP_STORE dst_row=4095 > 4032)
        wr_args(32'h0000_0002, CSR_SRAM_ROWS - 32'd1, 32'd0, 32'd0);
        dispatch_csr(CSR_OP_STORE, err);
        verify_w1c_mask("store_reject", CSR_EVT_STORE_REJECT_MASK, 1'b0);

        // bit 12: store_done (OP_STORE dst_bank=2, dst_row=0)
        wr_args(32'h0000_0002, 32'd0, 32'd0, 32'd0);
        dispatch_csr(CSR_OP_STORE, err);
        verify_w1c_mask("store_done", CSR_EVT_STORE_DONE_MASK, 1'b1);
        wait_idle("after_store_done");

        // bit 11: cmd_reject (DMA bytes == 0 and HBM reserved hole 0x8000_0000; never issues AXI)
        wr_args(32'h0000_0010, 32'h0000_0000, 32'h0000_0000, 32'd0); // lane 0 load, bytes=0
        dispatch_csr(CSR_OP_DMA, err);
        verify_w1c_mask("cmd_reject_zero", CSR_EVT_CMD_REJECT_MASK, 1'b1);

        wr_args(32'h0000_0010, 32'h8000_0000, 32'h0000_0000, 32'd64); // HBM reserved hole
        dispatch_csr(CSR_OP_DMA, err);
        verify_w1c_mask("cmd_reject_hole", CSR_EVT_CMD_REJECT_MASK, 1'b0);

        // bit 10: format_error (deprecated opcode 0x30 sets format_error | store_reject)
        wr_sfu_cmd(CSR_SFU_OP_DEPRECATED, 16'h0000, 16'h2000, 16'd1, 16'd32);
        dispatch_csr(CSR_OP_SFU, err);
        wait_events_exact("format_error_deprecated",
                          CSR_EVT_FORMAT_ERR_MASK | CSR_EVT_STORE_REJECT_MASK);
        // Selectively clear format_error only, verify store_reject stays set.
        write_csr(csr_addr(CSR_OFF_EVENTS), CSR_EVT_FORMAT_ERR_MASK, 4'h2, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != CSR_EVT_STORE_REJECT_MASK)
            `uvm_error("EVT_SEQ", $sformatf("selective clear format_error failed: act=0x%08h", ev))
        write_csr(csr_addr(CSR_OFF_EVENTS), CSR_EVT_STORE_REJECT_MASK, 4'hf, err);

        // Also test illegal SiLU 0x34 shape (width == 0 -> unit_reject => format_error | store_reject).
        wr_sfu_cmd(CSR_SFU_OP_SILU, 16'h0000, 16'h2000, 16'd1, 16'd0);
        dispatch_csr(CSR_OP_SFU, err);
        verify_w1c_mask("format_error_silu_shape",
                        CSR_EVT_FORMAT_ERR_MASK | CSR_EVT_STORE_REJECT_MASK, 1'b0);

        // bit 9: done (legal 1-row SiLU 0x34: Bank A row 0 -> Bank C row 0)
        wr_sfu_cmd(CSR_SFU_OP_SILU, 16'h0000, 16'h2000, 16'd1, 16'd32);
        dispatch_csr(CSR_OP_SFU, err);
        verify_w1c_mask("sfu_done", CSR_EVT_DONE_MASK, 1'b1);
        wait_idle("after_sfu_done");

        // bit 8: tile_valid (OP_FEED first=1, last=1, acc=0, steps=1)
        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd1);
        dispatch_csr(CSR_OP_FEED, err);
        verify_w1c_mask("tile_valid", CSR_EVT_TILE_VALID_MASK, 1'b1);
        wait_idle("after_tile_valid");

        // Multi-event accumulation & selective clear (copy_error + cmd_reject + store_reject).
        wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd0);
        dispatch_csr(CSR_OP_COPY, err);
        wr_args(32'h0000_0010, 32'h0, 32'h0, 32'd0);
        dispatch_csr(CSR_OP_DMA, err);
        wr_args(32'h0000_0002, CSR_SRAM_ROWS - 32'd1, 32'd0, 32'd0);
        dispatch_csr(CSR_OP_STORE, err);
        wait_events_exact("multi_evt",
                          CSR_EVT_COPY_ERROR_MASK | CSR_EVT_CMD_REJECT_MASK | CSR_EVT_STORE_REJECT_MASK);
        write_csr(csr_addr(CSR_OFF_EVENTS), CSR_EVT_STORE_REJECT_MASK, 4'h2, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != (CSR_EVT_COPY_ERROR_MASK | CSR_EVT_CMD_REJECT_MASK))
            `uvm_error("EVT_SEQ", $sformatf("multi_evt partial clear mismatch: act=0x%08h", ev))
        write_csr(csr_addr(CSR_OFF_EVENTS), CSR_EVT_COPY_ERROR_MASK | CSR_EVT_CMD_REJECT_MASK, 4'h2, err);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != 32'h0)
            `uvm_error("EVT_SEQ", $sformatf("multi_evt final clear mismatch: act=0x%08h", ev))

        `uvm_info("EVT_SEQ", "All 8 on-chip EVENTS[15:8] bits and W1C rules passed", UVM_LOW)
    endtask

    task automatic run_tile_valid_dedup();
        bit [31:0] ev;
        bit        err;

        // 1) Launch a tile with first=1, last=1; wait for EVENTS[8], then clear it.
        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd1);
        dispatch_csr(CSR_OP_FEED, err);
        wait_events_exact("tile_dedup_first", CSR_EVT_TILE_VALID_MASK);
        write_csr(csr_addr(CSR_OFF_EVENTS), CSR_EVT_TILE_VALID_MASK, 4'h2, err);

        // 2) Wait 20 cycles while tile_valid remains asserted; EVENTS[8] must stay 0.
        repeat (20) @(vif.drv_cb);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != 32'h0)
            `uvm_error("EVT_SEQ", $sformatf("tile_valid re-triggered after clear: EVENTS=0x%08h", ev))

        // 3) Launch OP_FEED with first=0, last=1, acc=1; tile_seen must remain set, no re-report.
        wr_args(32'h0000_0504, 32'd0, 32'd0, 32'd1);
        dispatch_csr(CSR_OP_FEED, err);
        wait_idle("tile_dedup_no_first");
        repeat (20) @(vif.drv_cb);
        read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);
        if (ev != 32'h0)
            `uvm_error("EVT_SEQ", $sformatf("tile_valid re-triggered on first=0 feed: EVENTS=0x%08h", ev))

        // 4) Launch a fresh tile with first=1, last=1, acc=0; EVENTS[8] must assert again.
        wr_args(32'h0000_0604, 32'd0, 32'd0, 32'd1);
        dispatch_csr(CSR_OP_FEED, err);
        wait_events_exact("tile_dedup_rearm", CSR_EVT_TILE_VALID_MASK);
        write_csr(csr_addr(CSR_OFF_EVENTS), CSR_EVT_TILE_VALID_MASK, 4'hf, err);
        wait_idle("tile_dedup_done");

        `uvm_info("EVT_SEQ", "tile_valid deduplication check passed", UVM_LOW)
    endtask

    task automatic run_same_cycle_w1c_race();
        bit [31:0] st, ev;
        bit        err;
        int        d_last_busy = -1;
        int        d_start, d_end;

        // Step 1: Black-box calibration of an 8-row OP_COPY (512 B, Bank 0 -> Bank 2).
        // Because copy_ready transitions 0 -> 1 on the cycle immediately after copy_done pulses,
        // the largest delay d where STATUS.copy_ready is still 0 places the CSR command handshake
        // on the exact clock cycle of the copy_done pulse.
        for (int d = 0; d < 30; d++) begin
            wait_idle("cal_pre");
            clear_events(32'hffff_ffff, err);
            wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd512);
            dispatch_csr(CSR_OP_COPY, err);
            repeat (d) @(vif.drv_cb);
            read_csr(csr_addr(CSR_OFF_STATUS), st, err);
            if (!st[CSR_STAT_COPY_READY_BIT]) begin
                d_last_busy = d;
            end else begin
                break;
            end
        end

        wait_idle("cal_post");
        clear_events(32'hffff_ffff, err);

        if (d_last_busy < 1) begin
            `uvm_error("EVT_SEQ", $sformatf("Failed to calibrate OP_COPY busy window: d_last_busy=%0d", d_last_busy))
            return;
        end
        `uvm_info("EVT_SEQ", $sformatf("Calibrated 8-row OP_COPY exact copy_done race delay: d_last_busy=%0d",
                  d_last_busy), UVM_LOW)

        // Step 2: Sweep W1C write across [d_last_busy-2 .. d_last_busy+2].
        // Pre-set copy_error (bit 15) before each run, then write W1C to both bit 15 and bit 14.
        //   - bit 15 must always clear to 0 (confirms the W1C write took effect).
        //   - at d <= d_last_busy (including exact same-cycle race d == d_last_busy): bit 14 MUST be 1.
        //   - at d >  d_last_busy (after copy_done already latched): bit 14 MUST be 0.
        d_start = (d_last_busy >= 2) ? (d_last_busy - 2) : 0;
        d_end   = d_last_busy + 2;

        for (int d = d_start; d <= d_end; d++) begin
            wait_idle("race_pre");
            clear_events(32'hffff_ffff, err);

            // Pre-set copy_error (bit 15).
            wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd0);
            dispatch_csr(CSR_OP_COPY, err);
            wait_events_exact("race_preset", CSR_EVT_COPY_ERROR_MASK);
            wait_idle("race_preset_idle");

            // Launch identical 8-row OP_COPY.
            wr_args(32'h0000_0008, 32'd0, 32'd0, 32'd512);
            dispatch_csr(CSR_OP_COPY, err);
            repeat (d) @(vif.drv_cb);

            // W1C clear both pre-existing copy_error (bit 15) and incoming copy_done (bit 14).
            write_csr(csr_addr(CSR_OFF_EVENTS),
                      CSR_EVT_COPY_ERROR_MASK | CSR_EVT_COPY_DONE_MASK, 4'h2, err);

            wait_idle("race_wait_done");
            repeat (2) @(vif.drv_cb);
            read_csr(csr_addr(CSR_OFF_EVENTS), ev, err);

            if ((ev & CSR_EVT_COPY_ERROR_MASK) != 32'h0)
                `uvm_error("EVT_SEQ", $sformatf("W1C race d=%0d: pre-existing copy_error was not cleared (EVENTS=0x%08h)",
                           d, ev))

            if (d <= d_last_busy) begin
                if (ev != CSR_EVT_COPY_DONE_MASK)
                    `uvm_error("EVT_SEQ", $sformatf("W1C race d=%0d (<= %0d): incoming copy_done was lost! EVENTS=0x%08h",
                               d, d_last_busy, ev))
            end else begin
                if (ev != 32'h0)
                    `uvm_error("EVT_SEQ", $sformatf("W1C post-pulse d=%0d (> %0d): latched copy_done was not cleared! EVENTS=0x%08h",
                               d, d_last_busy, ev))
            end

            clear_events(32'hffff_ffff, err);
        end

        `uvm_info("EVT_SEQ", "Same-cycle W1C clear vs new event race check passed", UVM_LOW)
    endtask

    task body();
        run_all_onchip_events();
        run_tile_valid_dedup();
        run_same_cycle_w1c_race();
    endtask
endclass
