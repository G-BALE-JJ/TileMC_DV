    class csr_driver extends uvm_driver #(csr_item);
        `uvm_component_utils(csr_driver)
        virtual csr_if vif;

        // Optional driver-level rsp_ready backpressure range (cycles).
        // Per-item req.rsp_delay takes precedence when non-zero.
        int min_rsp_delay = 0;
        int max_rsp_delay = 0;

        function new(string name, uvm_component parent);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            uvm_bitstream_t cfg_val;
            super.build_phase(phase);
            if (!uvm_config_db#(virtual csr_if)::get(this, "", "vif", vif))
                `uvm_fatal("CSR/VIF", "CSR virtual interface was not configured")
            if (uvm_config_int::get(this, "", "min_rsp_delay", cfg_val))
                min_rsp_delay = int'(cfg_val);
            if (uvm_config_int::get(this, "", "max_rsp_delay", cfg_val))
                max_rsp_delay = int'(cfg_val);
            void'(uvm_config_db#(int)::get(this, "", "min_rsp_delay", min_rsp_delay));
            void'(uvm_config_db#(int)::get(this, "", "max_rsp_delay", max_rsp_delay));
            if (min_rsp_delay < 0) min_rsp_delay = 0;
            if (max_rsp_delay < min_rsp_delay) max_rsp_delay = min_rsp_delay;
        endfunction

        task drive_idle();
            vif.drv_cb.cmd_valid <= 1'b0;
            vif.drv_cb.cmd_read  <= 1'b0;
            vif.drv_cb.cmd_addr  <= '0;
            vif.drv_cb.cmd_wdata <= '0;
            vif.drv_cb.cmd_wmask <= '0;
            vif.drv_cb.rsp_ready <= 1'b1;
        endtask

        task drive_item(csr_item req);
            int unsigned delay;
            bit          aborted;

            if (vif.rst_n !== 1'b1) begin
                drive_idle();
                @(posedge vif.rst_n);
            end

            if (req.rsp_delay > 0)
                delay = req.rsp_delay;
            else if (max_rsp_delay > 0)
                delay = $urandom_range(max_rsp_delay, min_rsp_delay);
            else
                delay = 0;

            aborted = 1'b0;
            fork
                begin : drive_proc
                    @(vif.drv_cb);
                    vif.drv_cb.cmd_valid <= 1'b1;
                    vif.drv_cb.cmd_read  <= req.read;
                    vif.drv_cb.cmd_addr  <= req.addr;
                    vif.drv_cb.cmd_wdata <= req.wdata;
                    vif.drv_cb.cmd_wmask <= req.wmask;
                    vif.drv_cb.rsp_ready <= (delay == 0) ? 1'b1 : 1'b0;

                    do @(vif.drv_cb); while (vif.drv_cb.cmd_ready !== 1'b1);
                    vif.drv_cb.cmd_valid <= 1'b0;

                    req.cmd_latency = 0;
                    do begin
                        @(vif.drv_cb);
                        req.cmd_latency++;
                    end while (vif.drv_cb.rsp_valid !== 1'b1);
                    if (delay > 0) begin
                        repeat (delay - 1) @(vif.drv_cb);
                        vif.drv_cb.rsp_ready <= 1'b1;
                        @(vif.drv_cb);
                    end

                    req.rsp_err = vif.drv_cb.rsp_err;
                    req.rdata   = vif.drv_cb.rsp_rdata;
                end
                begin : rst_proc
                    @(negedge vif.rst_n);
                    aborted = 1'b1;
                end
            join_any
            disable fork;

            if (aborted) begin
                drive_idle();
                req.rsp_err = 1'b0;
                req.rdata   = '0;
            end
        endtask

        task run_phase(uvm_phase phase);
            csr_item req;
            drive_idle();
            forever begin
                seq_item_port.get_next_item(req);
                drive_item(req);
                seq_item_port.item_done();
            end
        endtask
    endclass
