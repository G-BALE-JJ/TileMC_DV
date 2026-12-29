    class csr_monitor extends uvm_monitor;
        `uvm_component_utils(csr_monitor)
        virtual csr_if vif;
        uvm_analysis_port #(csr_item) ap;

        function new(string name, uvm_component parent);
            super.new(name, parent);
            ap = new("ap", this);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);
            if (!uvm_config_db#(virtual csr_if)::get(this, "", "vif", vif))
                `uvm_fatal("CSR/VIF", "CSR virtual interface was not configured")
        endfunction

        task run_phase(uvm_phase phase);
            csr_item item;
            bit      reset_aborted;
            bit      seen_rsp_valid;
            forever begin
                @(vif.mon_cb);
                if (vif.mon_cb.rst_n !== 1'b1)
                    continue;

                if (vif.mon_cb.cmd_valid === 1'b1 && vif.mon_cb.cmd_ready === 1'b1) begin
                    item = csr_item::type_id::create("item");
                    item.read         = vif.mon_cb.cmd_read;
                    item.addr         = vif.mon_cb.cmd_addr;
                    item.wdata        = vif.mon_cb.cmd_wdata;
                    item.wmask        = vif.mon_cb.cmd_wmask;
                    // csr_ctrl latches host_request on the cmd handshake cycle.
                    item.host_request = vif.mon_cb.host_request;

                    item.cmd_latency = 0;
                    item.rsp_delay   = 0;
                    seen_rsp_valid   = 1'b0;
                    reset_aborted    = 1'b0;
                    forever begin
                        @(vif.mon_cb);
                        if (vif.mon_cb.rst_n !== 1'b1) begin
                            reset_aborted = 1'b1;
                            break;
                        end
                        if (!seen_rsp_valid) begin
                            item.cmd_latency++;
                            if (vif.mon_cb.rsp_valid === 1'b1)
                                seen_rsp_valid = 1'b1;
                        end
                        if (vif.mon_cb.rsp_valid === 1'b1 && vif.mon_cb.rsp_ready === 1'b1) begin
                            item.rsp_err     = vif.mon_cb.rsp_err;
                            item.rdata       = vif.mon_cb.rsp_rdata;
                            // cpu_mailbox updates on cmd handshake NBA, so it reflects the new value here.
                            item.cpu_mailbox = vif.mon_cb.cpu_mailbox;
                            break;
                        end else if (vif.mon_cb.rsp_valid === 1'b1 && vif.mon_cb.rsp_ready === 1'b0) begin
                            item.rsp_delay++;
                        end
                    end

                    if (!reset_aborted)
                        ap.write(item);
                end
            end
        endtask
    endclass
