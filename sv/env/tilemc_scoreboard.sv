// Top-level scoreboard. Compares every completed CSR access against the
// reference model. Data-path checks will be added here later.
class tilemc_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(tilemc_scoreboard)

    uvm_analysis_imp #(csr_item, tilemc_scoreboard) csr_export;
    virtual csr_if vif;
    tilemc_rm      rm;
    int unsigned   csr_checks;
    int unsigned   csr_errors;

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        csr_export = new("csr_export", this);
        rm = tilemc_rm::type_id::create("rm");
        if (!uvm_config_db#(virtual csr_if)::get(this, "", "vif", vif))
            `uvm_fatal("SB/VIF", "CSR virtual interface was not configured")
    endfunction

    // Synchronize RM reset with the same posedge clock sampling that csr_ctrl
    // and csr_monitor use, avoiding zero-time races when reset_seq asserts rst_n=0
    // immediately after a transaction completes.
    task run_phase(uvm_phase phase);
        forever begin
            @(vif.mon_cb);
            if (vif.mon_cb.rst_n !== 1'b1)
                rm.reset();
        end
    endtask

    function void write(csr_item item);
        bit        exp_err;
        bit [31:0] exp_data, exp_mask;

        rm.predict_csr(item, exp_err, exp_data, exp_mask);
        csr_checks++;

        if ($isunknown(item.rsp_err)) begin
            csr_errors++;
            `uvm_error("CSR_SB", $sformatf("rsp_err is X/Z: %s addr=0x%08h rsp_err=%b",
                       item.read ? "RD" : "WR", item.addr, item.rsp_err))
        end else if (item.rsp_err !== exp_err) begin
            csr_errors++;
            `uvm_error("CSR_SB", $sformatf("rsp_err mismatch: %s addr=0x%08h wdata=0x%08h wmask=0x%0h exp=%0b act=%0b",
                       item.read ? "RD" : "WR", item.addr, item.wdata, item.wmask, exp_err, item.rsp_err))
        end else if (item.read && !exp_err) begin
            if ($isunknown(item.rdata)) begin
                csr_errors++;
                `uvm_error("CSR_SB", $sformatf("rsp_rdata contains X/Z: addr=0x%08h act=0x%08h",
                           item.addr, item.rdata))
            end else if ((item.rdata & exp_mask) !== (exp_data & exp_mask)) begin
                csr_errors++;
                `uvm_error("CSR_SB", $sformatf("rsp_rdata mismatch: addr=0x%08h exp=0x%08h act=0x%08h mask=0x%08h",
                           item.addr, exp_data, item.rdata, exp_mask))
            end
        end

        if ($isunknown(item.cpu_mailbox) || item.cpu_mailbox !== rm.mailbox) begin
            csr_errors++;
            `uvm_error("CSR_SB", $sformatf("cpu_mailbox pin mismatch after %s addr=0x%08h: exp=0x%08h act=0x%08h",
                       item.read ? "RD" : "WR", item.addr, rm.mailbox, item.cpu_mailbox))
        end
    endfunction

    function void report_phase(uvm_phase phase);
        `uvm_info("CSR_SB", $sformatf("%0d CSR accesses checked, %0d mismatches", csr_checks, csr_errors), UVM_LOW)
    endfunction
endclass
