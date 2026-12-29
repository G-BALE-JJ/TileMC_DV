class tilemc_rst_test extends tilemc_base_test;
    `uvm_component_utils(tilemc_rst_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task check_reset_state(string phase_name);
        cpu_control_seq check;
        check = cpu_control_seq::type_id::create({phase_name, "_check"});
        check.check_reset_only = 1'b1;
        check.start(env.csr.sequencer);

        if (check.version_error || check.version_id != 32'h5535_3001)
            `uvm_error("RST", $sformatf("%s VERSION_ID invalid: 0x%08h", phase_name, check.version_id))
        if (check.status_error || check.status != 32'h0000_1c00)
            `uvm_error("RST", $sformatf("%s STATUS invalid: 0x%08h", phase_name, check.status))
        if (check.events_error || check.events != 32'h0)
            `uvm_error("RST", $sformatf("%s EVENTS not cleared: 0x%08h", phase_name, check.events))
        if (check.mailbox_error || check.mailbox_readback != 32'h0)
            `uvm_error("RST", $sformatf("%s CPU_MAILBOX not cleared: 0x%08h", phase_name, check.mailbox_readback))
        if (!check.version_error && !check.status_error && !check.events_error && !check.mailbox_error &&
            check.version_id == 32'h5535_3001 && check.status == 32'h0000_1c00 &&
            check.events == 32'h0 && check.mailbox_readback == 32'h0)
             `uvm_info("RST", {phase_name, " reset state check passed"}, UVM_LOW)
    endtask

    task run_phase(uvm_phase phase);
        cpu_control_seq cpu_seq;
        reset_seq reset;
        phase.raise_objection(this);

        repeat (25) @(csr_vif.drv_cb);
        check_reset_state("power_on");

        cpu_seq = cpu_control_seq::type_id::create("cpu_before_dynamic_reset");
        cpu_seq.mailbox_value = 32'hA5A5_5A5A;
        cpu_seq.start(env.csr.sequencer);
        if (cpu_seq.mailbox_error)
            `uvm_error("RST", "CPU_MAILBOX write before dynamic reset failed")

        reset = reset_seq::type_id::create("dynamic_reset");
        reset.vif = csr_vif;
        reset.start(null);
        check_reset_state("dynamic");

        phase.drop_objection(this);
    endtask
endclass
