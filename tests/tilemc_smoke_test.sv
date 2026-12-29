class tilemc_smoke_test extends tilemc_base_test;
    `uvm_component_utils(tilemc_smoke_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task run_phase(uvm_phase phase);
        cpu_control_seq cpu_seq;
        phase.raise_objection(this);

        // The testbench supplies the common power-on reset. Wait for it to
        // finish without making reset part of this test's checks.
        repeat (25) @(csr_vif.drv_cb);

        cpu_seq = cpu_control_seq::type_id::create("cpu_control");
        cpu_seq.start(env.csr.sequencer);

        if (cpu_seq.version_error || cpu_seq.version_id != 32'h5535_3001)
            `uvm_error("SMOKE", $sformatf("VERSION_ID mismatch: err=%0b value=0x%08h",
                                           cpu_seq.version_error, cpu_seq.version_id))
        else
            `uvm_info("SMOKE", "CPU control sequence VERSION_ID check passed", UVM_LOW)

        if (cpu_seq.mailbox_error || cpu_seq.mailbox_readback != cpu_seq.mailbox_value)
            `uvm_error("SMOKE", $sformatf("CPU_MAILBOX mismatch: err=%0b value=0x%08h",
                                           cpu_seq.mailbox_error, cpu_seq.mailbox_readback))
        else
            `uvm_info("SMOKE", "CPU control sequence CPU_MAILBOX check passed", UVM_LOW)

        phase.drop_objection(this);
    endtask
endclass
