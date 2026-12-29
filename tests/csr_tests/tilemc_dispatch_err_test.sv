// TC_DISPATCH_ERROR: verifies DISPATCH illegal rejection (no engine start),
// busy-state flow control stalling, and stalled response backpressure.
// Pure black-box via CSR external interface.
// Covers: F_CSR_04, F_CSR_05.
class tilemc_dispatch_err_test extends tilemc_base_test;
    `uvm_component_utils(tilemc_dispatch_err_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task run_phase(uvm_phase phase);
        csr_dispatch_seq seq;
        phase.raise_objection(this);

        repeat (25) @(csr_vif.drv_cb);

        // 1. Illegal DISPATCH cases while idle: must return rsp_err=1 and leave STATUS/EVENTS idle.
        seq = csr_dispatch_seq::type_id::create("dispatch_illegal");
        seq.mode = 0;
        seq.start(env.csr.sequencer);

        // 2. Legal DISPATCH busy-state stalling across FEED, STORE, SFU and COPY.
        seq = csr_dispatch_seq::type_id::create("dispatch_busy_stall");
        seq.mode = 1;
        seq.start(env.csr.sequencer);

        // 3. Stalled DISPATCH combined with rsp_ready backpressure (1..4 cycles).
        env.csr.driver.min_rsp_delay = 1;
        env.csr.driver.max_rsp_delay = 4;
        seq = csr_dispatch_seq::type_id::create("dispatch_stall_bp");
        seq.mode = 2;
        seq.start(env.csr.sequencer);
        env.csr.driver.min_rsp_delay = 0;
        env.csr.driver.max_rsp_delay = 0;

        phase.drop_objection(this);
    endtask
endclass
