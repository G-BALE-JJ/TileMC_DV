// TC_CSR_ACCESS: verifies CSR register map, reset values, 16-value byte write
// masks, HOST_REQUEST bit-level path, EVENTS W1C while idle, illegal accesses,
// random response backpressure and dynamic reset recovery.
// Covers: F_CSR_01, F_CSR_02, F_CSR_05, F_RST_03 (and F_CSR_04 response backpressure).
class tilemc_csr_access_test extends tilemc_base_test;
    `uvm_component_utils(tilemc_csr_access_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task run_phase(uvm_phase phase);
        csr_access_seq directed_seq;
        csr_access_seq rand_seq;
        csr_access_seq post_reset_seq;
        reset_seq      reset;
        phase.raise_objection(this);

        // Wait for testbench power-on reset to complete.
        repeat (25) @(csr_vif.drv_cb);

        // 1..4: reset-value read walk, 16-mask RW walk, EVENTS W1C, illegal accesses, HOST_REQUEST walk.
        directed_seq = csr_access_seq::type_id::create("csr_directed");
        directed_seq.vif = csr_vif;
        directed_seq.start(env.csr.sequencer);

        // 5: Random CSR traffic with random rsp_ready backpressure (0..4 cycles).
        env.csr.driver.min_rsp_delay = 0;
        env.csr.driver.max_rsp_delay = 4;
        rand_seq = csr_access_seq::type_id::create("csr_random");
        rand_seq.random_only = 1'b1;
        rand_seq.num_random  = 300;
        rand_seq.start(env.csr.sequencer);
        env.csr.driver.min_rsp_delay = 0;
        env.csr.driver.max_rsp_delay = 0;

        // 6: Dynamic reset followed by full register read walk (verifies RW regs & cpu_mailbox clear).
        reset = reset_seq::type_id::create("dynamic_reset");
        reset.vif = csr_vif;
        reset.start(null);

        post_reset_seq = csr_access_seq::type_id::create("csr_post_reset");
        post_reset_seq.read_only_pass = 1'b1;
        post_reset_seq.start(env.csr.sequencer);

        phase.drop_objection(this);
    endtask
endclass
