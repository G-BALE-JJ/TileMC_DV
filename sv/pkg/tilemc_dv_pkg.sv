package tilemc_dv_pkg;
    import uvm_pkg::*;
    `include "uvm_macros.svh"

    `include "tilemc_csr_defs.sv"

    `include "../agent/csr/csr_item.sv"
    `include "../agent/csr/csr_sequencer.sv"
    `include "../agent/csr/csr_driver.sv"
    `include "../agent/csr/csr_monitor.sv"
    `include "../agent/csr/csr_agent.sv"
    `include "../env/tilemc_rm.sv"
    `include "../env/tilemc_scoreboard.sv"
    `include "../env/tilemc_cov.sv"
    `include "../env/tilemc_env.sv"

    `include "../agent/csr/csr_base_seq.sv"
    `include "../seq/reset_seq.sv"
    `include "../seq/csr_seq/cpu_control_seq.sv"
    `include "../seq/csr_seq/csr_access_seq.sv"
    `include "../seq/csr_seq/csr_dispatch_seq.sv"
    `include "../seq/csr_seq/csr_events_seq.sv"

    `include "../../tests/tilemc_base_test.sv"
    `include "../../tests/tilemc_smoke_test.sv"
    `include "../../tests/tilemc_rst_test.sv"
    `include "../../tests/csr_tests/tilemc_csr_access_test.sv"
    `include "../../tests/csr_tests/tilemc_dispatch_err_test.sv"
    `include "../../tests/csr_tests/tilemc_csr_events_test.sv"
endpackage
