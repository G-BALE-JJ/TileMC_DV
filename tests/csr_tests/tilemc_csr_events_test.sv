// TC_CSR_EVENTS (Scheme A: on-chip events): verifies all 8 on-chip event bits
// in EVENTS[15:8], W1C write-0/mask/selective clear rules, tile_valid edge
// deduplication, and same-cycle W1C clear vs new event priority.
// Pure black-box via CSR external interface.
// Covers: F_CSR_03 (on-chip events; dma_done/dma_error follow once AXI/HBM is connected).
class tilemc_csr_events_test extends tilemc_base_test;
    `uvm_component_utils(tilemc_csr_events_test)

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    task run_phase(uvm_phase phase);
        csr_events_seq seq;
        phase.raise_objection(this);

        repeat (25) @(csr_vif.drv_cb);

        seq = csr_events_seq::type_id::create("csr_events");
        seq.vif = csr_vif;
        seq.start(env.csr.sequencer);

        phase.drop_objection(this);
    endtask
endclass
