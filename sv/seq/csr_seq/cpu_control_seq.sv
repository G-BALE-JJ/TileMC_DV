// High-level host/CPU control flow built on top of the CSR agent.
class cpu_control_seq extends csr_base_seq;
    `uvm_object_utils(cpu_control_seq)

    bit [31:0] version_id;
    bit [31:0] status;
    bit [31:0] events;
    bit [31:0] mailbox_readback;
    bit        version_error;
    bit        status_error;
    bit        events_error;
    bit        mailbox_error;
    bit        check_reset_only;
    bit [31:0] mailbox_value = 32'h5A5A_C3C3;

    function new(string name = "cpu_control_seq");
        super.new(name);
    endfunction

    task body();
        if (check_reset_only) begin
            read_csr(csr_addr(CSR_OFF_VERSION_ID), version_id, version_error);
            read_csr(csr_addr(CSR_OFF_STATUS), status, status_error);
            read_csr(csr_addr(CSR_OFF_EVENTS), events, events_error);
            read_csr(csr_addr(CSR_OFF_CPU_MAILBOX), mailbox_readback, mailbox_error);
        end else begin
            write_csr(csr_addr(CSR_OFF_CPU_MAILBOX), mailbox_value, 4'hf, mailbox_error);
            read_csr(csr_addr(CSR_OFF_VERSION_ID), version_id, version_error);
            read_csr(csr_addr(CSR_OFF_CPU_MAILBOX), mailbox_readback, mailbox_error);
        end
    endtask
endclass
