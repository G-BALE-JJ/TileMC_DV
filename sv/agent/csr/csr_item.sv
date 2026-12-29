    class csr_item extends uvm_sequence_item;
        rand bit          read;
        rand bit [31:0]   addr;
        rand bit [31:0]   wdata;
        rand bit [3:0]    wmask;
        rand int unsigned rsp_delay = 0;  // cycles to hold rsp_ready low after rsp_valid asserts

        // 4-state sampled fields so X/Z propagates to the scoreboard instead of becoming 0.
        logic             rsp_err;
        logic [31:0]      rdata;
        logic [31:0]      host_request;   // host_request sampled at cmd handshake (monitor only)
        logic [31:0]      cpu_mailbox;    // cpu_mailbox pin sampled at rsp handshake (monitor only)
        int unsigned      cmd_latency;    // cycles from cmd handshake to first rsp_valid

        constraint c_default_rsp_delay {
            soft rsp_delay == 0;
        }

        `uvm_object_utils_begin(csr_item)
            `uvm_field_int(read, UVM_DEFAULT)
            `uvm_field_int(addr, UVM_DEFAULT)
            `uvm_field_int(wdata, UVM_DEFAULT)
            `uvm_field_int(wmask, UVM_DEFAULT)
            `uvm_field_int(rsp_delay, UVM_DEFAULT)
            `uvm_field_int(rsp_err, UVM_DEFAULT)
            `uvm_field_int(rdata, UVM_DEFAULT)
            `uvm_field_int(host_request, UVM_DEFAULT)
            `uvm_field_int(cpu_mailbox, UVM_DEFAULT)
            `uvm_field_int(cmd_latency, UVM_DEFAULT)
        `uvm_object_utils_end

        function new(string name = "csr_item");
            super.new(name);
        endfunction
    endclass
