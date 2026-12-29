    class tilemc_env extends uvm_env;
        `uvm_component_utils(tilemc_env)
        csr_agent         csr;
        tilemc_scoreboard sb;
        tilemc_cov        cov;

        function new(string name, uvm_component parent);
            super.new(name, parent);
        endfunction

        function void build_phase(uvm_phase phase);
            super.build_phase(phase);
            csr = csr_agent::type_id::create("csr", this);
            csr.is_active = UVM_ACTIVE;
            sb  = tilemc_scoreboard::type_id::create("sb", this);
            cov = tilemc_cov::type_id::create("cov", this);
        endfunction

        function void connect_phase(uvm_phase phase);
            super.connect_phase(phase);
            csr.monitor.ap.connect(sb.csr_export);
            csr.monitor.ap.connect(cov.csr_export);
        endfunction
    endclass
