class tilemc_base_test extends uvm_test;
    `uvm_component_utils(tilemc_base_test)
    tilemc_env env;
    virtual csr_if csr_vif;

    function new(string name, uvm_component parent);
        super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(virtual csr_if)::get(this, "", "csr_vif", csr_vif))
            `uvm_fatal("TB/VIF", "CSR virtual interface was not configured")
        uvm_config_db#(virtual csr_if)::set(this, "env.csr.*", "vif", csr_vif);
        uvm_config_db#(virtual csr_if)::set(this, "env.sb", "vif", csr_vif);
        env = tilemc_env::type_id::create("env", this);
    endfunction
endclass
