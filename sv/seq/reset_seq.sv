class reset_seq extends uvm_sequence;
    `uvm_object_utils(reset_seq)
    virtual csr_if vif;

    function new(string name = "reset_seq");
        super.new(name);
    endfunction

    task body();
        vif.rst_n = 1'b0;
        repeat (20) @(posedge vif.clk);
        vif.rst_n = 1'b1;
        repeat (5) @(posedge vif.clk);
    endtask
endclass
