`timescale 1ns/1ps
module tilemc_tb;
    import uvm_pkg::*;
    import tilemc_dv_pkg::*;

    logic clk;
    csr_if csr_vif(clk);

    // host_request is now driven procedurally (reset value 0) so a sequence can change it.
    initial csr_vif.host_request = 32'h0;

    initial clk = 1'b0;
    always #10 clk = ~clk;

    initial begin
        csr_vif.rst_n = 1'b0;
        repeat (20) @(posedge clk);
        csr_vif.rst_n = 1'b1;
    end

    accel_top dut (
        .clk            (clk),
        .rst_n          (csr_vif.rst_n),
        .host_request   (csr_vif.host_request),
        .csr_cmd_valid  (csr_vif.cmd_valid),
        .csr_cmd_read   (csr_vif.cmd_read),
        .csr_cmd_addr   (csr_vif.cmd_addr),
        .csr_cmd_wdata  (csr_vif.cmd_wdata),
        .csr_cmd_wmask  (csr_vif.cmd_wmask),
        .csr_cmd_ready  (csr_vif.cmd_ready),
        .csr_rsp_valid  (csr_vif.rsp_valid),
        .csr_rsp_err    (csr_vif.rsp_err),
        .csr_rsp_ready  (csr_vif.rsp_ready),
        .csr_rsp_rdata  (csr_vif.rsp_rdata),
        .cpu_mailbox    (csr_vif.cpu_mailbox)
    );

    initial begin
        uvm_config_db#(virtual csr_if)::set(null, "uvm_test_top", "csr_vif", csr_vif);
        run_test();
    end

`ifdef TILEMC_FSDB
    initial begin
        string fsdb_path;
        if ($value$plusargs("FSDB=%s", fsdb_path)) begin
            $fsdbDumpfile(fsdb_path);
            $fsdbDumpvars(0, tilemc_tb);
        end
    end
`endif
endmodule
