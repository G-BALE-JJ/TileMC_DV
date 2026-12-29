`include "uvm_macros.svh"

interface csr_if(input logic clk);
    import uvm_pkg::*;

    logic        rst_n;
    logic        cmd_valid;
    logic        cmd_read;
    logic [31:0] cmd_addr;
    logic [31:0] cmd_wdata;
    logic [3:0]  cmd_wmask;
    logic        cmd_ready;

    logic        rsp_valid;
    logic        rsp_err;
    logic [31:0] rsp_rdata;
    logic        rsp_ready;

    logic [31:0] host_request;
    logic [31:0] cpu_mailbox;

    clocking drv_cb @(posedge clk);
        output cmd_valid, cmd_read, cmd_addr, cmd_wdata, cmd_wmask;
        output rsp_ready;
        output host_request;
        input  cmd_ready, rsp_valid, rsp_err, rsp_rdata, cpu_mailbox;
    endclocking

    clocking mon_cb @(posedge clk);
        input rst_n;
        input cmd_valid, cmd_read, cmd_addr, cmd_wdata, cmd_wmask, cmd_ready;
        input rsp_valid, rsp_err, rsp_rdata, rsp_ready;
        input host_request, cpu_mailbox;
    endclocking

    // Single-outstanding transaction tracker for protocol assertions.
    logic csr_outstanding;
    always_ff @(posedge clk) begin
        if (rst_n !== 1'b1) begin
            csr_outstanding <= 1'b0;
        end else begin
            if (cmd_valid === 1'b1 && cmd_ready === 1'b1)
                csr_outstanding <= 1'b1;
            else if (rsp_valid === 1'b1 && rsp_ready === 1'b1)
                csr_outstanding <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // CSR ICB protocol, reset and X-checking assertions
    // -------------------------------------------------------------------------

    // Command channel must stay stable while waiting for cmd_ready.
    property p_cmd_stable;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        (cmd_valid && !cmd_ready) |=> (cmd_valid && $stable(cmd_read) && $stable(cmd_addr) &&
                                       $stable(cmd_wdata) && $stable(cmd_wmask));
    endproperty
    a_cmd_stable: assert property (p_cmd_stable)
        else `uvm_error("CSR_SVA", "CSR cmd channel changed while waiting for cmd_ready")

    // Response channel must stay stable while backpressured by !rsp_ready.
    property p_rsp_stable;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        (rsp_valid && !rsp_ready) |=> (rsp_valid && $stable(rsp_err) && $stable(rsp_rdata));
    endproperty
    a_rsp_stable: assert property (p_rsp_stable)
        else `uvm_error("CSR_SVA", "CSR rsp channel changed while waiting for rsp_ready")

    // Single-outstanding: no new command acceptance while a response or pending op is active.
    property p_no_cmd_ready_during_rsp;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        rsp_valid |-> !cmd_ready;
    endproperty
    a_no_cmd_ready_during_rsp: assert property (p_no_cmd_ready_during_rsp)
        else `uvm_error("CSR_SVA", "cmd_ready asserted while rsp_valid is high")

    property p_no_cmd_ready_while_outstanding;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        csr_outstanding |-> !cmd_ready;
    endproperty
    a_no_cmd_ready_while_outstanding: assert property (p_no_cmd_ready_while_outstanding)
        else `uvm_error("CSR_SVA", "cmd_ready asserted while a CSR transaction is outstanding")

    // Every response must correspond to an accepted command.
    property p_no_spurious_rsp;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        rsp_valid |-> csr_outstanding;
    endproperty
    a_no_spurious_rsp: assert property (p_no_spurious_rsp)
        else `uvm_error("CSR_SVA", "rsp_valid asserted with no outstanding CSR command")

    // Synchronous reset clears response channel and mailbox, and leaves cmd_ready high.
    property p_rst_outputs;
        @(posedge clk)
        (!rst_n) |=> (rsp_valid === 1'b0 && rsp_err === 1'b0 &&
                      rsp_rdata === 32'h0 && cpu_mailbox === 32'h0 &&
                      cmd_ready === 1'b1);
    endproperty
    a_rst_outputs: assert property (p_rst_outputs)
        else `uvm_error("CSR_SVA", $sformatf(
            "CSR outputs invalid after reset cycle: rsp_valid=%b rsp_err=%b rsp_rdata=%h cpu_mailbox=%h cmd_ready=%b",
            rsp_valid, rsp_err, rsp_rdata, cpu_mailbox, cmd_ready))

    // No X/Z on DUT CSR outputs once out of reset.
    property p_no_x_dut_outputs;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        (!$isunknown(cmd_ready) && !$isunknown(rsp_valid) && !$isunknown(cpu_mailbox));
    endproperty
    a_no_x_dut_outputs: assert property (p_no_x_dut_outputs)
        else `uvm_error("CSR_SVA", $sformatf(
            "Unknown (X/Z) on CSR DUT outputs: cmd_ready=%b rsp_valid=%b cpu_mailbox=%h",
            cmd_ready, rsp_valid, cpu_mailbox))

    property p_no_x_rsp_payload;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        rsp_valid |-> (!$isunknown(rsp_err) && !$isunknown(rsp_rdata));
    endproperty
    a_no_x_rsp_payload: assert property (p_no_x_rsp_payload)
        else `uvm_error("CSR_SVA", $sformatf(
            "Unknown (X/Z) on CSR response payload: rsp_err=%b rsp_rdata=%h",
            rsp_err, rsp_rdata))

    // No X/Z on TB-driven CSR inputs once out of reset.
    property p_no_x_tb_inputs;
        @(posedge clk) disable iff (rst_n !== 1'b1)
        (!$isunknown(cmd_valid) && !$isunknown(rsp_ready) && !$isunknown(host_request) &&
         (!cmd_valid || (!$isunknown(cmd_read) && !$isunknown(cmd_addr) &&
                         !$isunknown(cmd_wdata) && !$isunknown(cmd_wmask))));
    endproperty
    a_no_x_tb_inputs: assert property (p_no_x_tb_inputs)
        else `uvm_error("CSR_SVA", "Unknown (X/Z) on CSR TB-driven inputs")
endinterface
