class csr_base_seq extends uvm_sequence #(csr_item);
    `uvm_object_utils(csr_base_seq)

    // 最近一笔 CSR 访问从请求握手到首次 rsp_valid 的等待拍数
    int unsigned last_latency;

    function new(string name = "csr_base_seq");
        super.new(name);
    endfunction

    task automatic read_csr(
        input  bit [31:0] address,
        output bit [31:0] data,
        output bit        error
    );
        csr_item item;
        item = csr_item::type_id::create("csr_read_item");
        start_item(item);
        item.read  = 1'b1;
        item.addr  = address;
        item.wdata = '0;
        item.wmask = 4'h0;
        finish_item(item);
        data         = item.rdata;
        error        = item.rsp_err;
        last_latency = item.cmd_latency;
    endtask

    task automatic write_csr(
        input  bit [31:0] address,
        input  bit [31:0] data,
        input  bit [3:0]  mask,
        output bit        error
    );
        csr_item item;
        item = csr_item::type_id::create("csr_write_item");
        start_item(item);
        item.read  = 1'b0;
        item.addr  = address;
        item.wdata = data;
        item.wmask = mask;
        finish_item(item);
        error        = item.rsp_err;
        last_latency = item.cmd_latency;
    endtask

    task automatic dispatch_csr(
        input  bit [2:0] opcode,
        output bit       error
    );
        write_csr(csr_addr(CSR_OFF_DISPATCH), {29'd0, opcode}, 4'hf, error);
    endtask

    task automatic clear_events(
        input  bit [31:0] clear_mask,
        output bit        error
    );
        write_csr(csr_addr(CSR_OFF_EVENTS), clear_mask, 4'hf, error);
    endtask

    task automatic drive_host_request(
        input  virtual csr_if vif,
        input  bit [31:0]     value,
        output bit [31:0]     rdata,
        output bit            error
    );
        @(vif.drv_cb);
        vif.drv_cb.host_request <= value;
        @(vif.drv_cb);
        read_csr(csr_addr(CSR_OFF_HOST_REQUEST), rdata, error);
    endtask
endclass
